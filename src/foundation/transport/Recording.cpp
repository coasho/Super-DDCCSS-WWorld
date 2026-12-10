#include "foundation/transport/Recording.h"

#include "foundation/core/Log.h"
#include "contracts/world_stream/WeaponControlsLayout.h"

#include <zlib.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <type_traits>
#include <utility>

namespace fsim::ipc {

namespace {
// (the format's magic, version history and records: contracts/recording/RecordingFormat.h)
constexpr const char (&kRecMagic)[5] = kRecordingMagic;
constexpr std::uint8_t kVersion = kRecordingVersion;
constexpr std::size_t kStateV1 = offsetof(sim::VehicleState, engineRpm);
static_assert(offsetof(VehicleSample, state) == 0, "a sample starts with its state");
/// A sample's bytes before version 6: all but the `derived` values added since (they are its last).
constexpr std::size_t kSampleV5 = offsetof(VehicleSample, derived) + kDerivedCountV7 * sizeof(double);
static_assert(kSampleV5 + (kDerivedCount - kDerivedCountV7) * sizeof(double) == sizeof(VehicleSample), "a sample ends with its derived values");

constexpr std::uint32_t kMaxChunkBytes = 128u * 1024u * 1024u;
constexpr std::uint32_t kMaxChunkCount = 1u << 20;

int seekFile64(std::FILE* f, std::int64_t offset, int origin) noexcept {
#ifdef _WIN32
    return _fseeki64(f, offset, origin);
#else
    return fseeko(f, static_cast<off_t>(offset), origin);
#endif
}

std::int64_t tellFile64(std::FILE* f) noexcept {
#ifdef _WIN32
    return _ftelli64(f);
#else
    return static_cast<std::int64_t>(ftello(f));
#endif
}

std::FILE* openFilePortable(const std::filesystem::path& path, const char* mode, const wchar_t* wmode) noexcept {
#ifdef _WIN32
    (void)mode;
    return _wfopen(path.wstring().c_str(), wmode);
#else
    (void)wmode;
    return std::fopen(path.string().c_str(), mode);
#endif
}

struct FileStreamReader {
    std::FILE* f = nullptr;
    bool readBytes(void* dst, std::size_t n) noexcept {
        return n == 0 || std::fread(dst, 1, n, f) == n;
    }
    bool skipBytes(std::size_t n) noexcept {
        return n == 0 || seekFile64(f, static_cast<std::int64_t>(n), SEEK_CUR) == 0;
    }
};

struct MemoryStreamReader {
    const std::uint8_t* data = nullptr;
    std::size_t size = 0;
    std::size_t pos = 0;
    bool readBytes(void* dst, std::size_t n) noexcept {
        if (n > size - pos) return false;
        if (n > 0) std::memcpy(dst, data + pos, n);
        pos += n;
        return true;
    }
    bool skipBytes(std::size_t n) noexcept {
        if (n > size - pos) return false;
        pos += n;
        return true;
    }
};

/// A version 2 to 6 sample: as it is now, less the `derived` values added since it (they are its last).
template <typename Reader>
bool readSampleShort(Reader& r, VehicleSample& sample, std::uint8_t version) {
    sample = VehicleSample{};
    const std::size_t size = offsetof(VehicleSample, derived) + (version < 6 ? kDerivedCountV7 : kDerivedCountV8) * sizeof(double);
    return r.readBytes(static_cast<void*>(&sample), size);
}

/// A version 1 sample: the old state, then the rest of the sample as it was.
template <typename Reader>
bool readSampleV1(Reader& r, VehicleSample& sample) {
    sample = VehicleSample{};
    constexpr std::size_t rest = kSampleV5 - offsetof(VehicleSample, inputs);
    constexpr std::size_t oldInputs = (kStateV1 + alignof(sim::ControlInputs) - 1) / alignof(sim::ControlInputs) *
                                      alignof(sim::ControlInputs);
    unsigned char buffer[sizeof(VehicleSample)];
    const std::size_t size = oldInputs + rest;
    if (!r.readBytes(buffer, size)) return false;
    std::memcpy(static_cast<void*>(&sample.state), buffer, kStateV1); // the fields appended since keep their defaults
    std::memcpy(reinterpret_cast<unsigned char*>(&sample) + offsetof(VehicleSample, inputs), buffer + oldInputs, rest);
    return true;
}

using SnapshotHead = RecordingSnapshotHead;

// What a recording holds is its records' members alone (HC-01). A struct's padding - bytes no member occupies - is
// unspecified: written as a caller's struct or a local held it, equal worlds gave unequal files and carried unrelated
// memory into them. Each record is written as its own bytes with its padding zero; no size, offset, version or member
// changes, and a reader is untouched. The gaps are where the frozen layouts have them (tests/contracts/test_state_layout.cpp
// holds every member's offset): each is the span from one member's end to the next member's start.
using Gap = std::pair<std::size_t, std::size_t>; // offset, size

constexpr Gap between(std::size_t end, std::size_t next) { return {end, next - end}; }

constexpr Gap kHeaderGaps[] = {
    between(offsetof(RecordingHeader, capacity) + sizeof(std::uint32_t), offsetof(RecordingHeader, dt)),
    between(offsetof(RecordingHeader, name) + sizeof(RecordingHeader::name), sizeof(RecordingHeader)),
};
constexpr Gap kRowGaps[] = {
    between(offsetof(RecordedVehicle, id) + sizeof(std::uint32_t), offsetof(RecordedVehicle, generation)),
    between(offsetof(RecordedVehicle, model) + sizeof(RecordedVehicle::model), offsetof(RecordedVehicle, initialLatitudeDeg)),
};
constexpr Gap kHeadGaps[] = {
    between(offsetof(SnapshotHead, count) + sizeof(std::uint32_t), sizeof(SnapshotHead)),
};
// a sample's: its state's two (the layout contract's kVehicleStatePadding, shared with the world publisher); its inputs
// and derived values are doubles that follow the state and each other with none between
constexpr Gap kSampleGaps[] = {
    {kVehicleStatePadding[0].offset, kVehicleStatePadding[0].size},
    {kVehicleStatePadding[1].offset, kVehicleStatePadding[1].size},
};
static_assert(sizeof(RecordingHeader) == 88 && kHeaderGaps[0].first == 4 && kHeaderGaps[0].second == 4 &&
                  kHeaderGaps[1].first == 84 && kHeaderGaps[1].second == 4, "the frozen header's padding");
static_assert(sizeof(RecordedVehicle) == 440 && kRowGaps[0].first == 4 && kRowGaps[0].second == 4 && kRowGaps[1].first == 402 &&
                  kRowGaps[1].second == 6, "the frozen table row's padding");
static_assert(sizeof(SnapshotHead) == 16 && kHeadGaps[0].first == 12 && kHeadGaps[0].second == 4, "the snapshot head's padding");
static_assert(offsetof(VehicleSample, state) == 0 && kSampleGaps[0].first == 391 && kSampleGaps[0].second == 1 &&
                  kSampleGaps[1].first == 604 && kSampleGaps[1].second == 4, "the frozen sample state's padding");
static_assert(offsetof(VehicleSample, inputs) == sizeof(sim::VehicleState) &&
                  offsetof(VehicleSample, derived) == offsetof(VehicleSample, inputs) + sizeof(sim::ControlInputs) &&
                  sizeof(VehicleSample) == offsetof(VehicleSample, derived) + sizeof(VehicleSample::derived),
              "a sample's state, inputs and derived values follow each other with no padding");

template <class T, std::size_t N>
void zeroPaddedBytes(const T& value, const Gap (&gaps)[N], unsigned char (&bytes)[sizeof(T)]) noexcept {
    static_assert(std::is_trivially_copyable_v<T>, "a record is plain data");
    std::memcpy(bytes, &value, sizeof(T));
    for (const auto& [offset, size] : gaps) {
        if (size > 0) std::memset(bytes + offset, 0, size);
    }
}

/// `value` as a record: its bytes, its padding (`gaps`) zero. A record without padding (stores, environment, events)
/// is written with none.
template <class T, std::size_t N>
void writeRecord(std::FILE* f, const T& value, const Gap (&gaps)[N]) {
    unsigned char bytes[sizeof(T)];
    zeroPaddedBytes(value, gaps, bytes);
    std::fwrite(bytes, sizeof(T), 1, f);
}

template <class T, std::size_t N>
void appendRecordToBuffer(std::vector<std::uint8_t>& buf, const T& value, const Gap (&gaps)[N]) {
    unsigned char bytes[sizeof(T)];
    zeroPaddedBytes(value, gaps, bytes);
    buf.insert(buf.end(), bytes, bytes + sizeof(T));
}

template <class T>
void appendScalarToBuffer(std::vector<std::uint8_t>& buf, const T& value) {
    static_assert(std::is_trivially_copyable_v<T>);
    const auto* p = reinterpret_cast<const std::uint8_t*>(&value);
    buf.insert(buf.end(), p, p + sizeof(T));
}

constexpr Gap kNoGaps[1] = {{0, 0}};

/// Wire header of each 'Z' chunk inside an FSZ1 file (29 bytes serialized field-by-field).
struct ChunkWireHeader {
    std::uint32_t uncompressedSize = 0;
    std::uint32_t compressedSize = 0;
    std::uint32_t frameCount = 0;
    double startSimTime = 0.0;
    double endSimTime = 0.0;
};

bool writeChunkHeader(std::FILE* f, const ChunkWireHeader& h) noexcept {
    const std::uint8_t kind = 'Z';
    return std::fwrite(&kind, 1, 1, f) == 1 &&
           std::fwrite(&h.uncompressedSize, sizeof(h.uncompressedSize), 1, f) == 1 &&
           std::fwrite(&h.compressedSize, sizeof(h.compressedSize), 1, f) == 1 &&
           std::fwrite(&h.frameCount, sizeof(h.frameCount), 1, f) == 1 &&
           std::fwrite(&h.startSimTime, sizeof(h.startSimTime), 1, f) == 1 &&
           std::fwrite(&h.endSimTime, sizeof(h.endSimTime), 1, f) == 1;
}

bool readChunkHeaderAfterKind(std::FILE* f, ChunkWireHeader& h) noexcept {
    return std::fread(&h.uncompressedSize, sizeof(h.uncompressedSize), 1, f) == 1 &&
           std::fread(&h.compressedSize, sizeof(h.compressedSize), 1, f) == 1 &&
           std::fread(&h.frameCount, sizeof(h.frameCount), 1, f) == 1 &&
           std::fread(&h.startSimTime, sizeof(h.startSimTime), 1, f) == 1 &&
           std::fread(&h.endSimTime, sizeof(h.endSimTime), 1, f) == 1;
}

bool writeIndexEntry(std::FILE* f, const RecordingChunkIndexEntry& e) noexcept {
    return std::fwrite(&e.fileOffset, sizeof(e.fileOffset), 1, f) == 1 &&
           std::fwrite(&e.compressedSize, sizeof(e.compressedSize), 1, f) == 1 &&
           std::fwrite(&e.uncompressedSize, sizeof(e.uncompressedSize), 1, f) == 1 &&
           std::fwrite(&e.firstFrameIndex, sizeof(e.firstFrameIndex), 1, f) == 1 &&
           std::fwrite(&e.frameCount, sizeof(e.frameCount), 1, f) == 1 &&
           std::fwrite(&e.startSimTime, sizeof(e.startSimTime), 1, f) == 1 &&
           std::fwrite(&e.endSimTime, sizeof(e.endSimTime), 1, f) == 1;
}

bool readIndexEntry(std::FILE* f, RecordingChunkIndexEntry& e) noexcept {
    return std::fread(&e.fileOffset, sizeof(e.fileOffset), 1, f) == 1 &&
           std::fread(&e.compressedSize, sizeof(e.compressedSize), 1, f) == 1 &&
           std::fread(&e.uncompressedSize, sizeof(e.uncompressedSize), 1, f) == 1 &&
           std::fread(&e.firstFrameIndex, sizeof(e.firstFrameIndex), 1, f) == 1 &&
           std::fread(&e.frameCount, sizeof(e.frameCount), 1, f) == 1 &&
           std::fread(&e.startSimTime, sizeof(e.startSimTime), 1, f) == 1 &&
           std::fread(&e.endSimTime, sizeof(e.endSimTime), 1, f) == 1;
}

struct ChunkKeyframeOut {
    std::map<std::uint32_t, RecordedVehicle>* vehicles = nullptr;
    std::map<std::uint32_t, std::vector<MissionStore>>* stores = nullptr;
    std::optional<sim::EnvironmentState>* environment = nullptr;
};

/// Shared record stream decoder for raw FSREC files and decompressed FSZ1 chunks.
template <typename Reader>
bool decodeRecordStream(Reader& reader,
                        std::uint8_t version,
                        const RecordingHeader& header,
                        Recording::Frame& pending,
                        double& controlsTime,
                        std::vector<Recording::Frame>& framesOut,
                        ChunkKeyframeOut* keyframeOut,
                        std::string* error) {
    for (;;) {
        std::uint8_t kind = 0;
        if (!reader.readBytes(&kind, 1)) break;
        if (kind == 'K') {
            // Self-contained chunk keyframe snapshot (FSZ1 chunks only).
            std::uint32_t vCount = 0, sCount = 0;
            std::uint8_t hasEnv = 0;
            if (!reader.readBytes(&vCount, sizeof(vCount)) || vCount > 65536u) {
                if (error) *error = "invalid FSZ1 keyframe vehicle count";
                return false;
            }
            if (keyframeOut && keyframeOut->vehicles) keyframeOut->vehicles->clear();
            for (std::uint32_t i = 0; i < vCount; ++i) {
                std::uint32_t slot = 0;
                RecordedVehicle row{};
                if (!reader.readBytes(&slot, sizeof(slot)) || !reader.readBytes(&row, sizeof(row))) {
                    if (error) *error = "truncated FSZ1 keyframe vehicle table";
                    return false;
                }
                if (keyframeOut && keyframeOut->vehicles) (*keyframeOut->vehicles)[slot] = row;
            }
            if (!reader.readBytes(&sCount, sizeof(sCount)) || sCount > 65536u) {
                if (error) *error = "invalid FSZ1 keyframe store count";
                return false;
            }
            if (keyframeOut && keyframeOut->stores) keyframeOut->stores->clear();
            for (std::uint32_t i = 0; i < sCount; ++i) {
                std::uint32_t slot = 0, mCount = 0;
                if (!reader.readBytes(&slot, sizeof(slot)) || !reader.readBytes(&mCount, sizeof(mCount)) || mCount > kMissionStores) {
                    if (error) *error = "invalid FSZ1 keyframe store entry";
                    return false;
                }
                std::vector<MissionStore> stores(mCount);
                if (mCount && !reader.readBytes(stores.data(), static_cast<std::size_t>(mCount) * sizeof(MissionStore))) {
                    if (error) *error = "truncated FSZ1 keyframe store payload";
                    return false;
                }
                if (keyframeOut && keyframeOut->stores) (*keyframeOut->stores)[slot] = std::move(stores);
            }
            if (!reader.readBytes(&hasEnv, sizeof(hasEnv))) {
                if (error) *error = "truncated FSZ1 keyframe environment flag";
                return false;
            }
            if (hasEnv) {
                std::uint32_t envSize = 0;
                if (!reader.readBytes(&envSize, sizeof(envSize)) || envSize > (1u << 20)) {
                    if (error) *error = "invalid FSZ1 keyframe environment size";
                    return false;
                }
                sim::EnvironmentState env{};
                const std::size_t known = std::min<std::size_t>(envSize, sizeof(env));
                if (!reader.readBytes(&env, known)) {
                    if (error) *error = "truncated FSZ1 keyframe environment payload";
                    return false;
                }
                if (envSize > known && !reader.skipBytes(envSize - known)) {
                    if (error) *error = "truncated FSZ1 keyframe environment tail";
                    return false;
                }
                if (keyframeOut && keyframeOut->environment) *keyframeOut->environment = env;
            } else if (keyframeOut && keyframeOut->environment) {
                keyframeOut->environment->reset();
            }
        } else if (kind == 'T') {
            std::uint32_t slot = 0;
            RecordedVehicle row{};
            if (!reader.readBytes(&slot, sizeof(slot)) || !reader.readBytes(&row, sizeof(row))) break;
            pending.tableChanges.emplace_back(slot, row);
        } else if (kind == 'M') {
            std::uint32_t slot = 0, count = 0;
            if (!reader.readBytes(&slot, sizeof(slot)) || !reader.readBytes(&count, sizeof(count)) || count > kMissionStores) break;
            std::vector<MissionStore> stores(count);
            if (count && !reader.readBytes(stores.data(), static_cast<std::size_t>(count) * sizeof(MissionStore))) break;
            pending.storeChanges.emplace_back(slot, std::move(stores));
        } else if (kind == 'E') {
            // (as much of it as this build knows; a later build's longer state read in part, the rest skipped)
            std::uint32_t size = 0;
            if (!reader.readBytes(&size, sizeof(size)) || size > (1u << 20)) break;
            sim::EnvironmentState env{};
            const std::size_t known = std::min<std::size_t>(size, sizeof(env));
            if (!reader.readBytes(&env, known)) break;
            if (size > known && !reader.skipBytes(size - known)) break;
            pending.environment = env;
        } else if (kind == 'V') {
            std::uint32_t size = 0;
            if (!reader.readBytes(&size, sizeof(size)) || size > (1u << 16)) break;
            EngagementEvent event{};
            const std::size_t known = std::min<std::size_t>(size, sizeof(event));
            if (!reader.readBytes(&event, known)) break;
            if (size > known && !reader.skipBytes(size - known)) break;
            pending.events.push_back(event);
        } else if (kind == 'F' && version >= 8) {
            std::uint32_t size = 0, count = 0, controlVersion = 0;
            bool valid = reader.readBytes(&size, sizeof(size)) && size >= 16u && size <= 128u * 1024u * 1024u &&
                         reader.readBytes(&controlsTime, sizeof(controlsTime)) && std::isfinite(controlsTime) &&
                         reader.readBytes(&count, sizeof(count)) && count <= header.capacity && count <= 65536u &&
                         reader.readBytes(&controlVersion, sizeof(controlVersion)) && controlVersion == 1u &&
                         size == 16u + count * static_cast<std::uint32_t>(sizeof(WeaponControlsWireV1));
            pending.weaponControls.clear();
            for (std::uint32_t i = 0; valid && i < count; ++i) {
                WeaponControlsWireV1 row{};
                ms::WeaponControlSnapshotV1 control{};
                valid = reader.readBytes(&row, sizeof(row)) && decodeWeaponControls(row, control) &&
                        control.slot < header.capacity && control.sampleTimeS == controlsTime;
                for (const auto& prior : pending.weaponControls) {
                    if (prior.slot == control.slot) valid = false;
                }
                if (valid) pending.weaponControls.push_back(std::move(control));
            }
            if (!valid) {
                if (error) *error = "invalid weapon-control record";
                return false;
            }
        } else if (kind == 'S') {
            SnapshotHead head{};
            if (!reader.readBytes(&head, sizeof(head))) break;
            Recording::Frame frame;
            frame.simTime = head.simTime;
            frame.tableChanges.swap(pending.tableChanges);
            frame.storeChanges.swap(pending.storeChanges);
            frame.environment = pending.environment;
            pending.environment.reset();
            frame.events.swap(pending.events);
            if (controlsTime == head.simTime) frame.weaponControls.swap(pending.weaponControls);
            else pending.weaponControls.clear();
            controlsTime = std::numeric_limits<double>::quiet_NaN();
            frame.samples.resize(head.count);
            bool ok = true;
            for (auto& [slot, sample] : frame.samples) {
                const bool read = reader.readBytes(&slot, sizeof(slot)) &&
                                  (version == 1 ? readSampleV1(reader, sample)
                                                : version < 7 ? readSampleShort(reader, sample, version)
                                                              : reader.readBytes(&sample, sizeof(sample)));
                if (!read) { ok = false; break; }
            }
            if (!ok) break;
            framesOut.push_back(std::move(frame));
        } else {
            break; // unknown record: stop at what we have
        }
    }
    return true;
}

bool readCompressedIndexFromFooter(std::FILE* f,
                                   std::vector<RecordingChunkIndexEntry>& chunksOut,
                                   std::uint32_t& totalFramesOut) {
    chunksOut.clear();
    totalFramesOut = 0;
    if (seekFile64(f, 0, SEEK_END) != 0) return false;
    const std::int64_t fileSize = tellFile64(f);
    constexpr std::int64_t kHeaderBytes = 6 + static_cast<std::int64_t>(sizeof(RecordingHeader));
    constexpr std::int64_t kTrailerBytes = 24;
    if (fileSize < kHeaderBytes + kTrailerBytes) return false;
    if (seekFile64(f, fileSize - kTrailerBytes, SEEK_SET) != 0) return false;

    std::uint64_t indexOffset = 0;
    std::uint32_t chunkCount = 0;
    std::uint32_t totalFrames = 0;
    char trailerMagic[4] = {};
    std::uint32_t flags = 0;
    if (std::fread(&indexOffset, sizeof(indexOffset), 1, f) != 1 ||
        std::fread(&chunkCount, sizeof(chunkCount), 1, f) != 1 ||
        std::fread(&totalFrames, sizeof(totalFrames), 1, f) != 1 ||
        std::fread(trailerMagic, 1, 4, f) != 4 ||
        std::fread(&flags, sizeof(flags), 1, f) != 1) {
        return false;
    }
    if (std::memcmp(trailerMagic, kCompressedIndexTrailerMagic, 4) != 0) return false;
    if (chunkCount > kMaxChunkCount) return false;
    if (indexOffset < static_cast<std::uint64_t>(kHeaderBytes) ||
        indexOffset >= static_cast<std::uint64_t>(fileSize - kTrailerBytes)) {
        return false;
    }

    if (seekFile64(f, static_cast<std::int64_t>(indexOffset), SEEK_SET) != 0) return false;
    std::uint32_t tableCount = 0;
    if (std::fread(&tableCount, sizeof(tableCount), 1, f) != 1 || tableCount != chunkCount) return false;

    chunksOut.resize(chunkCount);
    for (std::uint32_t i = 0; i < chunkCount; ++i) {
        if (!readIndexEntry(f, chunksOut[i])) {
            chunksOut.clear();
            return false;
        }
        if (chunksOut[i].compressedSize > kMaxChunkBytes || chunksOut[i].uncompressedSize > kMaxChunkBytes) {
            chunksOut.clear();
            return false;
        }
    }
    totalFramesOut = totalFrames;
    return true;
}

bool decompressChunkAt(std::FILE* f,
                       const RecordingChunkIndexEntry& entry,
                       std::vector<std::uint8_t>& uncompressedOut,
                       std::string* error) {
    if (entry.compressedSize == 0u || entry.uncompressedSize == 0u ||
        entry.compressedSize > kMaxChunkBytes || entry.uncompressedSize > kMaxChunkBytes) {
        if (error) *error = "invalid FSZ1 chunk dimensions";
        return false;
    }
    if (seekFile64(f, static_cast<std::int64_t>(entry.fileOffset), SEEK_SET) != 0) {
        if (error) *error = "failed to seek to FSZ1 chunk";
        return false;
    }
    std::uint8_t kind = 0;
    ChunkWireHeader ch{};
    if (std::fread(&kind, 1, 1, f) != 1 || kind != 'Z' || !readChunkHeaderAfterKind(f, ch)) {
        if (error) *error = "corrupt FSZ1 chunk header";
        return false;
    }
    if (ch.compressedSize != entry.compressedSize || ch.uncompressedSize != entry.uncompressedSize) {
        if (error) *error = "FSZ1 chunk header mismatches seek index";
        return false;
    }
    std::vector<std::uint8_t> compressed(ch.compressedSize);
    if (std::fread(compressed.data(), 1, compressed.size(), f) != compressed.size()) {
        if (error) *error = "truncated FSZ1 chunk payload";
        return false;
    }
    uncompressedOut.resize(ch.uncompressedSize);
    uLongf destLen = static_cast<uLongf>(ch.uncompressedSize);
    const int zrc = ::uncompress(uncompressedOut.data(), &destLen,
                                 compressed.data(), static_cast<uLong>(compressed.size()));
    if (zrc != Z_OK || destLen != ch.uncompressedSize) {
        uncompressedOut.clear();
        if (error) *error = "zlib decompression failed for FSZ1 chunk";
        return false;
    }
    return true;
}

} // namespace

RecordWriter::~RecordWriter() { close(); }

bool RecordWriter::open(const std::filesystem::path& path, const RecordingHeader& header) {
    close();
    file_ = openFilePortable(path, "wb", L"wb");
    if (!file_) {
        LOG_ERROR("ipc") << "cannot write recording " << path.string();
        return false;
    }
    if (ioBuf_.size() < 256u * 1024u) ioBuf_.resize(256u * 1024u);
    std::setvbuf(file_, ioBuf_.data(), _IOFBF, ioBuf_.size());
    compressed_ = false;
    chunkBuffer_.clear();
    chunkIndex_.clear();
    liveVehicles_.clear();
    liveStores_.clear();
    latestEnvironment_.reset();
    currentChunkFrames_ = 0;
    totalFramesWritten_ = 0;
    chunkHasKeyframe_ = false;

    std::fwrite(kRecMagic, 1, 5, file_);
    std::fwrite(&kVersion, 1, 1, file_);
    writeRecord(file_, header, kHeaderGaps);
    bytes_ = 6 + sizeof(header);
    LOG_INFO("ipc") << "recording to " << path.string();
    return true;
}

bool RecordWriter::openCompressed(const std::filesystem::path& path, const RecordingHeader& header,
                                  std::uint32_t chunkFrames) {
    close();
    file_ = openFilePortable(path, "wb", L"wb");
    if (!file_) {
        LOG_ERROR("ipc") << "cannot write compressed recording " << path.string();
        return false;
    }
    if (ioBuf_.size() < 256u * 1024u) ioBuf_.resize(256u * 1024u);
    std::setvbuf(file_, ioBuf_.data(), _IOFBF, ioBuf_.size());
    compressed_ = true;
    chunkFramesLimit_ = std::clamp<std::uint32_t>(chunkFrames, 4u, 512u);
    chunkBuffer_.clear();
    chunkBuffer_.reserve(256u * 1024u);
    chunkIndex_.clear();
    liveVehicles_.clear();
    liveStores_.clear();
    latestEnvironment_.reset();
    currentChunkFrames_ = 0;
    totalFramesWritten_ = 0;
    currentChunkStartTime_ = 0.0;
    currentChunkEndTime_ = 0.0;
    chunkHasKeyframe_ = false;

    std::fwrite(kCompressedRecordingMagic, 1, 5, file_);
    std::fwrite(&kCompressedRecordingVersion, 1, 1, file_);
    writeRecord(file_, header, kHeaderGaps);
    bytes_ = 6 + sizeof(header);
    LOG_INFO("ipc") << "recording compressed (FSZ1, chunk=" << chunkFramesLimit_ << ") to " << path.string();
    return true;
}

void RecordWriter::appendRawBytes(const void* data, std::size_t size) {
    if (!file_ || size == 0) return;
    if (compressed_) {
        beginCompressedChunkIfNeeded();
        const auto* p = static_cast<const std::uint8_t*>(data);
        chunkBuffer_.insert(chunkBuffer_.end(), p, p + size);
    } else {
        std::fwrite(data, 1, size, file_);
        bytes_ += size;
    }
}

void RecordWriter::beginCompressedChunkIfNeeded() {
    if (!compressed_ || chunkHasKeyframe_) return;
    chunkHasKeyframe_ = true;
    const std::uint8_t kind = 'K';
    appendScalarToBuffer(chunkBuffer_, kind);

    // Emit alive vehicles so any single chunk is independently random-access seekable.
    std::vector<std::pair<std::uint32_t, RecordedVehicle>> aliveRows;
    aliveRows.reserve(liveVehicles_.size());
    for (const auto& [slot, row] : liveVehicles_) {
        if (row.alive) aliveRows.emplace_back(slot, row);
    }
    const auto vCount = static_cast<std::uint32_t>(aliveRows.size());
    appendScalarToBuffer(chunkBuffer_, vCount);
    for (const auto& [slot, row] : aliveRows) {
        appendScalarToBuffer(chunkBuffer_, slot);
        appendRecordToBuffer(chunkBuffer_, row, kRowGaps);
    }

    const auto sCount = static_cast<std::uint32_t>(liveStores_.size());
    appendScalarToBuffer(chunkBuffer_, sCount);
    for (const auto& [slot, stores] : liveStores_) {
        const auto mCount = static_cast<std::uint32_t>(std::min<std::size_t>(stores.size(), kMissionStores));
        appendScalarToBuffer(chunkBuffer_, slot);
        appendScalarToBuffer(chunkBuffer_, mCount);
        for (std::uint32_t i = 0; i < mCount; ++i) {
            appendRecordToBuffer(chunkBuffer_, stores[i], kNoGaps);
        }
    }

    const std::uint8_t hasEnv = latestEnvironment_.has_value() ? 1u : 0u;
    appendScalarToBuffer(chunkBuffer_, hasEnv);
    if (latestEnvironment_) {
        const auto envSize = static_cast<std::uint32_t>(sizeof(sim::EnvironmentState));
        appendScalarToBuffer(chunkBuffer_, envSize);
        appendRecordToBuffer(chunkBuffer_, *latestEnvironment_, kNoGaps);
    }
}

bool RecordWriter::flushCompressedChunk() {
    if (!file_ || !compressed_ || chunkBuffer_.empty()) return true;
    if (chunkBuffer_.size() > kMaxChunkBytes) {
        LOG_ERROR("ipc") << "FSZ1 chunk exceeds maximum uncompressed size";
        return false;
    }

    const std::int64_t offset = tellFile64(file_);
    if (offset < 0) return false;

    const uLong srcLen = static_cast<uLong>(chunkBuffer_.size());
    uLongf dstLen = ::compressBound(srcLen);
    if (compressScratch_.size() < static_cast<std::size_t>(dstLen)) {
        compressScratch_.resize(static_cast<std::size_t>(dstLen));
    }
    const int zrc = ::compress2(compressScratch_.data(), &dstLen, chunkBuffer_.data(), srcLen, Z_BEST_SPEED);
    if (zrc != Z_OK || dstLen == 0u || dstLen > kMaxChunkBytes) {
        LOG_ERROR("ipc") << "zlib compress2 failed with code " << zrc;
        return false;
    }

    ChunkWireHeader ch{};
    ch.uncompressedSize = static_cast<std::uint32_t>(srcLen);
    ch.compressedSize = static_cast<std::uint32_t>(dstLen);
    ch.frameCount = currentChunkFrames_;
    ch.startSimTime = currentChunkStartTime_;
    ch.endSimTime = currentChunkEndTime_;

    if (!writeChunkHeader(file_, ch) ||
        std::fwrite(compressScratch_.data(), 1, static_cast<std::size_t>(dstLen), file_) != static_cast<std::size_t>(dstLen)) {
        return false;
    }
    bytes_ += 29u + static_cast<std::uint64_t>(dstLen);

    RecordingChunkIndexEntry idx{};
    idx.fileOffset = static_cast<std::uint64_t>(offset);
    idx.compressedSize = ch.compressedSize;
    idx.uncompressedSize = ch.uncompressedSize;
    idx.firstFrameIndex = totalFramesWritten_ - currentChunkFrames_;
    idx.frameCount = currentChunkFrames_;
    idx.startSimTime = currentChunkStartTime_;
    idx.endSimTime = currentChunkEndTime_;
    chunkIndex_.push_back(idx);

    chunkBuffer_.clear();
    currentChunkFrames_ = 0;
    currentChunkStartTime_ = 0.0;
    currentChunkEndTime_ = 0.0;
    chunkHasKeyframe_ = false;
    return true;
}

bool RecordWriter::writeCompressedIndexFooter() {
    if (!file_ || !compressed_) return true;
    const std::int64_t indexOffset = tellFile64(file_);
    if (indexOffset < 0) return false;

    const auto chunkCount = static_cast<std::uint32_t>(chunkIndex_.size());
    if (std::fwrite(&chunkCount, sizeof(chunkCount), 1, file_) != 1) return false;
    for (const auto& entry : chunkIndex_) {
        if (!writeIndexEntry(file_, entry)) return false;
    }

    const std::uint64_t idxOffU64 = static_cast<std::uint64_t>(indexOffset);
    const std::uint32_t flags = 0;
    if (std::fwrite(&idxOffU64, sizeof(idxOffU64), 1, file_) != 1 ||
        std::fwrite(&chunkCount, sizeof(chunkCount), 1, file_) != 1 ||
        std::fwrite(&totalFramesWritten_, sizeof(totalFramesWritten_), 1, file_) != 1 ||
        std::fwrite(kCompressedIndexTrailerMagic, 1, 4, file_) != 4 ||
        std::fwrite(&flags, sizeof(flags), 1, file_) != 1) {
        return false;
    }
    bytes_ += sizeof(chunkCount) + static_cast<std::uint64_t>(chunkCount) * 40u + 24u;
    return true;
}

void RecordWriter::writeVehicle(std::uint32_t slot, const RecordedVehicle& row) {
    if (!file_) return;
    const std::uint8_t kind = 'T';
    unsigned char padded[sizeof(RecordedVehicle)];
    zeroPaddedBytes(row, kRowGaps, padded);
    if (compressed_) {
        beginCompressedChunkIfNeeded();
        appendScalarToBuffer(chunkBuffer_, kind);
        appendScalarToBuffer(chunkBuffer_, slot);
        chunkBuffer_.insert(chunkBuffer_.end(), padded, padded + sizeof(padded));
        if (row.alive) {
            liveVehicles_[slot] = row;
        } else {
            liveVehicles_.erase(slot);
            liveStores_.erase(slot);
        }
    } else {
        std::fwrite(&kind, 1, 1, file_);
        std::fwrite(&slot, sizeof(slot), 1, file_);
        std::fwrite(padded, sizeof(padded), 1, file_);
        bytes_ += 1 + sizeof(slot) + sizeof(row);
    }
}

void RecordWriter::writeSnapshot(double simTime, const std::vector<std::pair<std::uint32_t, VehicleSample>>& samples) {
    if (!file_) return;
    const std::uint8_t kind = 'S';
    const SnapshotHead head{simTime, static_cast<std::uint32_t>(samples.size())};
    if (compressed_) {
        beginCompressedChunkIfNeeded();
        appendScalarToBuffer(chunkBuffer_, kind);
        appendRecordToBuffer(chunkBuffer_, head, kHeadGaps);
        for (const auto& [slot, sample] : samples) {
            appendScalarToBuffer(chunkBuffer_, slot);
            appendRecordToBuffer(chunkBuffer_, sample, kSampleGaps);
        }
        if (currentChunkFrames_ == 0) currentChunkStartTime_ = simTime;
        currentChunkEndTime_ = simTime;
        ++currentChunkFrames_;
        ++totalFramesWritten_;
        if (currentChunkFrames_ >= chunkFramesLimit_) {
            (void)flushCompressedChunk();
        }
    } else {
        std::fwrite(&kind, 1, 1, file_);
        writeRecord(file_, head, kHeadGaps);
        for (const auto& [slot, sample] : samples) {
            std::fwrite(&slot, sizeof(slot), 1, file_);
            writeRecord(file_, sample, kSampleGaps);
        }
        bytes_ += 1 + sizeof(head) + samples.size() * (sizeof(std::uint32_t) + sizeof(VehicleSample));
    }
}

void RecordWriter::writeStores(std::uint32_t slot, const std::vector<MissionStore>& stores) {
    if (!file_) return;
    const std::uint8_t kind = 'M';
    const auto count = static_cast<std::uint32_t>(stores.size());
    if (compressed_) {
        beginCompressedChunkIfNeeded();
        appendScalarToBuffer(chunkBuffer_, kind);
        appendScalarToBuffer(chunkBuffer_, slot);
        appendScalarToBuffer(chunkBuffer_, count);
        for (const MissionStore& store : stores) appendRecordToBuffer(chunkBuffer_, store, kNoGaps);
        liveStores_[slot] = stores;
    } else {
        std::fwrite(&kind, 1, 1, file_);
        std::fwrite(&slot, sizeof(slot), 1, file_);
        std::fwrite(&count, sizeof(count), 1, file_);
        for (const MissionStore& store : stores) writeRecord(file_, store, kNoGaps);
        bytes_ += 1 + 2 * sizeof(std::uint32_t) + count * sizeof(MissionStore);
    }
}

void RecordWriter::writeEnvironment(const sim::EnvironmentState& environment) {
    if (!file_) return;
    const std::uint8_t kind = 'E';
    const auto size = static_cast<std::uint32_t>(sizeof(environment));
    if (compressed_) {
        beginCompressedChunkIfNeeded();
        appendScalarToBuffer(chunkBuffer_, kind);
        appendScalarToBuffer(chunkBuffer_, size);
        appendRecordToBuffer(chunkBuffer_, environment, kNoGaps);
        latestEnvironment_ = environment;
    } else {
        std::fwrite(&kind, 1, 1, file_);
        std::fwrite(&size, sizeof(size), 1, file_);
        writeRecord(file_, environment, kNoGaps);
        bytes_ += 1 + sizeof(size) + sizeof(environment);
    }
}

void RecordWriter::writeEvent(const EngagementEvent& event) {
    if (!file_) return;
    const std::uint8_t kind = 'V';
    const auto size = static_cast<std::uint32_t>(sizeof(event));
    if (compressed_) {
        beginCompressedChunkIfNeeded();
        appendScalarToBuffer(chunkBuffer_, kind);
        appendScalarToBuffer(chunkBuffer_, size);
        appendRecordToBuffer(chunkBuffer_, event, kNoGaps);
    } else {
        std::fwrite(&kind, 1, 1, file_);
        std::fwrite(&size, sizeof(size), 1, file_);
        writeRecord(file_, event, kNoGaps);
        bytes_ += 1 + sizeof(size) + sizeof(event);
    }
}

void RecordWriter::close() {
    if (file_) (void)finishV1();
}

bool RecordWriter::finishV1() {
    if (!file_) return false;
    bool ok = true;
    if (compressed_) {
        ok = flushCompressedChunk() && writeCompressedIndexFooter();
    }
    auto* file = file_;
    file_ = nullptr;
    compressed_ = false;
    chunkBuffer_.clear();
    liveVehicles_.clear();
    liveStores_.clear();
    latestEnvironment_.reset();
    const bool written = std::ferror(file) == 0;
    const bool flushed = std::fflush(file) == 0;
    const std::int64_t finalSize = tellFile64(file);
    if (finalSize >= 0) bytes_ = static_cast<std::uint64_t>(finalSize);
    const bool closed = std::fclose(file) == 0;
    return ok && written && flushed && closed;
}

void RecordWriter::writeWeaponControls(double simTime, const std::vector<ms::WeaponControlSnapshotV1>& controls) {
    if (!file_) return;
    const std::uint8_t kind = 'F';
    const auto count = static_cast<std::uint32_t>(controls.size());
    if (controls.size() > 65536u) return;
    const std::uint32_t size = 16u + count * static_cast<std::uint32_t>(sizeof(WeaponControlsWireV1));
    std::vector<WeaponControlsWireV1> rows(count);
    for (std::size_t i = 0; i < controls.size(); ++i) {
        if (!encodeWeaponControls(controls[i], rows[i])) return;
    }
    const std::uint32_t version = 1u;
    if (compressed_) {
        beginCompressedChunkIfNeeded();
        appendScalarToBuffer(chunkBuffer_, kind);
        appendScalarToBuffer(chunkBuffer_, size);
        appendScalarToBuffer(chunkBuffer_, simTime);
        appendScalarToBuffer(chunkBuffer_, count);
        appendScalarToBuffer(chunkBuffer_, version);
        if (count) {
            const auto* p = reinterpret_cast<const std::uint8_t*>(rows.data());
            chunkBuffer_.insert(chunkBuffer_.end(), p, p + static_cast<std::size_t>(count) * sizeof(WeaponControlsWireV1));
        }
    } else {
        std::fwrite(&kind, 1, 1, file_);
        std::fwrite(&size, sizeof(size), 1, file_);
        std::fwrite(&simTime, sizeof(simTime), 1, file_);
        std::fwrite(&count, sizeof(count), 1, file_);
        std::fwrite(&version, sizeof(version), 1, file_);
        if (count) std::fwrite(rows.data(), sizeof(WeaponControlsWireV1), count, file_);
        bytes_ += 1 + sizeof(size) + size;
    }
}

bool Recording::isCompressedFile(const std::filesystem::path& path) noexcept {
    std::FILE* f = openFilePortable(path, "rb", L"rb");
    if (!f) return false;
    char magic[5] = {};
    const bool ok = std::fread(magic, 1, 5, f) == 5 &&
                    std::memcmp(magic, kCompressedRecordingMagic, 5) == 0;
    std::fclose(f);
    return ok;
}

std::size_t Recording::findFrameIndex(double simTime) const noexcept {
    if (frames_.empty()) return kNoFrame;
    if (simTime <= frames_.front().simTime) return 0;
    if (simTime >= frames_.back().simTime) return frames_.size() - 1;
    auto it = std::upper_bound(frames_.begin(), frames_.end(), simTime,
                               [](double t, const Frame& f) noexcept { return t < f.simTime; });
    if (it == frames_.begin()) return 0;
    return static_cast<std::size_t>((it - frames_.begin()) - 1);
}

bool Recording::load(const std::filesystem::path& path, std::string* error) {
    frames_.clear();
    std::FILE* f = openFilePortable(path, "rb", L"rb");
    if (!f) {
        if (error) *error = "cannot open " + path.string();
        return false;
    }
    char magic[5] = {};
    std::uint8_t version = 0;
    if (std::fread(magic, 1, 5, f) != 5 || std::fread(&version, 1, 1, f) != 1) {
        std::fclose(f);
        if (error) *error = "not an fsim recording: " + path.string();
        return false;
    }

    const bool isRaw = std::memcmp(magic, kRecMagic, 5) == 0;
    const bool isCompressed = std::memcmp(magic, kCompressedRecordingMagic, 5) == 0;
    if ((!isRaw && !isCompressed) ||
        (isRaw && (version < 1 || version > kVersion)) ||
        (isCompressed && version != kCompressedRecordingVersion) ||
        std::fread(&header_, sizeof(header_), 1, f) != 1) {
        std::fclose(f);
        if (error) *error = "not an fsim recording: " + path.string();
        return false;
    }

    Frame pending; // table changes accumulate until the next snapshot
    double controlsTime = std::numeric_limits<double>::quiet_NaN();

    if (isRaw) {
        FileStreamReader reader{f};
        if (!decodeRecordStream(reader, version, header_, pending, controlsTime, frames_, nullptr, error)) {
            std::fclose(f);
            frames_.clear();
            return false;
        }
    } else {
        // Chunked compressed FSZ1 container: read sequentially across 'Z' chunks (tolerant even if EOF index is absent).
        std::vector<std::uint8_t> compressed;
        std::vector<std::uint8_t> uncompressed;
        for (;;) {
            std::uint8_t kind = 0;
            if (std::fread(&kind, 1, 1, f) != 1 || kind != 'Z') break;
            ChunkWireHeader ch{};
            if (!readChunkHeaderAfterKind(f, ch)) break;
            if (ch.compressedSize == 0u || ch.uncompressedSize == 0u ||
                ch.compressedSize > kMaxChunkBytes || ch.uncompressedSize > kMaxChunkBytes) {
                std::fclose(f);
                frames_.clear();
                if (error) *error = "corrupt FSZ1 chunk size in " + path.string();
                return false;
            }
            compressed.resize(ch.compressedSize);
            if (std::fread(compressed.data(), 1, compressed.size(), f) != compressed.size()) break;
            uncompressed.resize(ch.uncompressedSize);
            uLongf destLen = static_cast<uLongf>(ch.uncompressedSize);
            const int zrc = ::uncompress(uncompressed.data(), &destLen,
                                         compressed.data(), static_cast<uLong>(compressed.size()));
            if (zrc != Z_OK || destLen != ch.uncompressedSize) {
                std::fclose(f);
                frames_.clear();
                if (error) *error = "zlib decompression error in " + path.string();
                return false;
            }
            MemoryStreamReader mem{uncompressed.data(), uncompressed.size(), 0};
            if (!decodeRecordStream(mem, kVersion, header_, pending, controlsTime, frames_, nullptr, error)) {
                std::fclose(f);
                frames_.clear();
                return false;
            }
        }
    }

    std::fclose(f);
    if (!pending.tableChanges.empty() || !pending.storeChanges.empty() || pending.environment || !pending.events.empty()) {
        if (frames_.empty()) frames_.push_back(Frame{});
        if (pending.environment) frames_.back().environment = pending.environment;
        auto& events = frames_.back().events;
        events.insert(events.end(), pending.events.begin(), pending.events.end());
        auto& last = frames_.back().tableChanges;
        last.insert(last.end(), pending.tableChanges.begin(), pending.tableChanges.end());
        auto& stores = frames_.back().storeChanges;
        for (auto& s : pending.storeChanges) stores.push_back(std::move(s));
    }
    LOG_INFO("ipc") << "recording " << path.string() << (isCompressed ? " [FSZ1]" : "") << ": "
                    << frames_.size() << " frames, " << duration() << " s";
    return !frames_.empty();
}

bool Recording::saveCompressed(const std::filesystem::path& path, std::string* error,
                               std::uint32_t chunkFrames) const {
    if (frames_.empty()) {
        if (error) *error = "cannot save empty recording";
        return false;
    }
    RecordWriter writer;
    if (!writer.openCompressed(path, header_, chunkFrames)) {
        if (error) *error = "cannot open compressed recording for write: " + path.string();
        return false;
    }
    for (const auto& frame : frames_) {
        for (const auto& [slot, row] : frame.tableChanges) writer.writeVehicle(slot, row);
        for (const auto& [slot, stores] : frame.storeChanges) writer.writeStores(slot, stores);
        if (frame.environment) writer.writeEnvironment(*frame.environment);
        for (const auto& ev : frame.events) writer.writeEvent(ev);
        if (!frame.weaponControls.empty()) writer.writeWeaponControls(frame.simTime, frame.weaponControls);
        writer.writeSnapshot(frame.simTime, frame.samples);
    }
    if (!writer.finishV1()) {
        if (error) *error = "failed flushing compressed recording: " + path.string();
        return false;
    }
    return true;
}

bool Recording::compressFile(const std::filesystem::path& srcPath, const std::filesystem::path& dstPath,
                             std::string* error, std::uint32_t chunkFrames) {
    Recording rec;
    if (!rec.load(srcPath, error)) return false;
    return rec.saveCompressed(dstPath, error, chunkFrames);
}

IndexedRecordingReader::~IndexedRecordingReader() { close(); }

void IndexedRecordingReader::close() noexcept {
    if (file_) {
        std::fclose(file_);
        file_ = nullptr;
    }
    chunks_.clear();
    totalFrames_ = 0;
    cachedChunkIdx_ = static_cast<std::size_t>(-1);
    cachedChunk_ = DecodedChunk{};
    chunksDecompressed_ = 0;
}

bool IndexedRecordingReader::open(const std::filesystem::path& path, std::string* error) {
    close();
    file_ = openFilePortable(path, "rb", L"rb");
    if (!file_) {
        if (error) *error = "cannot open " + path.string();
        return false;
    }
    char magic[5] = {};
    std::uint8_t version = 0;
    if (std::fread(magic, 1, 5, file_) != 5 ||
        std::memcmp(magic, kCompressedRecordingMagic, 5) != 0 ||
        std::fread(&version, 1, 1, file_) != 1 ||
        version != kCompressedRecordingVersion ||
        std::fread(&header_, sizeof(header_), 1, file_) != 1) {
        close();
        if (error) *error = "not a chunked FSZ1 recording: " + path.string();
        return false;
    }
    std::vector<RecordingChunkIndexEntry> allChunks;
    std::uint32_t totalFrames = 0;
    if (!readCompressedIndexFromFooter(file_, allChunks, totalFrames)) {
        // Crash-resilient fallback: if recording terminated before finishV1() wrote the EOF seek index,
        // scan 'Z' chunk headers sequentially (skipping payloads via O(1) seek without decompressing!).
        constexpr std::int64_t kHeaderBytes = 6 + static_cast<std::int64_t>(sizeof(RecordingHeader));
        if (seekFile64(file_, 0, SEEK_END) != 0) {
            close();
            if (error) *error = "missing or invalid FSZ1 seek index footer: " + path.string();
            return false;
        }
        const std::int64_t fileLen = tellFile64(file_);
        if (fileLen <= kHeaderBytes || seekFile64(file_, kHeaderBytes, SEEK_SET) != 0) {
            close();
            if (error) *error = "missing or invalid FSZ1 seek index footer: " + path.string();
            return false;
        }
        allChunks.clear();
        totalFrames = 0;
        for (std::uint32_t ci = 0; ci < kMaxChunkCount; ++ci) {
            const std::int64_t chunkOff = tellFile64(file_);
            if (chunkOff < kHeaderBytes || chunkOff + 29 > fileLen) break;
            std::uint8_t kind = 0;
            ChunkWireHeader ch{};
            if (std::fread(&kind, 1, 1, file_) != 1 || kind != 'Z' || !readChunkHeaderAfterKind(file_, ch)) break;
            if (ch.compressedSize == 0u || ch.uncompressedSize == 0u ||
                ch.compressedSize > kMaxChunkBytes || ch.uncompressedSize > kMaxChunkBytes) {
                break;
            }
            const std::int64_t payloadEnd = chunkOff + 29 + static_cast<std::int64_t>(ch.compressedSize);
            if (payloadEnd > fileLen || seekFile64(file_, payloadEnd, SEEK_SET) != 0) break;
            if (totalFrames > std::numeric_limits<std::uint32_t>::max() - ch.frameCount) break;

            RecordingChunkIndexEntry e{};
            e.fileOffset = static_cast<std::uint64_t>(chunkOff);
            e.compressedSize = ch.compressedSize;
            e.uncompressedSize = ch.uncompressedSize;
            e.firstFrameIndex = totalFrames;
            e.frameCount = ch.frameCount;
            e.startSimTime = ch.startSimTime;
            e.endSimTime = ch.endSimTime;
            allChunks.push_back(e);
            totalFrames += ch.frameCount;
        }
        if (allChunks.empty() || totalFrames == 0u) {
            close();
            if (error) *error = "missing or invalid FSZ1 seek index footer: " + path.string();
            return false;
        }
        LOG_WARN("ipc") << "recovered " << allChunks.size() << " chunks (" << totalFrames
                        << " frames) from unfinalized FSZ1 recording: " << path.string();
    }
    // Keep only chunks containing at least one snapshot frame in the time-searchable index.
    chunks_.reserve(allChunks.size());
    for (const auto& c : allChunks) {
        if (c.frameCount > 0u) chunks_.push_back(c);
    }
    totalFrames_ = totalFrames;
    if (chunks_.empty() || totalFrames_ == 0u) {
        close();
        if (error) *error = "FSZ1 recording contains no snapshot frames: " + path.string();
        return false;
    }
    return true;
}

std::size_t IndexedRecordingReader::findChunkForTime(double simTime) const noexcept {
    if (chunks_.empty()) return static_cast<std::size_t>(-1);
    if (simTime <= chunks_.front().startSimTime) return 0;
    if (simTime >= chunks_.back().startSimTime) return chunks_.size() - 1;
    // Greatest chunk index whose startSimTime <= simTime (O(log C)).
    auto it = std::upper_bound(chunks_.begin(), chunks_.end(), simTime,
                               [](double t, const RecordingChunkIndexEntry& c) noexcept {
                                   return t < c.startSimTime;
                               });
    if (it == chunks_.begin()) return 0;
    return static_cast<std::size_t>((it - chunks_.begin()) - 1);
}

bool IndexedRecordingReader::loadChunk(std::size_t chunkIdx, std::string* error) {
    if (cachedChunkIdx_ == chunkIdx) return true;
    if (!file_ || chunkIdx >= chunks_.size()) {
        if (error) *error = "chunk index out of range";
        return false;
    }
    std::vector<std::uint8_t> raw;
    if (!decompressChunkAt(file_, chunks_[chunkIdx], raw, error)) return false;

    DecodedChunk decoded;
    Recording::Frame pending;
    double controlsTime = std::numeric_limits<double>::quiet_NaN();
    ChunkKeyframeOut kfOut{&decoded.keyframeVehicles, &decoded.keyframeStores, &decoded.keyframeEnvironment};
    MemoryStreamReader mem{raw.data(), raw.size(), 0};
    if (!decodeRecordStream(mem, kVersion, header_, pending, controlsTime, decoded.frames, &kfOut, error)) {
        return false;
    }
    if (decoded.frames.empty()) {
        if (error) *error = "decompressed FSZ1 chunk has no frames";
        return false;
    }
    cachedChunk_ = std::move(decoded);
    cachedChunkIdx_ = chunkIdx;
    ++chunksDecompressed_;
    return true;
}

bool IndexedRecordingReader::readFrameAt(double simTime,
                                         Recording::Frame& outFrame,
                                         std::vector<std::pair<std::uint32_t, RecordedVehicle>>* outActiveVehicles,
                                         std::string* error) {
    if (!file_ || chunks_.empty()) {
        if (error) *error = "indexed recording reader is not open";
        return false;
    }
    const std::size_t cIdx = findChunkForTime(simTime);
    if (!loadChunk(cIdx, error)) return false;

    const auto& frames = cachedChunk_.frames;
    std::size_t localIdx = 0;
    if (simTime >= frames.back().simTime) {
        localIdx = frames.size() - 1;
    } else if (simTime > frames.front().simTime) {
        auto it = std::upper_bound(frames.begin(), frames.end(), simTime,
                                   [](double t, const Recording::Frame& f) noexcept { return t < f.simTime; });
        localIdx = (it == frames.begin()) ? 0 : static_cast<std::size_t>((it - frames.begin()) - 1);
    }

    outFrame = frames[localIdx];
    if (outActiveVehicles) {
        std::map<std::uint32_t, RecordedVehicle> table = cachedChunk_.keyframeVehicles;
        for (std::size_t i = 0; i <= localIdx; ++i) {
            for (const auto& [slot, row] : frames[i].tableChanges) {
                if (row.alive) table[slot] = row;
                else table.erase(slot);
            }
        }
        outActiveVehicles->clear();
        outActiveVehicles->reserve(table.size());
        for (const auto& [slot, row] : table) {
            outActiveVehicles->emplace_back(slot, row);
        }
    }
    return true;
}

} // namespace fsim::ipc
