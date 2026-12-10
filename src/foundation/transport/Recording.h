#pragma once

// Recording of a world to a file and playback (design 9.5 "Recorder"): the writer and the reader of the format
// contracts/recording/RecordingFormat.h defines - its records, magic, version and frozen strides.

#include "contracts/recording/RecordingFormat.h"
#include "fsim/WeaponControls.h"

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace fsim::ipc {

/// Compressed chunked recording container magic ("FSZ1\0", version 1).
/// Raw FSREC v1..v8 remains the default and is 100% byte-identical; FSZ1 is an opt-in
/// zlib-compressed chunked container with keyframe snapshots and an EOF seek index.
inline constexpr char kCompressedRecordingMagic[5] = {'F', 'S', 'Z', '1', '\0'};
inline constexpr std::uint8_t kCompressedRecordingVersion = 1;
inline constexpr char kCompressedIndexTrailerMagic[4] = {'F', 'S', 'Z', 'I'};

/// One independently compressed chunk in an FSZ1 recording's EOF seek index.
struct RecordingChunkIndexEntry {
    std::uint64_t fileOffset = 0;       ///< Byte offset of the 'Z' chunk header in the file
    std::uint32_t compressedSize = 0;   ///< Compressed zlib payload bytes
    std::uint32_t uncompressedSize = 0; ///< Uncompressed record stream bytes
    std::uint32_t firstFrameIndex = 0;  ///< 0-based index of the first snapshot frame in this chunk
    std::uint32_t frameCount = 0;       ///< Number of snapshot frames stored in this chunk
    double startSimTime = 0.0;          ///< First frame's simulation time (s)
    double endSimTime = 0.0;            ///< Last frame's simulation time (s)
};

class RecordWriter {
public:
    RecordWriter() = default;
    ~RecordWriter();
    RecordWriter(const RecordWriter&) = delete;
    RecordWriter& operator=(const RecordWriter&) = delete;

    /// Open a raw FSREC v8 recording file (frozen byte-exact format).
    bool open(const std::filesystem::path& path, const RecordingHeader& header);
    /// Open a chunked zlib-compressed FSZ1 recording file with an O(log C) random-access seek index.
    /// `chunkFrames` is clamped to [4, 512] (default 64 frames per independently seekable chunk).
    bool openCompressed(const std::filesystem::path& path, const RecordingHeader& header,
                        std::uint32_t chunkFrames = 64);
    bool isOpen() const noexcept { return file_ != nullptr; }
    bool isCompressed() const noexcept { return compressed_; }
    void writeVehicle(std::uint32_t slot, const RecordedVehicle& row);
    /// `samples` are the alive slots only (slot index + sample).
    void writeSnapshot(double simTime, const std::vector<std::pair<std::uint32_t, VehicleSample>>& samples);
    /// A vehicle's stores (MS-7), station by station, whenever they change: in force from the next snapshot.
    void writeStores(std::uint32_t slot, const std::vector<MissionStore>& stores);
    /// The world's environment, whenever it changes: in force from the next snapshot.
    void writeEnvironment(const sim::EnvironmentState& environment);
    /// An engagement's event (MS-7h), as it happens: it belongs to the next snapshot.
    void writeEvent(const EngagementEvent& event);
    void writeWeaponControls(double simTime,const std::vector<ms::WeaponControlSnapshotV1>& controls);
    void close();
    /// Checked flush and close for optional capture completion. No open writer
    /// is a refusal; the original void close and file format stay unchanged.
    bool finishV1();
    std::uint64_t bytesWritten() const noexcept { return bytes_; }
    std::uint32_t compressedChunkCount() const noexcept { return static_cast<std::uint32_t>(chunkIndex_.size()); }

private:
    void appendRawBytes(const void* data, std::size_t size);
    void beginCompressedChunkIfNeeded();
    bool flushCompressedChunk();
    bool writeCompressedIndexFooter();

    std::FILE* file_ = nullptr;
    std::uint64_t bytes_ = 0;
    bool compressed_ = false;
    std::uint32_t chunkFramesLimit_ = 64;
    std::uint32_t currentChunkFrames_ = 0;
    std::uint32_t totalFramesWritten_ = 0;
    double currentChunkStartTime_ = 0.0;
    double currentChunkEndTime_ = 0.0;
    bool chunkHasKeyframe_ = false;
    std::vector<std::uint8_t> chunkBuffer_;
    std::vector<std::uint8_t> compressScratch_;
    std::vector<char> ioBuf_;
    std::vector<RecordingChunkIndexEntry> chunkIndex_;
    std::map<std::uint32_t, RecordedVehicle> liveVehicles_;
    std::map<std::uint32_t, std::vector<MissionStore>> liveStores_;
    std::optional<sim::EnvironmentState> latestEnvironment_;
};

/// Whole recording in memory, frames indexed by simulation time.
class Recording {
public:
    static constexpr std::size_t kNoFrame = static_cast<std::size_t>(-1);

    struct Frame {
        double simTime = 0.0;
        std::vector<std::pair<std::uint32_t, VehicleSample>> samples;
        /// Table changes that happened at or before this frame since the previous one.
        std::vector<std::pair<std::uint32_t, RecordedVehicle>> tableChanges;
        /// Vehicles' stores as they changed since the previous frame (each the whole list, station by station).
        std::vector<std::pair<std::uint32_t, std::vector<MissionStore>>> storeChanges;
        /// The environment, where it changed since the previous frame (a recording before version 4 has none: the
        /// viewer's defaults).
        std::optional<sim::EnvironmentState> environment;
        /// Engagement events since the previous frame (MS-7h; before version 5, none).
        std::vector<EngagementEvent> events;
        std::vector<ms::WeaponControlSnapshotV1> weaponControls;
    };

    /// Transparently loads either raw FSREC (v1..v8) or chunked compressed FSZ1 recordings.
    bool load(const std::filesystem::path& path, std::string* error = nullptr);
    /// Save this recording into a chunked zlib-compressed FSZ1 container with seek index.
    bool saveCompressed(const std::filesystem::path& path, std::string* error = nullptr,
                        std::uint32_t chunkFrames = 64) const;
    /// Convert any raw FSREC or FSZ1 file into a chunked compressed FSZ1 recording file.
    static bool compressFile(const std::filesystem::path& srcPath, const std::filesystem::path& dstPath,
                             std::string* error = nullptr, std::uint32_t chunkFrames = 64);
    /// Detect whether `path` starts with the FSZ1 chunked-compressed recording header.
    static bool isCompressedFile(const std::filesystem::path& path) noexcept;

    /// O(log N) binary search returning the greatest frame index with `frames()[i].simTime <= simTime`
    /// (clamped to 0 if `simTime < frames().front().simTime`, or `kNoFrame` when empty).
    std::size_t findFrameIndex(double simTime) const noexcept;

    const RecordingHeader& header() const noexcept { return header_; }
    const std::vector<Frame>& frames() const noexcept { return frames_; }
    double duration() const noexcept { return frames_.empty() ? 0.0 : frames_.back().simTime - frames_.front().simTime; }

private:
    RecordingHeader header_;
    std::vector<Frame> frames_;
};

/// Streaming O(log C) random-access reader for chunked compressed FSZ1 recordings.
/// Reads only the 94-byte header + EOF chunk index on open(), and decompresses at most
/// a single self-contained chunk on each seek/read without loading the whole file into RAM.
class IndexedRecordingReader {
public:
    IndexedRecordingReader() = default;
    ~IndexedRecordingReader();
    IndexedRecordingReader(const IndexedRecordingReader&) = delete;
    IndexedRecordingReader& operator=(const IndexedRecordingReader&) = delete;

    bool open(const std::filesystem::path& path, std::string* error = nullptr);
    void close() noexcept;
    bool isOpen() const noexcept { return file_ != nullptr; }

    const RecordingHeader& header() const noexcept { return header_; }
    const std::vector<RecordingChunkIndexEntry>& chunks() const noexcept { return chunks_; }
    std::size_t chunkCount() const noexcept { return chunks_.size(); }
    std::uint32_t frameCount() const noexcept { return totalFrames_; }
    double startTime() const noexcept { return chunks_.empty() ? 0.0 : chunks_.front().startSimTime; }
    double endTime() const noexcept { return chunks_.empty() ? 0.0 : chunks_.back().endSimTime; }
    double duration() const noexcept { return chunks_.empty() ? 0.0 : endTime() - startTime(); }

    /// O(log C) binary search for the chunk covering `simTime`.
    std::size_t findChunkForTime(double simTime) const noexcept;

    /// Decompress only the single chunk containing `simTime` (with 1-chunk hot cache) and return
    /// the latest frame with `frame.simTime <= simTime`. If `outActiveVehicles` is non-null,
    /// populates the complete reconstructed vehicle table at that timestamp using the chunk keyframe.
    bool readFrameAt(double simTime,
                     Recording::Frame& outFrame,
                     std::vector<std::pair<std::uint32_t, RecordedVehicle>>* outActiveVehicles = nullptr,
                     std::string* error = nullptr);

    /// Number of disk chunk decompressions performed since open() (useful for telemetry & tests).
    std::uint64_t chunksDecompressed() const noexcept { return chunksDecompressed_; }

private:
    struct DecodedChunk {
        std::map<std::uint32_t, RecordedVehicle> keyframeVehicles;
        std::map<std::uint32_t, std::vector<MissionStore>> keyframeStores;
        std::optional<sim::EnvironmentState> keyframeEnvironment;
        std::vector<Recording::Frame> frames;
    };

    bool loadChunk(std::size_t chunkIdx, std::string* error);

    std::FILE* file_ = nullptr;
    RecordingHeader header_{};
    std::vector<RecordingChunkIndexEntry> chunks_;
    std::uint32_t totalFrames_ = 0;
    std::size_t cachedChunkIdx_ = static_cast<std::size_t>(-1);
    DecodedChunk cachedChunk_;
    std::uint64_t chunksDecompressed_ = 0;
};

} // namespace fsim::ipc
