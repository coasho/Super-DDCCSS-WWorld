#pragma once

#include "fsim/GroundProvider.h"

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <optional>
#ifndef _WIN32
#include <shared_mutex>
#endif
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace fsim::io {

/// A decoded elevation tile: `size` x `size` metres above the ellipsoid, row 0 = north.
struct ElevationTile {
    std::uint32_t size = 0;
    std::vector<float> heights;
    bool valid() const noexcept { return size >= 2 && heights.size() == static_cast<std::size_t>(size) * size; }
};

/// Decode a Terrarium PNG (AWS terrain tiles: h = R*256 + G + B/256 - 32768)
/// into metres. Bathymetry is clamped to sea level, matching the viewer.
/// Returns an invalid tile if the bytes are not a decodable image.
ElevationTile decodeTerrariumPng(const std::vector<std::uint8_t>& png);

/// Read a PNG file as one grey channel (row 0 its top). False when it cannot be read.
bool readGreyPng(const std::filesystem::path& path, std::vector<std::uint8_t>& pixels, std::uint32_t& width, std::uint32_t& height);
/// The same as four channels, red green blue alpha (row 0 its top).
bool readRgbaPng(const std::filesystem::path& path, std::vector<std::uint8_t>& pixels, std::uint32_t& width, std::uint32_t& height);

/// Web-Mercator tile coordinates of a geodetic position at `zoom` (continuous:
/// integer part = tile index, fraction = position within the tile).
void mercatorTile(double latitudeRad, double longitudeRad, unsigned zoom, double& tx, double& ty) noexcept;

/// Physics ground from public elevation tiles, headless (design 7.3, ADR-7):
/// the same AWS Terrarium tiles the viewer drapes its imagery over, fetched
/// with the platform HTTP client, kept in a disk cache the viewer shares
/// (`<maps>/<host>/<path>`: platform::mapsDir()), decoded into an LRU. Sampling is
/// bilinear. A first visit to a tile costs a download (~0.2-1.5 s); use
/// `prefetch()` around spawn points and `requestAround()` as vehicles move.
class TerrainTiles final : public sim::GroundProvider {
public:
    struct Options {
        std::string urlTemplate = "https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png";
        /// 15: the deepest level of the pyramid, ~3.8 m/px at mid latitudes - the raster the viewer draws close up
        /// (world::EarthSettings::elevationMaxLevel; deeper levels are upsampled from it). Physics stands on what is
        /// drawn: at level 12 the ground stood up to 20 m off the drawn hillsides (docs/architecture/modules/simulation/flight-autonomy.md, 4.68).
        unsigned zoom = 15;
        std::filesystem::path cacheDir;         ///< empty = the local map set (platform::mapsDir())
        std::size_t cacheTiles = 512;           ///< decoded tiles kept in memory (~260 KB each)
        /// Resample each tile to this many samples per edge, as the renderer
        /// resamples its mesh (world::EarthSettings::elevationMeshDimension).
        /// 0 keeps the raster at full resolution, which is what the physics
        /// wants: it asks where the ground *is*, not where it is drawn. The
        /// camera wants the drawn surface, because flying into scenery it can
        /// see is the thing anyone notices.
        std::uint32_t meshDimension = 0;
        /// Read only what is already in cacheDir; never fetch - the default:
        /// everything there is to stand on was put in the map set beforehand
        /// (fetch-maps / tile_prefetch), and a missing tile is its nearest
        /// ancestor there. False lets it download what is missing.
        bool offline = true;
        unsigned loaderThreads = 2;
        /// Apply real-time C2 flattening over catalogued airport runways (RunwayCatalog),
        /// matching rendered Earth tiles (`ElevatedTile`) and `RunwayVisuals` identically.
        bool flattenRunways = true;
    };
    /// Test hook: replaces the HTTP fetch (bytes of the tile at z/x/y).
    using Fetch = std::function<bool(unsigned z, unsigned x, unsigned y, std::vector<std::uint8_t>& png)>;

    explicit TerrainTiles(Options options, Fetch fetch = {});
    ~TerrainTiles() override;

    double heightAboveEllipsoidM(double latitudeRad, double longitudeRad) const override;
    /// Empty where its tile cannot be loaded (offline, and not on disk).
    std::optional<double> knownHeightAboveEllipsoidM(double latitudeRad, double longitudeRad) const override;
    /// A tile's pixel at the equator (a Terrarium tile is 256 across): 38 m at zoom 12.
    double resolutionM() const noexcept override;
    /// A profile read from the data itself: offline, each point from the deepest level the map set holds there (what
    /// this level's tile there is made from), a source tile at a time, decoded once - never the tiles of this level a
    /// missing level makes (a 65,536-texel resample each, hundreds along a long path) nor the cache the vehicles stand
    /// on. Online, this level's tiles, a tile at a time.
    void profile(double lat0, double lon0, double lat1, double lon1, int n, double spacingM, double* out) const override;
    /// heightAboveEllipsoidM's value, to the bit, without making or caching this level's tile: from the vehicles' cache
    /// where it holds the tile; else, offline, the map set's own tile here or - where this level is missing - the four
    /// texels of the tile fromAncestor() would make that the point reads, from the source cache (decoded once).
    double pointHeightAboveEllipsoidM(double latitudeRad, double longitudeRad) const override;

    /// Height if the tile is already decoded (never blocks); else nullopt and
    /// the tile is queued for background loading.
    std::optional<double> cachedHeightAboveEllipsoidM(double latitudeRad, double longitudeRad);
    /// Non-blocking, strictly RAM-only height for visual overlays / cloud shore queries:
    /// checks the decoded LRU cache and already-resident in-memory source/ancestor shards
    /// without ever performing disk I/O, PNG decoding, or HTTP downloads on the caller thread.
    std::optional<double> cachedOrAncestorHeightAboveEllipsoidM(double latitudeRad, double longitudeRad) const;
    /// Queue a 3x3 patch of coarse ancestor tiles (e.g. zoom 8) to be warmed from local
    /// disk into in-memory source shards on the background loader thread (zero HTTP).
    void warmCoarseAround(double latitudeRad, double longitudeRad, unsigned coarseZoom = 8);

    /// Load every tile within `radiusM` of a position (blocking, parallel).
    void prefetch(double latitudeRad, double longitudeRad, double radiusM, unsigned threads = 8);
    /// Queue the tile under a position and its 8 neighbours for background loading.
    void requestAround(double latitudeRad, double longitudeRad);

    unsigned zoom() const noexcept { return options_.zoom; }
    bool isRealEarth() const noexcept { return !fetch_; }
    std::size_t cachedTiles() const;
    std::size_t misses() const noexcept { return misses_.load(); }
    std::size_t failures() const noexcept { return failures_.load(); }

private:
    struct Key {
        unsigned x, y;
        bool operator==(const Key& o) const noexcept { return x == o.x && y == o.y; }
    };
    struct KeyHash {
        std::size_t operator()(const Key& k) const noexcept { return (static_cast<std::size_t>(k.x) << 32) ^ k.y; }
    };
    using Tile = std::shared_ptr<const ElevationTile>;
    /// Lossless compact source tile: constant/ocean tiles hold 0 bytes of raster
    /// storage; land tiles with relief <= 255.996 m use bit-exact 1/256 m uint16
    /// deltas (0 ULP vs Terrarium float32 at half the RAM); steep alpine tiles
    /// retain full float32.
    struct CompactTile {
        enum class Kind : std::uint8_t { Empty = 0, Constant = 1, Quant8 = 2, Quant16 = 3, Float32 = 4 };
        Kind kind = Kind::Empty;
        std::uint32_t size = 0;
        float baseM = 0.0f; ///< exact constant height (Constant) or tile min height (Quant8/Quant16)
        std::vector<std::uint8_t> q8;
        std::vector<std::uint16_t> q16;
        std::vector<float> f32;
        bool valid() const noexcept {
            if (size < 2) return false;
            const std::size_t expected = static_cast<std::size_t>(size) * size;
            switch (kind) {
            case Kind::Constant: return true;
            case Kind::Quant8: return q8.size() == expected;
            case Kind::Quant16: return q16.size() == expected;
            case Kind::Float32: return f32.size() == expected;
            default: return false;
            }
        }
        float at(std::size_t idx) const noexcept {
            switch (kind) {
            case Kind::Constant: return baseM;
            case Kind::Quant8: return baseM + static_cast<float>(q8[idx]) * (1.0f / 256.0f);
            case Kind::Quant16: return baseM + static_cast<float>(q16[idx]) * (1.0f / 256.0f);
            case Kind::Float32: return f32[idx];
            default: return 0.0f;
            }
        }
    };
    using CompactTilePtr = std::shared_ptr<const CompactTile>;
    /// Decoded tiles of the map set, by level and position, sharded across 64
    /// independent shared-lock buckets to eliminate cross-worker lock contention
    /// while keeping every active radar/clutter tile resident in memory.
    /// Fast reader-writer lock: native Windows SRWLOCK (single pointer-sized atomic word,
    /// lock-free reader fast path, avoiding winpthreads' contended pthread_rwlock_t).
    struct FastRwLock {
#ifdef _WIN32
        void* srw = nullptr;
        void lock_shared() noexcept;
        void unlock_shared() noexcept;
        void lock() noexcept;
        void unlock() noexcept;
#else
        std::shared_mutex m;
        void lock_shared() { m.lock_shared(); }
        void unlock_shared() { m.unlock_shared(); }
        void lock() { m.lock(); }
        void unlock() { m.unlock(); }
#endif
    };
    struct SharedReadGuard {
        FastRwLock& lk;
        explicit SharedReadGuard(FastRwLock& l) noexcept : lk(l) { lk.lock_shared(); }
        ~SharedReadGuard() { lk.unlock_shared(); }
    };
    struct UniqueWriteGuard {
        FastRwLock& lk;
        explicit UniqueWriteGuard(FastRwLock& l) noexcept : lk(l) { lk.lock(); }
        ~UniqueWriteGuard() { lk.unlock(); }
    };
    struct SourceShard {
        mutable FastRwLock mutex;
        std::unordered_map<std::uint64_t, CompactTilePtr> decoded;
        std::deque<std::uint64_t> fifo;
        /// Constant-elevation tiles (68%+ of coastal/ocean z=15 tiles) stored as
        /// compact entries so flat ocean never evicts real terrain from `decoded`.
        struct ConstantEntry {
            std::uint32_t size = 256;
            float heightM = 0.0f;
        };
        std::unordered_map<std::uint64_t, ConstantEntry> constant;
        std::unordered_set<std::uint64_t> missing;
        /// Negative cache for tiles whose full ancestor chain (d = 0..zoom) has no file on disk;
        /// leaf downloads remove their specific key directly under `mutex`.
        std::unordered_set<std::uint64_t> missingTree;
        /// Cached resolved ancestor depth `sd` (> 0) for tiles missing `options_.zoom` on disk.
        std::unordered_map<std::uint64_t, std::uint8_t> resolvedAncestor;
        std::size_t capacity = 256; ///< 64 shards * 256 = 16384 non-flat terrain tiles max
    };
    struct Sources {
        static constexpr std::size_t kShards = 64;
        std::array<SourceShard, kShards> shards;
    };
    static CompactTilePtr compactFromElevation(const ElevationTile& tile);
    static CompactTilePtr decodeCompactTerrariumPng(const std::vector<std::uint8_t>& png);
    static CompactTilePtr constantCompactTile(std::uint32_t size, float heightM);
    CompactTilePtr source(unsigned z, unsigned x, unsigned y) const;
    /// Resolve deepest on-disk/resident source tile covering (options_.zoom, x, y) across lock-striped shards.
    /// Returns true if a valid tile was found (setting outTile, outSd, outSx, outSy); sets outWasNewMiss true
    /// only when a missing ancestor tree was freshly discovered (not already cached in missingTree).
    bool resolveSource(unsigned x, unsigned y, CompactTilePtr& outTile, unsigned& outSd, unsigned& outSx, unsigned& outSy,
                       bool* outWasNewMiss = nullptr) const;
    /// Strictly in-memory source/ancestor lookup (never touches disk or network).
    bool resolveSourceMemoryOnly(unsigned x, unsigned y, CompactTilePtr& outTile, unsigned& outSd, unsigned& outSx, unsigned& outSy) const;

    Tile tile(unsigned x, unsigned y) const;
    Tile load(unsigned x, unsigned y) const;
    /// Offline, with this level missing: the nearest ancestor on disk,
    /// restricted to this tile (see load()).
    Tile fromAncestor(unsigned x, unsigned y) const;
    std::string url(unsigned x, unsigned y) const;
    std::string urlAt(unsigned z, unsigned x, unsigned y) const;
    std::filesystem::path cachePath(unsigned x, unsigned y) const;
    std::filesystem::path cachePathAt(unsigned z, unsigned x, unsigned y) const;
    /// Bilinear at (tx, ty)'s fraction of the tile. `centres`: a raster - pixel j's centre at (j + 0.5) / size, the
    /// outer half pixel extrapolated from the edge, as the viewer's upsampler reads it; else a vertex grid (sample k
    /// at k / (size - 1)), as the mesh is built.
    static double sample(const ElevationTile& t, double tx, double ty, bool centres) noexcept;
    static double sampleCompact(const CompactTile& t, double tx, double ty, bool centres) noexcept;
    /// Texel (i, j) of the tile fromAncestor() makes for physics from `raw`, its ancestor `d` levels up (the tile's
    /// place within it qx, qy; share 2^-d): this level's tile's share of the ancestor's raster at its texel centres.
    static float ancestorTexel(const ElevationTile& raw, unsigned qx, unsigned qy, double share, std::uint32_t i, std::uint32_t j) noexcept;
    static float ancestorTexelCompact(const CompactTile& raw, unsigned qx, unsigned qy, double share, std::uint32_t i, std::uint32_t j) noexcept;
    void ensureLoaders() const;
    void loaderLoop() const;

    Options options_;
    Fetch fetch_;
    mutable std::mutex mutex_;
    mutable std::unordered_map<Key, std::pair<Tile, std::list<Key>::iterator>, KeyHash> cache_;
    mutable std::list<Key> lru_;
    mutable std::atomic<std::size_t> misses_{0}, failures_{0};

    mutable std::mutex queueMutex_;
    mutable std::condition_variable queueCv_;
    struct CoarseKey {
        unsigned z, x, y;
    };
    mutable std::deque<Key> queue_;
    mutable std::unordered_set<std::uint64_t> queued_;
    mutable std::deque<CoarseKey> coarseQueue_;
    mutable std::unordered_set<std::uint64_t> coarseSeen_;
    mutable std::vector<std::thread> loaders_;
    std::atomic<bool> stopLoaders_{false};

    std::shared_ptr<Sources> sources_ = std::make_shared<Sources>();
    mutable std::atomic<std::uint64_t> diskWriteGen_{0};
    std::uint64_t instanceId_ = 0;
};

} // namespace fsim::io
