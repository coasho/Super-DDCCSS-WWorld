#pragma once

#include <cstdint>
#include <filesystem>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace fsim::core {

/// Surface classification for a catalogued or dynamically registered runway.
enum class RunwaySurface : std::uint8_t {
    Asphalt = 0,
    Concrete = 1,
    Bitumen = 2,
    Grass = 3,
    Gravel = 4,
};

/// Immutable geometric & elevation specification of a single runway.
/// Coordinates are WGS-84 geodetic; elevations are DEM-anchored heights above
/// the reference surface used identically by physics (`io::TerrainTiles`) and
/// rendering (`world::ElevatedTile` + `world::RunwayVisuals`).
struct RunwaySpec {
    double leLatRad = 0.0;
    double leLonRad = 0.0;
    double heLatRad = 0.0;
    double heLonRad = 0.0;
    float leElevM = 0.0f;
    float heElevM = 0.0f;
    float widthM = 45.0f;
    float leDisplacedM = 0.0f;
    float heDisplacedM = 0.0f;
    RunwaySurface surface = RunwaySurface::Asphalt;
    bool lighted = true;
    bool paved = true;
    bool priority = false;
    std::string icao;
    std::string leIdent;
    std::string heIdent;

    // Precomputed tangent-frame quantities around LE threshold for O(1) projection.
    double midLatRad = 0.0;
    double midLonRad = 0.0;
    double lengthM = 0.0;
    double dirNorth = 1.0; ///< unit vector from LE -> HE (north component)
    double dirEast = 0.0;  ///< unit vector from LE -> HE (east component)
    double mPerRadLat = 6371008.8;
    double mPerRadLon = 6371008.8;
    double minLatRad = 0.0, maxLatRad = 0.0;
    double minLonRad = 0.0, maxLonRad = 0.0;
    std::uint32_t layerOrder = 0; ///< deterministic draw priority within an airport (0 = primary/longest)
};

/// Result of projecting a geodetic point onto a runway's flattening envelope.
struct RunwayFlattenSample {
    const RunwaySpec* primary = nullptr;
    double alongM = 0.0;
    double acrossM = 0.0;
    double targetElevM = 0.0;
    double blendWeight = 0.0;  ///< 0 outside blend apron, 1 across full flat graded strip
    double recessWeight = 0.0; ///< 1 strictly under opaque refined runway pavement, 0 outside shoulder skirt
};

/// Global O(1) spatial-hashed catalog of all airport runways (static catalog from
/// `assets/config/runways.bin` + optional runtime-registered airfields).
///
/// Designed for zero measurable overhead away from airports (~5 ns cell miss)
/// and exact deterministic physics/render parity on every runway worldwide.
class RunwayCatalog {
public:
    /// Singleton catalog automatically loaded from `runways.bin` on first access.
    static RunwayCatalog& global();

    RunwayCatalog() = default;

    /// Load compact binary catalog (`FSIMRWY1`). Replaces previously loaded static records.
    bool loadFile(const std::filesystem::path& path);

    /// Populate directly from records (for tests or custom datasets).
    void setRecords(std::vector<RunwaySpec> records);

    /// Register a dynamic runtime runway (e.g. from World::loadAirfield). Thread-safe.
    void addDynamicRunway(RunwaySpec spec);

    /// Remove all dynamically registered runways (static catalog remains intact).
    void clearDynamicRunways();

    /// Number of static + dynamic runways currently indexed.
    std::size_t size() const noexcept;
    bool empty() const noexcept { return size() == 0; }

    /// Evaluate the exact C2 runway flattening blend at `(latRad, lonRad)`.
    /// Returns `rawHeightM` untouched in O(1) when outside all runway envelopes.
    /// Set `renderRecess = true` ONLY when flattening coarse rendered Earth tile
    /// elevation grids (`ElevatedTile`), so the high-resolution refined runway mesh
    /// (`RunwayVisuals`) renders cleanly at exact physics elevation with zero Z-fighting.
    double flattenHeightM(double latRad, double lonRad, double rawHeightM, bool renderRecess = false) const noexcept;

    /// Detailed flattening evaluation for diagnostics / tests / shader blending.
    bool evaluate(double latRad, double lonRad, RunwayFlattenSample& out) const noexcept;

    /// Fast O(1) bounding-box intersection check for a Web-Mercator tile `(zoom, x, y)`.
    /// Returns false in tens of nanoseconds for tiles with no nearby runways.
    bool tileIntersects(unsigned zoom, unsigned tileX, unsigned tileY) const noexcept;

    /// Query all runways whose midpoint or envelope lies within `radiusM` of `(latRad, lonRad)`.
    /// Appends unique `RunwaySpec` copies (safe across concurrent dynamic additions).
    void queryRadius(double latRad, double lonRad, double radiusM, std::vector<RunwaySpec>& out) const;

    /// Find all runways belonging to a specific uppercase ICAO identifier (e.g. "KSFO").
    std::vector<RunwaySpec> findByIcao(const std::string& icao) const;

    /// Resolve the default on-disk path to `runways.bin` (env override, package config, build/source tree).
    static std::filesystem::path defaultCatalogPath();

    /// Constants governing the graded flat safety strip and smooth C2 blend skirt.
    static constexpr double kMinFlatHalfWidthM = 82.0;   ///< guarantees multiple z14 Earth-tile vertices sit completely flat
    static constexpr double kShoulderExtraM = 60.0;      ///< flat safety margin beyond half pavement width
    static constexpr double kFlatOverrunM = 120.0;       ///< flat safety strip past both thresholds (RESA / blast pad)
    static constexpr double kBlendLateralM = 160.0;      ///< C2 quintic transition laterally into raw DEM
    static constexpr double kBlendLongitudinalM = 200.0; ///< C2 quintic transition beyond ends into raw DEM
    static constexpr double kRenderRecessDepthM = 0.28;  ///< gentle trench on coarse Earth tiles under refined runway slab

private:
    static constexpr double kCellDeg = 0.25; ///< 0.25 deg (~28 km) spatial hash cells

    struct SpatialGrid {
        std::vector<RunwaySpec> runways;
        std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> cells;
    };

    static void finalizeSpec(RunwaySpec& r) noexcept;
    static std::uint64_t cellKey(int latCell, int lonCell) noexcept;
    static int latToCell(double latDeg) noexcept;
    static int lonToCell(double lonDeg) noexcept;
    static void indexRunway(SpatialGrid& g, std::uint32_t idx);
    static void accumulate(const SpatialGrid& g, double latRad, double lonRad,
                           double& maxWeight, double& weightedElev, double& weightSum,
                           double& maxRecess, RunwayFlattenSample& best) noexcept;
    static bool gridTileIntersects(const SpatialGrid& g, double minLatRad, double maxLatRad,
                                   double minLonRad, double maxLonRad) noexcept;

    SpatialGrid staticGrid_;
    mutable std::mutex dynMutex_;
    SpatialGrid dynamicGrid_;
    bool hasDynamic_ = false;
};

} // namespace fsim::core
