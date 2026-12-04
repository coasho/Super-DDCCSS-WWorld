#include "foundation/core/RunwayCatalog.h"

#include "foundation/core/Log.h"
#include "foundation/platform/Paths.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <unordered_set>

namespace fsim::core {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kEarthRadiusM = 6371008.8;

#pragma pack(push, 1)
struct DiskHeader {
    char magic[8];
    std::uint32_t version;
    std::uint32_t count;
};
struct DiskRecord {
    std::int32_t leLatE7;
    std::int32_t leLonE7;
    std::int32_t heLatE7;
    std::int32_t heLonE7;
    float leElevM;
    float heElevM;
    float widthM;
    float leDisplacedM;
    float heDisplacedM;
    std::uint8_t surface;
    std::uint8_t lighted;
    std::uint8_t flags;
    std::uint8_t reserved;
    char icao[8];
    char leIdent[4];
    char heIdent[4];
};
#pragma pack(pop)
static_assert(sizeof(DiskHeader) == 16, "unexpected DiskHeader size");
static_assert(sizeof(DiskRecord) == 56, "unexpected DiskRecord size");

double quinticSmoothDown(double u) noexcept {
    if (u <= 0.0) return 1.0;
    if (u >= 1.0) return 0.0;
    const double u2 = u * u;
    const double u3 = u2 * u;
    return 1.0 - u3 * (10.0 + u * (-15.0 + 6.0 * u));
}

double wrapDeltaLon(double dLon) noexcept {
    if (dLon > kPi) dLon -= 2.0 * kPi;
    else if (dLon < -kPi) dLon += 2.0 * kPi;
    return dLon;
}

std::string fixedAscii(const char* ptr, std::size_t maxLen) {
    std::size_t n = 0;
    while (n < maxLen && ptr[n] != '\0') ++n;
    return std::string(ptr, n);
}

void mercatorTileBoundsRad(unsigned zoom, unsigned tx, unsigned ty,
                           double& minLatRad, double& maxLatRad,
                           double& minLonRad, double& maxLonRad) noexcept {
    const double n = static_cast<double>(1u << zoom);
    minLonRad = (static_cast<double>(tx) / n * 2.0 - 1.0) * kPi;
    maxLonRad = (static_cast<double>(tx + 1u) / n * 2.0 - 1.0) * kPi;
    const double northY = kPi * (1.0 - 2.0 * static_cast<double>(ty) / n);
    const double southY = kPi * (1.0 - 2.0 * static_cast<double>(ty + 1u) / n);
    maxLatRad = std::atan(std::sinh(northY));
    minLatRad = std::atan(std::sinh(southY));
}

} // namespace

std::uint64_t RunwayCatalog::cellKey(int latCell, int lonCell) noexcept {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(latCell)) << 32) |
           static_cast<std::uint32_t>(lonCell);
}

int RunwayCatalog::latToCell(double latDeg) noexcept {
    return static_cast<int>(std::floor((latDeg + 90.0) / kCellDeg));
}

int RunwayCatalog::lonToCell(double lonDeg) noexcept {
    double wrapped = std::fmod(lonDeg + 180.0, 360.0);
    if (wrapped < 0.0) wrapped += 360.0;
    return static_cast<int>(std::floor(wrapped / kCellDeg));
}

void RunwayCatalog::finalizeSpec(RunwaySpec& r) noexcept {
    r.midLatRad = 0.5 * (r.leLatRad + r.heLatRad);
    const double dLon = wrapDeltaLon(r.heLonRad - r.leLonRad);
    r.midLonRad = r.leLonRad + 0.5 * dLon;
    if (r.midLonRad > kPi) r.midLonRad -= 2.0 * kPi;
    if (r.midLonRad < -kPi) r.midLonRad += 2.0 * kPi;

    const double cosLat = std::max(0.05, std::cos(r.midLatRad));
    r.mPerRadLat = kEarthRadiusM;
    r.mPerRadLon = kEarthRadiusM * cosLat;

    const double dNorth = (r.heLatRad - r.leLatRad) * r.mPerRadLat;
    const double dEast = dLon * r.mPerRadLon;
    r.lengthM = std::hypot(dNorth, dEast);
    if (r.lengthM > 1.0) {
        r.dirNorth = dNorth / r.lengthM;
        r.dirEast = dEast / r.lengthM;
    } else {
        r.lengthM = 1.0;
        r.dirNorth = 1.0;
        r.dirEast = 0.0;
    }

    r.widthM = std::clamp(r.widthM, 8.0f, 120.0f);
    const double padM = std::max(0.5 * static_cast<double>(r.widthM) + kShoulderExtraM, kMinFlatHalfWidthM) +
                        std::max(kBlendLateralM, kFlatOverrunM + kBlendLongitudinalM) + 25.0;
    const double padLat = padM / r.mPerRadLat;
    const double padLon = padM / r.mPerRadLon;
    r.minLatRad = std::min(r.leLatRad, r.heLatRad) - padLat;
    r.maxLatRad = std::max(r.leLatRad, r.heLatRad) + padLat;
    r.minLonRad = std::min(r.leLonRad, r.heLonRad) - padLon;
    r.maxLonRad = std::max(r.leLonRad, r.heLonRad) + padLon;
}

void RunwayCatalog::indexRunway(SpatialGrid& g, std::uint32_t idx) {
    const RunwaySpec& r = g.runways[idx];
    const int lat0 = latToCell(r.minLatRad * kRadToDeg);
    const int lat1 = latToCell(r.maxLatRad * kRadToDeg);
    const int lon0 = lonToCell(r.minLonRad * kRadToDeg);
    const int lon1 = lonToCell(r.maxLonRad * kRadToDeg);
    const int maxLonCells = static_cast<int>(std::round(360.0 / kCellDeg));
    for (int la = lat0; la <= lat1; ++la) {
        if (lon0 <= lon1 && (lon1 - lon0) < maxLonCells / 2) {
            for (int lo = lon0; lo <= lon1; ++lo) {
                g.cells[cellKey(la, lo)].push_back(idx);
            }
        } else {
            // Antimeridian wrap
            for (int lo = lon0; lo < maxLonCells; ++lo) g.cells[cellKey(la, lo)].push_back(idx);
            for (int lo = 0; lo <= lon1; ++lo) g.cells[cellKey(la, lo)].push_back(idx);
        }
    }
}

std::filesystem::path RunwayCatalog::defaultCatalogPath() {
    std::error_code ec;
    if (const char* env = std::getenv("FSIM_RUNWAYS_FILE"); env && env[0]) {
        const std::filesystem::path p(env);
        if (std::filesystem::is_regular_file(p, ec)) return p;
    }
    const std::filesystem::path candidates[] = {
        platform::moduleDir() / ".." / "share" / "flightsim" / "config" / "runways.bin",
        platform::moduleDir() / "share" / "config" / "runways.bin",
        platform::moduleDir() / ".." / "config" / "runways.bin",
        platform::executableDir() / ".." / "share" / "flightsim" / "config" / "runways.bin",
        platform::executableDir() / "share" / "config" / "runways.bin",
        platform::executableDir() / ".." / "config" / "runways.bin",
    };
    for (const auto& c : candidates) {
        if (!c.empty() && std::filesystem::is_regular_file(c, ec)) {
            return std::filesystem::weakly_canonical(c, ec);
        }
    }
    return {};
}

RunwayCatalog& RunwayCatalog::global() {
    static RunwayCatalog instance;
    static const bool loaded = []() {
        const auto path = defaultCatalogPath();
        if (!path.empty()) {
            if (instance.loadFile(path)) {
                LOG_INFO("core") << "runway catalog: " << instance.size() << " runways from " << path.string();
                return true;
            }
            LOG_WARN("core") << "runway catalog: failed to load " << path.string();
        }
        return false;
    }();
    (void)loaded;
    return instance;
}

bool RunwayCatalog::loadFile(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    DiskHeader hdr{};
    if (!in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr))) return false;
    if (std::memcmp(hdr.magic, "FSIMRWY1", 8) != 0 || hdr.version != 1u || hdr.count > 500000u) return false;

    std::vector<DiskRecord> disk(hdr.count);
    if (hdr.count > 0 && !in.read(reinterpret_cast<char*>(disk.data()),
                                  static_cast<std::streamsize>(hdr.count * sizeof(DiskRecord)))) {
        return false;
    }

    std::vector<RunwaySpec> specs;
    specs.reserve(hdr.count);
    std::string prevIcao;
    std::uint32_t layer = 0;
    for (const auto& d : disk) {
        RunwaySpec r;
        r.leLatRad = static_cast<double>(d.leLatE7) * 1e-7 * kDegToRad;
        r.leLonRad = static_cast<double>(d.leLonE7) * 1e-7 * kDegToRad;
        r.heLatRad = static_cast<double>(d.heLatE7) * 1e-7 * kDegToRad;
        r.heLonRad = static_cast<double>(d.heLonE7) * 1e-7 * kDegToRad;
        r.leElevM = d.leElevM;
        r.heElevM = d.heElevM;
        r.widthM = d.widthM;
        r.leDisplacedM = d.leDisplacedM;
        r.heDisplacedM = d.heDisplacedM;
        r.surface = d.surface <= static_cast<std::uint8_t>(RunwaySurface::Gravel)
                        ? static_cast<RunwaySurface>(d.surface)
                        : RunwaySurface::Asphalt;
        r.lighted = d.lighted != 0;
        r.paved = (d.flags & 1u) != 0;
        r.priority = (d.flags & 2u) != 0;
        r.icao = fixedAscii(d.icao, sizeof(d.icao));
        r.leIdent = fixedAscii(d.leIdent, sizeof(d.leIdent));
        r.heIdent = fixedAscii(d.heIdent, sizeof(d.heIdent));
        if (r.icao != prevIcao) {
            prevIcao = r.icao;
            layer = 0;
        }
        r.layerOrder = layer++;
        specs.push_back(std::move(r));
    }
    setRecords(std::move(specs));
    return true;
}

void RunwayCatalog::setRecords(std::vector<RunwaySpec> records) {
    SpatialGrid g;
    g.runways = std::move(records);
    g.cells.reserve(g.runways.size());
    for (std::uint32_t i = 0; i < static_cast<std::uint32_t>(g.runways.size()); ++i) {
        finalizeSpec(g.runways[i]);
        indexRunway(g, i);
    }
    staticGrid_ = std::move(g);
}

void RunwayCatalog::addDynamicRunway(RunwaySpec spec) {
    finalizeSpec(spec);
    std::lock_guard<std::mutex> lock(dynMutex_);
    const std::uint32_t idx = static_cast<std::uint32_t>(dynamicGrid_.runways.size());
    spec.layerOrder = idx;
    dynamicGrid_.runways.push_back(std::move(spec));
    indexRunway(dynamicGrid_, idx);
    hasDynamic_ = true;
}

void RunwayCatalog::clearDynamicRunways() {
    std::lock_guard<std::mutex> lock(dynMutex_);
    dynamicGrid_.runways.clear();
    dynamicGrid_.cells.clear();
    hasDynamic_ = false;
}

std::size_t RunwayCatalog::size() const noexcept {
    std::size_t n = staticGrid_.runways.size();
    if (hasDynamic_) {
        std::lock_guard<std::mutex> lock(dynMutex_);
        n += dynamicGrid_.runways.size();
    }
    return n;
}

void RunwayCatalog::accumulate(const SpatialGrid& g, double latRad, double lonRad,
                               double& maxWeight, double& weightedElev, double& weightSum,
                               double& maxRecess, RunwayFlattenSample& best) noexcept {
    if (g.cells.empty()) return;
    const std::uint64_t key = cellKey(latToCell(latRad * kRadToDeg), lonToCell(lonRad * kRadToDeg));
    const auto it = g.cells.find(key);
    if (it == g.cells.end()) return;

    for (const std::uint32_t idx : it->second) {
        const RunwaySpec& r = g.runways[idx];
        if (latRad < r.minLatRad || latRad > r.maxLatRad) continue;
        // Fast longitude check (safe near antimeridian too via wrapped delta).
        const double dLon = wrapDeltaLon(lonRad - r.leLonRad);
        const double dNorth = (latRad - r.leLatRad) * r.mPerRadLat;
        const double dEast = dLon * r.mPerRadLon;

        const double along = dNorth * r.dirNorth + dEast * r.dirEast;
        const double across = -dNorth * r.dirEast + dEast * r.dirNorth;

        const double flatHalfW = std::max(0.5 * static_cast<double>(r.widthM) + kShoulderExtraM, kMinFlatHalfWidthM);
        const double outAlong = std::max(0.0, std::max(-kFlatOverrunM - along, along - (r.lengthM + kFlatOverrunM)));
        const double outAcross = std::max(0.0, std::abs(across) - flatHalfW);
        if (outAlong >= kBlendLongitudinalM || outAcross >= kBlendLateralM) continue;

        const double u = std::min(1.0, std::hypot(outAlong / kBlendLongitudinalM, outAcross / kBlendLateralM));
        const double w = quinticSmoothDown(u);
        if (w <= 0.0) continue;

        const double s = std::clamp(along / r.lengthM, 0.0, 1.0);
        const double hTarget = static_cast<double>(r.leElevM) + static_cast<double>(r.heElevM - r.leElevM) * s;

        // Sharp-weighted average so overlapping/intersecting runways blend smoothly with zero seam steps.
        const double w2 = w * w * w;
        weightedElev += w2 * hTarget;
        weightSum += w2;
        if (w > maxWeight) {
            maxWeight = w;
            best.primary = &r;
            best.alongM = along;
            best.acrossM = across;
            best.targetElevM = hTarget;
            best.blendWeight = w;
        }

        // Recess mask strictly under the opaque refined runway pavement + paved shoulder
        // (feathers smoothly to 0 under the outer grass/gravel transition apron).
        const double paveHalfW = 0.5 * static_cast<double>(r.widthM) + (r.paved ? 7.5 : 3.5);
        const double paveOverrun = r.paved ? 55.0 : 20.0;
        const double rAlong = std::max(0.0, std::max(-paveOverrun - along, along - (r.lengthM + paveOverrun)));
        const double rAcross = std::max(0.0, std::abs(across) - paveHalfW);
        const double ru = std::min(1.0, std::hypot(rAlong / 24.0, rAcross / 22.0));
        const double rw = quinticSmoothDown(ru);
        if (rw > maxRecess) maxRecess = rw;
    }
}

bool RunwayCatalog::evaluate(double latRad, double lonRad, RunwayFlattenSample& out) const noexcept {
    out = RunwayFlattenSample{};
    if (!std::isfinite(latRad) || !std::isfinite(lonRad)) return false;

    double maxW = 0.0, weightedElev = 0.0, weightSum = 0.0, maxRecess = 0.0;
    accumulate(staticGrid_, latRad, lonRad, maxW, weightedElev, weightSum, maxRecess, out);
    if (hasDynamic_) {
        std::lock_guard<std::mutex> lock(dynMutex_);
        accumulate(dynamicGrid_, latRad, lonRad, maxW, weightedElev, weightSum, maxRecess, out);
    }
    if (maxW <= 0.0 || weightSum <= 0.0) return false;
    out.targetElevM = weightedElev / weightSum;
    out.blendWeight = maxW;
    out.recessWeight = maxRecess;
    return true;
}

double RunwayCatalog::flattenHeightM(double latRad, double lonRad, double rawHeightM, bool renderRecess) const noexcept {
    RunwayFlattenSample s;
    if (!evaluate(latRad, lonRad, s)) return rawHeightM;
    double h = rawHeightM + (s.targetElevM - rawHeightM) * s.blendWeight;
    if (renderRecess && s.recessWeight > 0.0) {
        h -= kRenderRecessDepthM * s.recessWeight;
    }
    return h;
}

bool RunwayCatalog::gridTileIntersects(const SpatialGrid& g, double minLatRad, double maxLatRad,
                                       double minLonRad, double maxLonRad) noexcept {
    if (g.cells.empty()) return false;
    const int lat0 = latToCell(minLatRad * kRadToDeg);
    const int lat1 = latToCell(maxLatRad * kRadToDeg);
    const int lon0 = lonToCell(minLonRad * kRadToDeg);
    const int lon1 = lonToCell(maxLonRad * kRadToDeg);
    // For coarse tiles spanning many cells, checking cell presence is still bounded by tile zoom >= 9.
    for (int la = lat0; la <= lat1; ++la) {
        for (int lo = lon0; lo <= lon1; ++lo) {
            const auto it = g.cells.find(cellKey(la, lo));
            if (it == g.cells.end()) continue;
            for (const std::uint32_t idx : it->second) {
                const RunwaySpec& r = g.runways[idx];
                if (r.maxLatRad < minLatRad || r.minLatRad > maxLatRad) continue;
                if (r.maxLonRad < minLonRad || r.minLonRad > maxLonRad) continue;
                return true;
            }
        }
    }
    return false;
}

bool RunwayCatalog::tileIntersects(unsigned zoom, unsigned tileX, unsigned tileY) const noexcept {
    if (zoom < 8) return !empty();
    double minLat, maxLat, minLon, maxLon;
    mercatorTileBoundsRad(zoom, tileX, tileY, minLat, maxLat, minLon, maxLon);
    if (gridTileIntersects(staticGrid_, minLat, maxLat, minLon, maxLon)) return true;
    if (hasDynamic_) {
        std::lock_guard<std::mutex> lock(dynMutex_);
        if (gridTileIntersects(dynamicGrid_, minLat, maxLat, minLon, maxLon)) return true;
    }
    return false;
}

void RunwayCatalog::queryRadius(double latRad, double lonRad, double radiusM, std::vector<RunwaySpec>& out) const {
    out.clear();
    if (!std::isfinite(latRad) || !std::isfinite(lonRad) || !(radiusM > 0.0)) return;
    const double cosLat = std::max(0.05, std::cos(latRad));
    const double dLatDeg = (radiusM / kEarthRadiusM) * kRadToDeg + kCellDeg;
    const double dLonDeg = std::min(179.0, (radiusM / (kEarthRadiusM * cosLat)) * kRadToDeg + kCellDeg);
    const double latDeg = latRad * kRadToDeg;
    const double lonDeg = lonRad * kRadToDeg;
    const int lat0 = latToCell(std::max(-89.9, latDeg - dLatDeg));
    const int lat1 = latToCell(std::min(89.9, latDeg + dLatDeg));
    const int lon0 = lonToCell(lonDeg - dLonDeg);
    const int lon1 = lonToCell(lonDeg + dLonDeg);
    const int maxLonCells = static_cast<int>(std::round(360.0 / kCellDeg));
    const double rMax = radiusM + 4000.0;
    const double rMax2 = rMax * rMax;

    auto scanGrid = [&](const SpatialGrid& g) {
        if (g.cells.empty()) return;
        std::unordered_set<std::uint32_t> seen;
        auto visitCell = [&](int la, int lo) {
            const auto it = g.cells.find(cellKey(la, lo));
            if (it == g.cells.end()) return;
            for (const std::uint32_t idx : it->second) {
                if (!seen.insert(idx).second) continue;
                const RunwaySpec& r = g.runways[idx];
                const double dN = (r.midLatRad - latRad) * kEarthRadiusM;
                const double dE = wrapDeltaLon(r.midLonRad - lonRad) * kEarthRadiusM * cosLat;
                if (dN * dN + dE * dE <= rMax2) out.push_back(r);
            }
        };
        for (int la = lat0; la <= lat1; ++la) {
            if (lon0 <= lon1 && (lon1 - lon0) < maxLonCells / 2) {
                for (int lo = lon0; lo <= lon1; ++lo) visitCell(la, lo);
            } else {
                for (int lo = lon0; lo < maxLonCells; ++lo) visitCell(la, lo);
                for (int lo = 0; lo <= lon1; ++lo) visitCell(la, lo);
            }
        }
    };

    scanGrid(staticGrid_);
    if (hasDynamic_) {
        std::lock_guard<std::mutex> lock(dynMutex_);
        scanGrid(dynamicGrid_);
    }
}

std::vector<RunwaySpec> RunwayCatalog::findByIcao(const std::string& icao) const {
    std::vector<RunwaySpec> out;
    for (const auto& r : staticGrid_.runways)
        if (r.icao == icao) out.push_back(r);
    if (hasDynamic_) {
        std::lock_guard<std::mutex> lock(dynMutex_);
        for (const auto& r : dynamicGrid_.runways)
            if (r.icao == icao) out.push_back(r);
    }
    return out;
}

} // namespace fsim::core
