#include "simulation/flight/JsbsimModel.h"
#include "simulation/flight/PassiveRolleronV1.h"

#include "foundation/core/Log.h"
#include "foundation/core/Units.h"
#include "simulation/flight/GroundProvider.h"
#include "simulation/flight/JsbsimLog.h"
#include "simulation/flight/MovingGroundProviderV1.h"
#include "simulation/flight/NativeStepObservationV1.h"

#include <FGFDMExec.h>
#include <initialization/FGInitialCondition.h>
#include <initialization/FGTrim.h>
#include <input_output/FGGroundCallback.h>
#include <input_output/FGPropertyManager.h>
#include <input_output/FGXMLElement.h>
#include <input_output/FGXMLFileRead.h>
#include <math/FGColumnVector3.h>
#include <math/FGLocation.h>
#include <math/FGMatrix33.h>
#include <math/FGQuaternion.h>
#include <models/FGAccelerations.h>
#include <models/FGAtmosphere.h>
#include <models/FGAuxiliary.h>
#include <models/FGAircraft.h>
#include <models/FGExternalReactions.h>
#include <models/atmosphere/FGWinds.h>
#include <models/FGFCS.h>
#include <models/FGGroundReactions.h>
#include <models/FGLGear.h>
#include <models/FGInertial.h>
#include <models/FGMassBalance.h>
#include <models/FGOutput.h>
#include <models/FGPropagate.h>
#include <models/FGPropulsion.h>
#include <models/propulsion/FGEngine.h>
#include <models/propulsion/FGTank.h>
#include <models/propulsion/FGThruster.h>
#include <models/propulsion/FGTurbine.h>
#include <models/propulsion/FGPiston.h>
#include <models/propulsion/FGTurboProp.h>
#include <simgear/misc/sg_path.hxx>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <stdexcept>
#include <limits>
#include <unordered_map>
#include <utility>

namespace JSBSim {
JSBSIM_API void FsimSetLazyAeroPreFunctions(bool lazy) noexcept;
}

namespace fsim::sim {

namespace {

// Generated numerical resolution, read before LoadModel: JSBSim FCS filters
// calculate their fixed-dt coefficients while loading. Stock/old products
// retain exactly one step. No public layout or simulation-clock change.
int generatedIntegrationSubsteps(const AircraftSpec& aircraft) {
    const auto base = aircraft.aircraftDir.empty() ? aircraft.jsbsimRoot / "aircraft" : aircraft.aircraftDir;
    const auto file = base / aircraft.name / (aircraft.name + ".xml");
    struct CachedSubsteps {
        std::uintmax_t size = 0;
        std::filesystem::file_time_type mtime{};
        int substeps = 1;
        bool invalid = false;
    };
    static std::mutex cacheMutex;
    static std::unordered_map<std::string, CachedSubsteps> cache;
    std::error_code ec;
    const auto fSize = std::filesystem::file_size(file, ec);
    const auto fTime = ec ? std::filesystem::file_time_type{} : std::filesystem::last_write_time(file, ec);
    const std::string key = file.string();
    if (!ec) {
        std::lock_guard<std::mutex> lock(cacheMutex);
        const auto it = cache.find(key);
        if (it != cache.end() && it->second.size == fSize && it->second.mtime == fTime) {
            if (it->second.invalid) throw std::runtime_error("invalid generated integration-v1 metadata");
            return it->second.substeps;
        }
    }
    int result = 1;
    bool invalid = false;
    bool parsedFast = false;
    // Fast pre-scan before falling back to full DOM parsing: avoids parsing
    // 1.5-2.8 MB missile XMLs twice on cold load while preserving exact metadata.
    if (!ec && fSize > 0 && fSize <= 32u * 1024u * 1024u) {
        std::ifstream in(file, std::ios::binary);
        if (in) {
            std::string text(static_cast<std::size_t>(fSize), '\0');
            if (in.read(text.data(), static_cast<std::streamsize>(fSize))) {
                const auto marker = text.find("fsim/integration-v1/");
                if (marker == std::string::npos) {
                    parsedFast = true;
                } else {
                    // Only take the fast path if there are no XML comments around <flight_control>
                    const auto fcStart = text.find("<flight_control");
                    const auto fcEnd = fcStart != std::string::npos ? text.find("</flight_control>", fcStart) : std::string::npos;
                    if (fcStart != std::string::npos && fcEnd != std::string::npos &&
                        text.find("<!--", fcStart) >= fcEnd) {
                        double version = 0.0, count = 1.0, rotational = 1.0;
                        bool ok = true;
                        std::size_t pos = fcStart;
                        while (pos < fcEnd) {
                            const auto p = text.find("fsim/integration-v1/", pos);
                            if (p == std::string::npos || p >= fcEnd) break;
                            const auto tagOpen = text.rfind('<', p);
                            const auto tagClose = text.find('>', tagOpen);
                            const auto valEnd = text.find("</property>", p);
                            if (tagOpen == std::string::npos || tagOpen < fcStart || tagClose == std::string::npos ||
                                tagClose > p || valEnd == std::string::npos || valEnd > fcEnd ||
                                text.compare(tagOpen, 9, "<property") != 0) {
                                ok = false;
                                break;
                            }
                            const auto valAttr = text.find("value=", tagOpen);
                            if (valAttr == std::string::npos || valAttr >= tagClose) {
                                ok = false;
                                break;
                            }
                            const char quote = text[valAttr + 6];
                            if (quote != '"' && quote != '\'') {
                                ok = false;
                                break;
                            }
                            const auto qEnd = text.find(quote, valAttr + 7);
                            if (qEnd == std::string::npos || qEnd >= tagClose) {
                                ok = false;
                                break;
                            }
                            const std::string numStr = text.substr(valAttr + 7, qEnd - (valAttr + 7));
                            char* endPtr = nullptr;
                            const double val = std::strtod(numStr.c_str(), &endPtr);
                            if (endPtr == numStr.c_str() || !std::isfinite(val)) {
                                ok = false;
                                break;
                            }
                            std::string name = text.substr(tagClose + 1, valEnd - (tagClose + 1));
                            while (!name.empty() && (name.front() == ' ' || name.front() == '\t' || name.front() == '\r' || name.front() == '\n')) name.erase(name.begin());
                            while (!name.empty() && (name.back() == ' ' || name.back() == '\t' || name.back() == '\r' || name.back() == '\n')) name.pop_back();
                            if (name == "fsim/integration-v1/version") version = val;
                            else if (name == "fsim/integration-v1/substeps") count = val;
                            else if (name == "fsim/integration-v1/rotational-rate-method") rotational = val;
                            pos = valEnd + 11;
                        }
                        if (ok) {
                            if (version != 0.0 || count != 1.0) {
                                if ((version != 1.0 && version != 2.0) || !std::isfinite(count) || count < 1.0 || count > 4096.0 || count != std::floor(count) ||
                                    (version == 2.0 && rotational != 4.0))
                                    invalid = true;
                                else
                                    result = static_cast<int>(count);
                            }
                            parsedFast = true;
                        }
                    }
                }
            }
        }
    }
    if (!parsedFast) {
        JSBSim::FGXMLFileRead reader;
        auto root = reader.LoadXMLDocument(SGPath(key), false);
        if (!root) return 1; // The ordinary loader reports the missing/invalid file.
        auto fcs = root->FindElement("flight_control");
        if (fcs) {
            double version = 0.0, count = 1.0, rotational = 1.0;
            for (auto property = fcs->FindElement("property"); property; property = fcs->FindNextElement("property")) {
                if (!property->GetNumDataLines()) continue;
                const auto name = property->GetDataLine();
                if (name == "fsim/integration-v1/version") version = property->GetAttributeValueAsNumber("value");
                if (name == "fsim/integration-v1/substeps") count = property->GetAttributeValueAsNumber("value");
                if (name == "fsim/integration-v1/rotational-rate-method") rotational = property->GetAttributeValueAsNumber("value");
            }
            if (version != 0.0 || count != 1.0) {
                if ((version != 1.0 && version != 2.0) || !std::isfinite(count) || count < 1.0 || count > 4096.0 || count != std::floor(count) ||
                    (version == 2.0 && rotational != 4.0))
                    invalid = true;
                else
                    result = static_cast<int>(count);
            }
        }
    }
    if (!ec) {
        std::lock_guard<std::mutex> lock(cacheMutex);
        if (cache.size() < 256) cache[key] = CachedSubsteps{fSize, fTime, result, invalid};
    }
    if (invalid) throw std::runtime_error("invalid generated integration-v1 metadata");
    return result;
}

void applyGeneratedRateIntegrator(JSBSim::FGFDMExec& fdm) {
    const PropertyHandle version(fdm.GetPropertyManager()->GetNode("fsim/integration-v1/version",false));
    if (!version.valid() || version.get()!=2.0) return;
    const PropertyHandle method(fdm.GetPropertyManager()->GetNode("fsim/integration-v1/rotational-rate-method",false));
    if (!method.valid() || method.get()!=4.0) throw std::runtime_error("invalid generated rotational-rate integrator");
    // FGPropagate::InitModel resets this selector to Euler. Apply only at
    // initialization, before RunIC seeds all derivative history entries.
    fdm.SetPropertyValue("simulation/integrator/rate/rotational",4.0);
}

/// JSBSim ground callback backed by a GroundProvider (design 7.3). Modelled on
/// FGDefaultGroundCallback but with the terrain height taken from the provider
/// at the queried geodetic position. Feet in, feet out (JSBSim internals).
class ProviderGroundCallback final : public JSBSim::FGGroundCallback {
public:
    ProviderGroundCallback(std::shared_ptr<const GroundProvider> provider, double semiMajorFt, double semiMinorFt)
        : provider_(std::move(provider)),
          moving_(dynamic_cast<const MovingGroundProviderV1*>(provider_.get())),
          a_(semiMajorFt),
          b_(semiMinorFt) {}

    // JSBSim asks once per contact point per step. The geodetic conversion
    // (iterative) is done for the first point of a step only; the others -
    // metres away, on the same aircraft - are placed in its local east-north-up
    // frame, which is exact to d^2 / 2R (under 0.1 mm within kLocalFt). The
    // terrain is still sampled under every point.
    double GetAGLevel(double t, const JSBSim::FGLocation& loc, JSBSim::FGLocation& contact,
                      JSBSim::FGColumnVector3& normal, JSBSim::FGColumnVector3& vel,
                      JSBSim::FGColumnVector3& angularVel) const override {
        vel.InitMatrix();
        angularVel.InitMatrix();
        const bool stepQuery = (t > 0.0);
        if (stepQuery && t != depthT_) {
            depthT_ = t;
            deepestFt_ = std::numeric_limits<double>::infinity();
            deepestMovingFt_ = std::numeric_limits<double>::infinity();
        } // (a new step's queries)

        const double x = loc(1), y = loc(2), z = loc(3);
        const double r2 = x * x + y * y + z * z;
        // Guard against degenerate/uninitialized ECEF queries (e.g. default-constructed FGLocation (0,0,0) or (1,0,0)
        // whose geodetic altitude evaluates to -a = -6.37814e6 m). Never poison ENU cache or deepest penetration.
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || r2 < 0.25 * b_ * b_) {
            if (!warnedDegenerateLoc_) {
                warnedDegenerateLoc_ = true;
                LOG_WARN("sim") << "ground callback ignored degenerate ECEF query at t=" << t
                                << " loc=(" << x << ", " << y << ", " << z << ") ft";
            }
            normal = JSBSim::FGColumnVector3(0.0, 0.0, 1.0);
            contact.SetEllipse(a_, b_);
            contact = JSBSim::FGColumnVector3(a_, 0.0, 0.0);
            return 0.0;
        }
        double lat, lon, alt;
        double sinLat, cosLat, sinLon, cosLon, rnFt;
        const double dx = x - x0_, dy = y - y0_, dz = z - z0_;
        const double distSq = dx * dx + dy * dy + dz * dz;
        const double e2 = 1.0 - (b_ * b_) / (a_ * a_);
        if (stepQuery && t == t0_ && distSq < kLocalFt * kLocalFt) {
            const double e = -sinLon0_ * dx + cosLon0_ * dy;
            const double n = -sinLat0_ * cosLon0_ * dx - sinLat0_ * sinLon0_ * dy + cosLat0_ * dz;
            const double u = cosLat0_ * cosLon0_ * dx + cosLat0_ * sinLon0_ * dy + sinLat0_ * dz;
            lat = lat0_ + n / feetPerRadLat_;
            lon = lon0_ + e / feetPerRadLon_;
            alt = alt0_ + u;
            // First-order trig update exact to (d/R)^2 < 1e-11 rad within kLocalFt (50 ft).
            const double dLat = lat - lat0_, dLon = lon - lon0_;
            sinLat = sinLat0_ + cosLat0_ * dLat;
            cosLat = cosLat0_ - sinLat0_ * dLat;
            sinLon = sinLon0_ + cosLon0_ * dLon;
            cosLon = cosLon0_ - sinLon0_ * dLon;
            rnFt = rn0_;
        } else {
            JSBSim::FGLocation l = loc;
            l.SetEllipse(a_, b_);
            lat = l.GetGeodLatitudeRad();
            lon = l.GetLongitude();
            alt = l.GetGeodAltitude();
            if (!std::isfinite(lat) || !std::isfinite(lon) || !std::isfinite(alt) || alt < -0.25 * b_) {
                if (!warnedDegenerateLoc_) {
                    warnedDegenerateLoc_ = true;
                    LOG_WARN("sim") << "ground callback ignored non-physical geodetic altitude at t=" << t
                                    << " alt_ft=" << alt << " loc=(" << x << ", " << y << ", " << z << ") ft";
                }
                normal = JSBSim::FGColumnVector3(0.0, 0.0, 1.0);
                contact.SetEllipse(a_, b_);
                contact = JSBSim::FGColumnVector3(a_, 0.0, 0.0);
                return 0.0;
            }
            sinLat = std::sin(lat);
            cosLat = std::cos(lat);
            sinLon = std::sin(lon);
            cosLon = std::cos(lon);
            const double w = std::sqrt(1.0 - e2 * sinLat * sinLat);
            rnFt = a_ / w;
            if (stepQuery) {
                t0_ = t;
                x0_ = x, y0_ = y, z0_ = z;
                lat0_ = lat, lon0_ = lon, alt0_ = alt;
                sinLat0_ = sinLat, cosLat0_ = cosLat, sinLon0_ = sinLon, cosLon0_ = cosLon;
                rn0_ = rnFt;
                // radii of curvature (feet): meridian M and prime vertical N, at the point's height
                feetPerRadLat_ = a_ * (1.0 - e2) / (w * w * w) + alt;
                feetPerRadLon_ = (rn0_ + alt) * cosLat0_;
            }
        }

        if (moving_) {
            MovingGroundSampleV1 mg{};
            if (moving_->sampleMovingGroundV1(lat, lon, units::feetToMetres(alt), mg) && mg.active) {
                const double nMag = std::hypot(std::hypot(mg.normalEcef[0], mg.normalEcef[1]), mg.normalEcef[2]);
                if (nMag > 1e-9) {
                    normal = JSBSim::FGColumnVector3(mg.normalEcef[0] / nMag,
                                                     mg.normalEcef[1] / nMag,
                                                     mg.normalEcef[2] / nMag);
                } else {
                    normal = JSBSim::FGColumnVector3(cosLat * cosLon, cosLat * sinLon, sinLat);
                }
                vel = JSBSim::FGColumnVector3(units::metresToFeet(mg.velocityEcefMs[0]),
                                              units::metresToFeet(mg.velocityEcefMs[1]),
                                              units::metresToFeet(mg.velocityEcefMs[2]));
                angularVel = JSBSim::FGColumnVector3(mg.angularVelEcefRadS[0],
                                                     mg.angularVelEcefRadS[1],
                                                     mg.angularVelEcefRadS[2]);
                const double terrainFt = units::metresToFeet(mg.heightAboveEllipsoidM);
                contact.SetEllipse(a_, b_);
                contact = JSBSim::FGColumnVector3((rnFt + terrainFt) * cosLat * cosLon,
                                                  (rnFt + terrainFt) * cosLat * sinLon,
                                                  (rnFt * (1.0 - e2) + terrainFt) * sinLat);
                if (stepQuery) deepestMovingFt_ = std::min(deepestMovingFt_, alt - terrainFt);
                return alt - terrainFt;
            }
        }

        normal = JSBSim::FGColumnVector3(cosLat * cosLon, cosLat * sinLon, sinLat);

        double terrainFt;
        // High-altitude micro-step terrain reuse: within 1e-7 rad (~0.6 m, < 1/6 of a zoom-15
        // elevation texel) and > 3000 ft AGL (far above ground effect & carrier decks), reuse
        // the cached terrain elevation to avoid redundant Mercator trig on 100+ missile substeps/tick.
        if (stepQuery && hasTerrain_ && alt > 700.0 && (alt - lastTerrainFt_) > 3000.0 &&
            std::abs(lat - lastTerrainLat_) < 1e-7 && std::abs(lon - lastTerrainLon_) < 1e-7) {
            terrainFt = lastTerrainFt_;
        } else {
            terrainFt = units::metresToFeet(provider_->pointHeightAboveEllipsoidM(lat, lon));
            if (stepQuery) {
                hasTerrain_ = true;
                lastTerrainLat_ = lat;
                lastTerrainLon_ = lon;
                lastTerrainFt_ = terrainFt;
            }
        }
        contact.SetEllipse(a_, b_);
        contact = JSBSim::FGColumnVector3((rnFt + terrainFt) * cosLat * cosLon,
                                          (rnFt + terrainFt) * cosLat * sinLon,
                                          (rnFt * (1.0 - e2) + terrainFt) * sinLat);
        if (stepQuery) deepestFt_ = std::min(deepestFt_, alt - terrainFt);
        return alt - terrainFt;
    }

    const MovingGroundProviderV1* movingProvider() const noexcept { return moving_; }

    /// Query authoritative ground elevation (m MSL, including moving carrier decks when over a deck)
    /// at an arbitrary geodetic point for swept-segment terrain collision detection.
    double terrainHeightAtM(double latRad, double lonRad, double altMslM, bool* onMovingDeck = nullptr) const noexcept {
        if (onMovingDeck) *onMovingDeck = false;
        if (moving_) {
            MovingGroundSampleV1 mg{};
            if (moving_->sampleMovingGroundV1(latRad, lonRad, altMslM, mg) && mg.active) {
                if (onMovingDeck) *onMovingDeck = true;
                return mg.heightAboveEllipsoidM;
            }
        }
        return provider_ ? provider_->pointHeightAboveEllipsoidM(latRad, lonRad) : 0.0;
    }

    /// The lowest a point it was asked about stood above the terrain under it, in the last step's queries (feet; + above):
    /// its CG's and every contact point's - the gear's and the structure's.
    double deepestFt() const noexcept { return std::min(deepestFt_, deepestMovingFt_); }
    /// Deepest penetration against static terrain/runway/ocean only (excludes moving carrier decks).
    double deepestStaticFt() const noexcept { return deepestFt_; }
    /// Deepest penetration against a moving carrier deck only.
    double deepestMovingFt() const noexcept { return deepestMovingFt_; }

    /// Drops the step's frame: the next query starts a new one, as a new
    /// callback's first does.
    void forget() noexcept {
        t0_ = -1.0;
        hasTerrain_ = false;
        depthT_ = -1.0;
        deepestFt_ = std::numeric_limits<double>::infinity();
        deepestMovingFt_ = std::numeric_limits<double>::infinity();
        warnedDegenerateLoc_ = false;
    }

    // JSBSim may try to move the terrain (IC files, scripts); the provider is
    // authoritative, so these are deliberately ignored.
    void SetTerrainElevation(double) override {}
    void SetEllipse(double semimajor, double semiminor) override {
        a_ = semimajor;
        b_ = semiminor;
    }

private:
    static constexpr double kLocalFt = 50.0; // points within 50 ft share local ENU frame (exact to < 0.02 mm)

    std::shared_ptr<const GroundProvider> provider_;
    const MovingGroundProviderV1* moving_ = nullptr;
    double a_, b_;
    // The local ENU linearization origin (ECEF feet); one vehicle's
    // callback is only ever called from the thread stepping that vehicle.
    mutable double t0_ = -1.0, x0_ = 0.0, y0_ = 0.0, z0_ = 0.0;
    mutable double lat0_ = 0.0, lon0_ = 0.0, alt0_ = 0.0;
    mutable double sinLat0_ = 0.0, cosLat0_ = 1.0, sinLon0_ = 0.0, cosLon0_ = 1.0;
    mutable double rn0_ = 1.0, feetPerRadLat_ = 1.0, feetPerRadLon_ = 1.0;
    mutable bool hasTerrain_ = false;
    mutable double lastTerrainLat_ = 0.0, lastTerrainLon_ = 0.0, lastTerrainFt_ = 0.0;
    mutable double depthT_ = -1.0, deepestFt_ = std::numeric_limits<double>::infinity();
    mutable double deepestMovingFt_ = std::numeric_limits<double>::infinity();
    mutable bool warnedDegenerateLoc_ = false;
};

bool finite(double v) noexcept { return std::isfinite(v); }

constexpr double kGroundSpawnCgHeightM = 1.5;   // CG start height for on-ground spawns before ground trim
constexpr double kStrikeDepthM = 1.0;           // a point this far into static ground under it: the vehicle struck the terrain
constexpr double kMovingDeckStrikeDepthM = 2.8; // moving pitching/heaving carrier deck: only catastrophic hull slam, not Sea-State-6 gear excursion

#ifdef _WIN32
constexpr const char* kNullDevice = "NUL";
#else
constexpr const char* kNullDevice = "/dev/null";
#endif

} // namespace

/// A property's value as the aircraft was loaded.
struct JsbsimModel::InitialProperty {
    SGPropertyNode* node;
    simgear::props::Type type;
    double value; ///< a double's or float's, else an integer's or a bool's, exactly
};

namespace {

void collectPlain(SGPropertyNode* n, std::vector<SGPropertyNode*>& out) {
    for (int i = 0; i < n->nChildren(); ++i) {
        SGPropertyNode* c = n->getChild(i);
        if (!c->isTied()) switch (c->getType()) {
            case simgear::props::BOOL:
            case simgear::props::INT:
            case simgear::props::LONG:
            case simgear::props::FLOAT:
            case simgear::props::DOUBLE: out.push_back(c); break;
            default: break;
            }
        if (c->nChildren() > 0) collectPlain(c, out);
    }
}

} // namespace

// JSBSim's reset (each model's InitModel) returns the models' own state, and
// with it the properties they tie, to where a load leaves them - but not the
// plain properties: what the flight control system's components and the
// aircraft's functions last wrote stays, and the first pass of the next start
// reads it before they write it again. So they are kept as loaded, and put
// back on reset, with the few tied ones JSBSim's reset leaves.
void JsbsimModel::saveInitialProperties() {
    std::vector<SGPropertyNode*> nodes;
    collectPlain(fdm_->GetPropertyManager()->GetNode(), nodes);
    // The flight control system's commands its own reset leaves (FGFCS::InitModel):
    // the gear (a new model's is down), the brakes and the propeller levers.
    auto pm = fdm_->GetPropertyManager();
    for (const char* path : {"gear/gear-cmd-norm", "gear/gear-pos-norm", "fcs/left-brake-cmd-norm", "fcs/right-brake-cmd-norm",
                             "fcs/center-brake-cmd-norm"})
        if (auto* n = pm->GetNode(path)) nodes.push_back(n);
    for (unsigned i = 0; i < fdm_->GetPropulsion()->GetNumEngines(); ++i)
        for (const char* path : {"fcs/advance-cmd-norm", "fcs/feather-cmd-norm"})
            if (auto* n = pm->GetNode(path, static_cast<int>(i))) nodes.push_back(n);
    // FGMassBalance::InitModel leaves authored PointMass weights/locations
    // tied to their last values. Restore the actual loaded fuel/station
    // point masses, including their centroids, before RunIC recomputes CG/J.
    // Damage-added point masses are created later and retain their separate
    // damageMasses_ reset path; derived mass-balance outputs are not saved.
    for (int i = 0;; ++i) {
        auto* weight = pm->GetNode("inertia/pointmass-weight-lbs", i, false);
        if (!weight) break;
        nodes.push_back(weight);
        for (const char* path : {"inertia/pointmass-location-X-inches", "inertia/pointmass-location-Y-inches",
                                "inertia/pointmass-location-Z-inches"})
            if (auto* n = pm->GetNode(path, i, false)) nodes.push_back(n);
    }
    initialProperties_.clear();
    initialProperties_.reserve(nodes.size());
    for (SGPropertyNode* n : nodes) {
        const auto type = n->getType();
        const double v = type == simgear::props::BOOL   ? (n->getBoolValue() ? 1.0 : 0.0)
                         : type == simgear::props::INT  ? static_cast<double>(n->getIntValue())
                         : type == simgear::props::LONG ? static_cast<double>(n->getLongValue())
                                                        : n->getDoubleValue();
        initialProperties_.push_back({n, type, v});
    }
}

void JsbsimModel::restoreInitialProperties() {
    for (const auto& p : initialProperties_) switch (p.type) {
        case simgear::props::BOOL: p.node->setBoolValue(p.value != 0.0); break;
        case simgear::props::INT: p.node->setIntValue(static_cast<int>(p.value)); break;
        case simgear::props::LONG: p.node->setLongValue(static_cast<long>(p.value)); break;
        case simgear::props::FLOAT: p.node->setFloatValue(static_cast<float>(p.value)); break;
        default: p.node->setDoubleValue(p.value); break;
        }
}

JsbsimModel::JsbsimModel(double dt, std::shared_ptr<const GroundProvider> ground)
    : dt_(dt), ground_(std::move(ground)) {
    installJsbsimLogBridge();

    // Quiet JSBSim's own console chatter before the first instance prints its banner.
    JSBSim::FGJSBBase::debug_lvl = 0;

    createNativeExecV1();
}

void JsbsimModel::createNativeExecV1() {
    fdm_ = std::make_unique<JSBSim::FGFDMExec>();
    fdm_->SetDebugLevel(0);
    fdm_->Setdt(dt_);
    fdm_->DisableOutput();

    auto inertial = fdm_->GetInertial();
    groundCallback_ = new ProviderGroundCallback(ground_, inertial->GetSemimajor(), inertial->GetSemiminor());
    inertial->SetGroundCallback(groundCallback_);
}

void JsbsimModel::clearNativeBindingsV1() {
    // Raw property pointers and initial-state entries must never outlive their
    // native property tree. Drop them BEFORE the old exec Unbinds its models.
    passiveRolleron_.reset();passiveRolleronOutputs_.clear();passiveReaction_={};
    throttleCmd_.clear();rotorRpm_.clear();initialProperties_.clear();
    rotorAirframeReads_={};rotorPassiveReads_={};rotorAirframeBound_=false;
    for(auto* handle:{&aileronCmd_,&elevatorCmd_,&rudderCmd_,&flapCmd_,&gearCmd_,&leftBrakeCmd_,&rightBrakeCmd_,
        &speedbrakeCmd_,&pitchTrimCmd_,&extForceMag_,&extForceX_,&extForceY_,&extForceZ_,&extMomentMag_,
        &extMomentL_,&extMomentM_,&extMomentN_,&extLocX_,&extLocY_,&extLocZ_,&cgX_,&cgY_,&cgZ_,
        &lefPosDeg_,&batteryCharge_,&batteryCapacity_,&batteryPower_})*handle={};
    failedActuators_.clear();damageMasses_.clear();damageMassesUsed_=0;
    loadedBaseJ_.clear();baseJ_.clear();changing_=false;
    std::fill(std::begin(baseCgIn_),std::end(baseCgIn_),0.);
    std::fill(std::begin(changeCgIn_),std::end(changeCgIn_),0.);
    crashState_={};structuralIncoming_={};primedPreStepState_={};preStepStatePrimed_=false;structuralObserved_={};lastGood_={};
}

JsbsimModel::~JsbsimModel() = default;

bool JsbsimModel::load(const AircraftSpec& aircraft, const InitialConditions& ic) {
    // Upstream JSBSim LoadModel touches process-global static state (e.g. FGXMLElement::convert,
    // FGJSBBase::debug_lvl, expat/XML tables). Serialize the XML/model load phase so background
    // standby preloaders never race with main-thread vehicle spawns (0xC0000005 on high-core CPUs).
    static std::mutex s_loadMutex;
    std::lock_guard<std::mutex> loadGuard(s_loadMutex);

    // Upstream LoadModel reuses a property tree and re-allocates model owners
    // without the destructor's Unbind phase. A complete new load therefore
    // owns a fresh exec; reset() deliberately keeps its existing contract.
    if(!fdm_||!fdm_->GetModelName().empty()) {
        const auto random=fdm_?fdm_->GetRandomGenerator():nullptr;
        clearNativeBindingsV1();groundCallback_=nullptr;
        fdm_.reset(); // Destructor Unbinds callbacks while old models live.
        try {
            createNativeExecV1();
            if(random)*fdm_->GetRandomGenerator()=*random;
        } catch(const std::exception& error) {
            loaded_=false;LOG_ERROR("sim")<<"JSBSim fresh reload failed: "<<error.what();return false;
        }
    }
    rotorAirframeBound_=false;
    passiveRolleron_.reset();passiveRolleronOutputs_.clear();
    loaded_ = false;
    diverged_ = crashed_ = false;
    preStepStatePrimed_ = false;
    structuralContact_ = false;
    structuralObservedValid_ = false;
    contactLoad_ = {};
    stepCount_ = 0;
    hasPrevPos_ = false;
    prevOnGround_ = ic.onGround;
    gndSurfInit_ = false;
    gndMask_ = gndAileronRad_ = gndElevatorRad_ = gndRudderRad_ = gndLefRad_ = 0.0;

    const SGPath root(aircraft.jsbsimRoot.string());
    fdm_->SetRootDir(root);
    fdm_->SetAircraftPath(aircraft.aircraftDir.empty() ? SGPath("aircraft") : SGPath(aircraft.aircraftDir.string()));
    fdm_->SetEnginePath(SGPath("engine"));
    fdm_->SetSystemsPath(SGPath("systems"));

    try {
        // LoadModel may reuse the property tree. An earlier generated asset
        // must not leave version2 selectors on a later stock/legacy load.
        for (const auto& [name,value] : std::array{
                std::pair{"fsim/integration-v1/version",0.0},
                std::pair{"fsim/passive-rolleron-v1/version",0.0},
                std::pair{"fsim/passive-rolleron-v1/count",0.0},
                std::pair{"fsim/ducted-inlet-v2/version",0.0},
                std::pair{"fsim/integration-v1/substeps",1.0},
                std::pair{"fsim/integration-v1/rotational-rate-method",1.0}}) {
            if (fdm_->GetPropertyManager()->GetNode(name,false)) fdm_->SetPropertyValue(name,value);
        }
        fdm_->Setdt(dt_ / generatedIntegrationSubsteps(aircraft));
        if (!fdm_->LoadModel(aircraft.name)) {
            LOG_ERROR("sim") << "JSBSim failed to load aircraft '" << aircraft.name << "' from "
                             << (aircraft.aircraftDir.empty() ? aircraft.jsbsimRoot / "aircraft" : aircraft.aircraftDir).string();
            return false;
        }
        bindPassivePlantV1();
    } catch (const std::exception& e) {
        LOG_ERROR("sim") << "JSBSim exception loading '" << aircraft.name << "': " << e.what();
        return false;
    } catch (const std::string& message) {
        LOG_ERROR("sim") << "JSBSim exception loading '" << aircraft.name << "': " << message;
        return false;
    } catch (const char* message) {
        LOG_ERROR("sim") << "JSBSim exception loading '" << aircraft.name << "': " << message;
        return false;
    } catch (...) {
        LOG_ERROR("sim") << "JSBSim unknown exception loading '" << aircraft.name << "'";
        return false;
    }

    silenceOutputs();
    installExternalReaction();
    cacheCommandNodes();
    saveInitialProperties();

    try {
        applyGeneratedRateIntegrator(*fdm_);
        applyInitialConditions(ic);
        if (!fdm_->RunIC()) {
            LOG_ERROR("sim") << "JSBSim RunIC failed for '" << aircraft.name << "'";
            return false;
        }
        if (ic.enginesRunning) startEngines();
        settleOnGround(ic);
    } catch (const std::exception& e) {
        LOG_ERROR("sim") << "JSBSim exception in initial conditions: " << e.what();
        return false;
    }

    loaded_ = true;
    hasPrevPos_ = false;
    prevOnGround_ = ic.onGround;
    {
        // its empty CG - its model's origin - from what its mass balance sums (W cg = EW base + point masses' moments
        // + tanks' + gas's)
        auto mb = fdm_->GetMassBalance();
        const JSBSim::FGColumnVector3 moment = mb->GetXYZcg() * mb->GetWeight() - mb->GetPointMassMoment() -
                                               fdm_->GetPropulsion()->GetTanksMoment() -
                                               mb->in.GasMoment;
        for (unsigned k = 0; k < 3; ++k) baseCgIn_[k] = mb->GetEmptyWeight() > 0.0 ? moment(k + 1) / mb->GetEmptyWeight() : mb->GetXYZcg(static_cast<int>(k + 1));
        // unless its file says where its model's origin is (fsim/model/origin-*-in, its structural frame): a missile's
        // is its CG as it is launched, its motor full - what its picture is drawn about and what a station holds -
        // while its empty CG is its structure's, burnt out (hangar's storebodies.py)
        auto pm = fdm_->GetPropertyManager();
        static const char* const kOrigin[3] = {"fsim/model/origin-x-in", "fsim/model/origin-y-in", "fsim/model/origin-z-in"};
        if (pm->GetNode(kOrigin[0], false))
            for (unsigned k = 0; k < 3; ++k)
                if (auto node = pm->GetNode(kOrigin[k], false)) baseCgIn_[k] = node->getDoubleValue();
    }
    checkSpawnInTerrain(ic);
    LOG_DEBUG("sim") << "loaded '" << aircraft.name << "', " << fdm_->GetPropulsion()->GetNumEngines()
                     << " engine(s), dt=" << dt_;
    return true;
}

// A reset starts the vehicle as a load of the same aircraft with the same
// conditions does, to the bit, whatever the model flew before (design 7.2):
// the models are put back where a load leaves them, and then the start is a
// load's - the same conditions, the same passes, in the same order. A reused
// model then flies as a new one would, and an episode's start depends on its
// conditions alone.
bool JsbsimModel::reset(const InitialConditions& ic) {
    if (!loaded_) return false;
    diverged_ = crashed_ = false;
    preStepStatePrimed_ = false;
    structuralContact_ = false;
    structuralObservedValid_ = false;
    contactLoad_ = {};
    stepCount_ = 0;
    hasPrevPos_ = false;
    prevOnGround_ = ic.onGround;
    gndSurfInit_ = false;
    gndMask_ = gndAileronRad_ = gndElevatorRad_ = gndRudderRad_ = gndLefRad_ = 0.0;
    try {
        // RunIC() reopens every output file; JSBSim only closes them when a
        // new output is started, so close them first (keeping the null name)
        // or the reopen fails and is logged on every reset.
        silenceOutputs();
        fdm_->GetOutput()->SetStartNewOutput();
        // Every model back to its initial state (InitModel), without the IC
        // pass; JSBSim is built with what its own reset missed (an actuator's
        // first run, the last lift, the stall hysteresis's limits and the
        // reference point's shift, the CG: cmake/JsbsimPatches.cmake).
        fdm_->ResetToInitialConditions(JSBSim::FGFDMExec::DONT_EXECUTE_RUN_IC);
        // What it leaves behind: a propeller's RPM (FGPropeller::ResetToIC
        // clears only the induced velocity; after a blow-up the start's passes
        // computed thrust from it), and properties (saveInitialProperties).
        auto propulsion = fdm_->GetPropulsion();
        for (unsigned i = 0; i < propulsion->GetNumEngines(); ++i)
            if (auto* thruster = propulsion->GetEngine(i)->GetThruster()) thruster->SetRPM(0.0);
        restoreInitialProperties();
        if(passiveRolleron_)passiveRolleron_->reset();
        passiveReaction_[0].set(0);passiveReaction_[4].set(0);
        // what damage changed (an engine's seizure JSBSim's own reset clears)
        for (const auto& name : failedActuators_) fdm_->SetPropertyValue(name, 0.0);
        failedActuators_.clear();
        for (const int k : damageMasses_) fdm_->SetPropertyValue("inertia/pointmass-weight-lbs[" + std::to_string(k) + "]", 0.0);
        damageMassesUsed_ = 0;
        if (!loadedBaseJ_.empty()) {
            // (its own inertia back, as loaded)
            const auto& J = loadedBaseJ_;
            fdm_->GetMassBalance()->SetAircraftBaseInertias(JSBSim::FGMatrix33(J[0], J[1], J[2], J[3], J[4], J[5], J[6], J[7], J[8]));
            baseJ_ = loadedBaseJ_;
        }
        changing_ = false;
        applyGeneratedRateIntegrator(*fdm_);
        applyInitialConditions(ic);
        if (!fdm_->RunIC()) {
            LOG_ERROR("sim") << "JSBSim RunIC failed on reset";
            return false;
        }
        if (ic.enginesRunning) startEngines();
        settleOnGround(ic);
    } catch (const std::exception& e) {
        LOG_ERROR("sim") << "JSBSim exception on reset: " << e.what();
        return false;
    }
    checkSpawnInTerrain(ic);
    return true;
}

bool JsbsimModel::seizeEngine(int engine) {
    if (!loaded_ || engine < 0 || static_cast<unsigned>(engine) >= fdm_->GetPropulsion()->GetNumEngines()) return false;
    fdm_->SetPropertyValue("propulsion/engine[" + std::to_string(engine) + "]/seized", 1.0);
    return true;
}

int JsbsimModel::failChannel(const std::string& channel) {
    if (!loaded_ || channel.empty()) return 0;
    int failed = 0;
    for (const auto& [below, value] : properties("fcs")) {
        (void)value;
        const std::string name = "fcs/" + below, tail = "/malfunction/fail_stuck"; // (the listing's names are below its prefix)
        if (name.size() <= tail.size() || name.compare(name.size() - tail.size(), tail.size(), tail) != 0) continue;
        const std::string actuator = name.substr(0, name.size() - tail.size());
        if (actuator.find(channel) == std::string::npos) continue;
        fdm_->SetPropertyValue(name, 1.0);
        failedActuators_.push_back(name);
        ++failed;
    }
    return failed;
}

bool JsbsimModel::removeMass(double kg, const double at[3]) {
    if (!loaded_ || !(kg > 0.0)) return false;
    constexpr double kLbsPerKg = 2.20462262185, kInPerM = 39.3700787402;
    if (damageMassesUsed_ == damageMasses_.size()) {
        // a point mass of its own (JSBSim's AddPointMass, as its loader adds one), held at no weight until used
        auto leaf = [](const char* name, const std::string& value) {
            auto* e = new JSBSim::Element(name);
            e->AddData(value);
            return e;
        };
        JSBSim::Element_ptr pm = new JSBSim::Element("pointmass");
        pm->AddAttribute("name", "fsim damage " + std::to_string(damageMasses_.size()));
        auto* weight = leaf("weight", "0");
        weight->AddAttribute("unit", "LBS");
        pm->AddChildElement(weight);
        auto* location = new JSBSim::Element("location");
        location->AddAttribute("unit", "IN");
        location->AddChildElement(leaf("x", "0"));
        location->AddChildElement(leaf("y", "0"));
        location->AddChildElement(leaf("z", "0"));
        pm->AddChildElement(location);
        // (its index: the next after those the aircraft and earlier damage have - JSBSim numbers them in order)
        int next = 0;
        while (fdm_->GetPropertyManager()->HasNode("inertia/pointmass-weight-lbs[" + std::to_string(next) + "]")) ++next;
        damageMasses_.push_back(next);
        fdm_->GetMassBalance()->AddPointMass(pm);
    }
    const int k = damageMasses_[damageMassesUsed_++];
    const std::string base = "inertia/pointmass-";
    const std::string index = "[" + std::to_string(k) + "]";
    fdm_->SetPropertyValue(base + "location-X-inches" + index, at[0] * kInPerM);
    fdm_->SetPropertyValue(base + "location-Y-inches" + index, at[1] * kInPerM);
    fdm_->SetPropertyValue(base + "location-Z-inches" + index, at[2] * kInPerM);
    fdm_->SetPropertyValue(base + "weight-lbs" + index, -kg * kLbsPerKg);
    return true;
}

void JsbsimModel::runMassBalance() {
    // Freeze native tank inputs once. Native order/units and the canonical
    // GetPointmassInertia calculation are retained; no parallel-axis tensor
    // translation or extra full mass-balance Run is used to converge the CG.
    // Access the pinned native protected conversion without copying a unit
    // constant or constructing/casting a native base object.
    struct NativeMassUnits : private JSBSim::FGJSBBase {
        static double poundsToSlugs() noexcept { return lbtoslug; }
    };
    struct TankInput {
        double pounds;
        JSBSim::FGColumnVector3 positionIn;
        double intrinsic[3];
    };
    auto mb = fdm_->GetMassBalance();
    auto prop = fdm_->GetPropulsion();
    const auto count = prop->GetNumTanks();
    if (count > std::numeric_limits<unsigned>::max())
        throw std::runtime_error("native tank count exceeds indexed native API");
    std::vector<TankInput> tanks;
    tanks.reserve(count);
    double weight = 0.0;
    JSBSim::FGColumnVector3 moment(0.0, 0.0, 0.0);
    for (unsigned index = 0; index < count; ++index) {
        const auto tank = prop->GetTank(index);
        tanks.push_back({tank->GetContents(), tank->GetXYZ(),
                         {tank->GetIxx(), tank->GetIyy(), tank->GetIzz()}});
        const auto& input = tanks.back();
        weight += input.pounds;
        moment += input.positionIn * input.pounds;
    }
    const auto refresh = +[](JSBSim::FGMassBalance& balance, const void* context) noexcept {
        const auto& inputs = *static_cast<const std::vector<TankInput>*>(context);
        JSBSim::FGMatrix33 inertia;
        inertia.InitMatrix();
        for (const auto& input : inputs) {
            inertia += balance.GetPointmassInertia(NativeMassUnits::poundsToSlugs() * input.pounds,
                                                   input.positionIn);
            inertia(1, 1) += input.intrinsic[0];
            inertia(2, 2) += input.intrinsic[1];
            inertia(3, 3) += input.intrinsic[2];
        }
        balance.in.TankInertia = inertia;
    };
    mb->in.TanksWeight = weight;
    mb->in.TanksMoment = moment;
    // Preserve the original pre-function input phase as well. The same frozen
    // rows are then recomposed at the newly published CG inside the one run.
    refresh(*mb, &tanks);
    mb->in.WOW = fdm_->GetGroundReactions()->GetWOW();
    // Gas inputs and mated-child semantics remain native pass-through; this
    // repair closes tank-reference coherence, not those separate model domains.
    mb->RunWithInputRefreshV1(false, refresh, &tanks);
}

JsbsimModel::Rigid JsbsimModel::rigid() const {
    Rigid r;
    if (!loaded_) return r;
    constexpr double kKgPerSlug = 14.5939029372, kMPerFt = 0.3048;
    auto mb = fdm_->GetMassBalance();
    auto p = fdm_->GetPropagate();
    r.massKg = mb->GetMass() * kKgPerSlug;
    const JSBSim::FGLocation& l = p->GetLocation();
    const JSBSim::FGColumnVector3 v = p->GetECEFVelocity();
    const JSBSim::FGMatrix33& T = p->GetTb2ec();
    for (unsigned k = 1; k <= 3; ++k) {
        r.cgEcef[k - 1] = l(k) * kMPerFt;
        r.velocityEcef[k - 1] = v(k) * kMPerFt;
        r.ratesBody[k - 1] = p->GetPQR(static_cast<int>(k));
        r.cgStructural[k - 1] = mb->GetXYZcg(static_cast<int>(k)) * 0.0254;
        for (unsigned c = 1; c <= 3; ++c) r.bodyToEcef[3 * (k - 1) + (c - 1)] = T(k, c);
    }
    return r;
}

void JsbsimModel::setBodyRates(const double ratesBody[3]) {
    if (!loaded_) return;
    preStepStatePrimed_ = false;
    for (unsigned k = 1; k <= 3; ++k) fdm_->GetPropagate()->SetPQR(k, ratesBody[k - 1]);
}

bool JsbsimModel::cgFromOriginBodyM(double out[3]) const {
    out[0] = out[1] = out[2] = 0.0;
    if (!loaded_) return false;
    constexpr double kMPerIn = 0.0254;
    const auto& cg = fdm_->GetMassBalance()->GetXYZcg();
    // (structural x aft, z up; body x forward, z down)
    out[0] = -(cg(1) - baseCgIn_[0]) * kMPerIn;
    out[1] = (cg(2) - baseCgIn_[1]) * kMPerIn;
    out[2] = -(cg(3) - baseCgIn_[2]) * kMPerIn;
    return true;
}

bool JsbsimModel::applyImpulse(const double linearBodyNs[3], const double angularBodyNms[3]) {
    if (!loaded_) return false;
    preStepStatePrimed_ = false;
    constexpr double kLbfSPerNs = 0.224808943099711, kLbfFtSPerNms = 0.737562149277;
    auto mb = fdm_->GetMassBalance();
    auto propagate = fdm_->GetPropagate();
    if (linearBodyNs && mb->GetMass() > 0.0)
        for (unsigned k = 1; k <= 3; ++k)
            propagate->SetUVW(k, propagate->GetUVW(static_cast<int>(k)) + linearBodyNs[k - 1] * kLbfSPerNs / mb->GetMass());
    if (angularBodyNms) {
        const JSBSim::FGColumnVector3 L(angularBodyNms[0] * kLbfFtSPerNms, angularBodyNms[1] * kLbfFtSPerNms, angularBodyNms[2] * kLbfFtSPerNms);
        const JSBSim::FGColumnVector3 dw = mb->GetJinv() * L;
        for (unsigned k = 1; k <= 3; ++k) propagate->SetPQR(k, propagate->GetPQR(static_cast<int>(k)) + dw(k));
    }
    return true;
}

bool JsbsimModel::rigidMassPropertiesV1(RigidMassPropertiesV1& out) const noexcept {
    if (!loaded_ || !fdm_) return false;
    const auto mass=fdm_->GetMassBalance();
    constexpr double kgPerSlug=14.5939029372064, kgM2PerSlugFt2=1.3558179483314;
    out.massKg=mass->GetMass()*kgPerSlug;
    const auto& inertia=mass->GetJ();
    for (unsigned r=0;r<3;++r) for (unsigned c=0;c<3;++c)
        out.inertiaBodyKgM2[3*r+c]=inertia(r+1,c+1)*kgM2PerSlugFt2;
    return std::isfinite(out.massKg) && out.massKg>0;
}

bool JsbsimModel::ownRotorAirframeAccelerationV1(double acceleration[3],double lagS[3],double specificForceBody[3],bool& passiveIncluded) {
    passiveIncluded=false;
    if(!loaded_ || crashed_ || !fdm_ || !acceleration || !lagS || !specificForceBody)return false;
    if(!rotorAirframeBound_) {
        // This optional observer is absent on fixed-wing and older assets.
        // Query without the public unknown-property warning side effect.
        const auto optional=[&](const std::string& name){return PropertyHandle(fdm_->GetPropertyManager()->GetNode(name,false));};
        rotorAirframeReads_[0]=optional("fsim/rotor-airframe-v1/version");
        const char* axes[]={"drag","side","lift","roll","pitch","yaw"};
        for(unsigned k=0;k<6;++k)rotorAirframeReads_[k+1]=optional(std::string("fsim/rotor-airframe-v1/")+axes[k]);
        const char* rates[]={"roll","pitch","yaw"};
        for(unsigned k=0;k<3;++k)rotorAirframeReads_[k+7]=optional(std::string("fsim/hover/")+rates[k]+"/lag_s");
        rotorPassiveReads_[0]=optional("fsim/rotor-passive-v1/version");
        for(unsigned k=0;k<3;++k)rotorPassiveReads_[k+1]=optional(std::string("fsim/rotor-passive-v1/")+"xyz"[k]+"-lbs");
        rotorAirframeBound_=true;
    }
    for(const auto& read:rotorAirframeReads_)if(!read.valid() || !std::isfinite(read.get()))return false;
    if(rotorAirframeReads_[0].get()!=1)return false;
    for(unsigned k=0;k<3;++k) {
        lagS[k]=rotorAirframeReads_[k+7].get();
        if(!(lagS[k]>0))return false;
    }
    // Same native frame convention and CG transfer as FGAerodynamics::Run.
    // The six post-functions contain the common airframe alone, so this
    // retains propulsive torque, rotor damping and rotor reaction authority.
    const JSBSim::FGColumnVector3 wind(-rotorAirframeReads_[1].get(),rotorAirframeReads_[2].get(),-rotorAirframeReads_[3].get());
    const auto force=fdm_->GetAuxiliary()->GetTw2b()*wind;
    JSBSim::FGColumnVector3 passive(0.,0.,0.);
    if(rotorPassiveReads_[0].valid()) {
        if(rotorPassiveReads_[0].get()!=1)return false;
        for(unsigned k=0;k<3;++k) {
            if(!rotorPassiveReads_[k+1].valid() || !std::isfinite(rotorPassiveReads_[k+1].get()))return false;
            passive(k+1)=rotorPassiveReads_[k+1].get();
        }
        passiveIncluded=true;
    }
    const auto nonthrustForce=force+passive;
    const auto mass=fdm_->GetMassBalance();
    if(!(mass->GetMass()>0))return false;
    const auto arm=mass->StructuralToBody(fdm_->GetAircraft()->GetXYZrp());
    const JSBSim::FGColumnVector3 moment(rotorAirframeReads_[4].get(),rotorAirframeReads_[5].get(),rotorAirframeReads_[6].get());
    const auto omega=fdm_->GetPropagate()->GetPQRi();
    const auto gyro=omega*(mass->GetJ()*omega);
    const auto native=fdm_->GetAccelerations();
    const auto bias=mass->GetJinv()*(moment+arm*nonthrustForce-gyro)+native->GetPQRdot()-native->GetPQRidot();
    for(unsigned k=0;k<3;++k) {
        acceleration[k]=bias(k+1);
        specificForceBody[k]=nonthrustForce(k+1)*.3048/mass->GetMass(); // lb/slug = ft/s^2
        if(!std::isfinite(acceleration[k]) || !std::isfinite(specificForceBody[k]))return false;
    }
    return true;
}

bool JsbsimModel::nativePositionV1(const double positionEcefM[3], NativePositionV1& out) const noexcept {
    if (!loaded_ || !fdm_ || !positionEcefM) return false;
    JSBSim::FGColumnVector3 ecefFeet;
    for (unsigned k=0;k<3;++k) {
        const double value=units::metresToFeet(positionEcefM[k]);
        if (!std::isfinite(value)) return false;
        ecefFeet(k+1)=value;
    }
    if (!(std::hypot(ecefFeet(1),ecefFeet(2),ecefFeet(3))>0)) return false;
    const auto inertial=fdm_->GetInertial();
    JSBSim::FGLocation location(ecefFeet);
    location.SetEllipse(inertial->GetSemimajor(),inertial->GetSemiminor());
    NativePositionV1 converted;
    converted.latitudeRad=location.GetGeodLatitudeRad();
    converted.longitudeRad=location.GetLongitude();
    // FGInitialCondition and FGPropagate both define ASL by this native
    // radial difference. Normal ellipsoidal height is a different input.
    converted.altitudeMslM=units::feetToMetres(location.GetRadius()-location.GetSeaLevelRadius());
    if (!std::isfinite(converted.latitudeRad) || !std::isfinite(converted.longitudeRad) ||
        !std::isfinite(converted.altitudeMslM)) return false;
    out=converted;
    return true;
}

double JsbsimModel::refuel(double kg) {
    if (!loaded_ || !(kg > 0.0) || !std::isfinite(kg)) return 0.0;
    preStepStatePrimed_ = false;
    constexpr double kLbPerKg = 2.20462262185;
    // B-35: enforce declared maximum take-off weight headroom on refuel without changing FlightModel vtable.
    if (auto* mtowNode = fdm_->GetPropertyManager()->GetNode("fsim/envelope/max_takeoff_kg")) {
        const double mtowKg = mtowNode->getDoubleValue();
        if (std::isfinite(mtowKg) && mtowKg > 0.0) {
            runMassBalance();
            const double currentKg = fdm_->GetMassBalance()->GetWeight() / kLbPerKg;
            if (std::isfinite(currentKg)) {
                kg = std::min(kg, std::max(0.0, mtowKg - currentKg));
                if (!(kg > 0.0)) return 0.0;
            }
        }
    }
    const auto& propulsion = fdm_->GetPropulsion();
    double room = 0.0;
    for (unsigned i = 0; i < propulsion->GetNumTanks(); ++i) {
        const auto tank = propulsion->GetTank(i);
        if (tank->GetType() == JSBSim::FGTank::ttFUEL) room += std::max(tank->GetCapacity() - tank->GetContents(), 0.0);
    }
    const double lbs = std::min(kg * kLbPerKg, room);
    if (!(lbs > 0.0)) return 0.0;
    for (unsigned i = 0; i < propulsion->GetNumTanks(); ++i) {
        const auto tank = propulsion->GetTank(i);
        if (tank->GetType() != JSBSim::FGTank::ttFUEL) continue;
        const double space = std::max(tank->GetCapacity() - tank->GetContents(), 0.0);
        tank->SetContents(tank->GetContents() + lbs * space / room);
    }
    runMassBalance();
    return lbs / kLbPerKg;
}

bool JsbsimModel::beginMassChange() {
    if (!loaded_) return false;
    runMassBalance();
    const auto& cg = fdm_->GetMassBalance()->GetXYZcg();
    for (unsigned k = 0; k < 3; ++k) changeCgIn_[k] = cg(k + 1);
    changing_ = true;
    return true;
}

bool JsbsimModel::endMassChange(const double partInertia[6], const double impulseBodyNs[3]) {
    if (!loaded_ || !changing_) return false;
    preStepStatePrimed_ = false;
    changing_ = false;
    auto mb = fdm_->GetMassBalance();
    runMassBalance();
    if (partInertia) {
        // the part's own inertia about its centre off the aircraft's base inertia (its base: what the mass balance
        // sums with nothing of its own, against what it sums with it - JSBSim does not say)
        constexpr double kSlugFt2PerKgM2 = 0.737562149277;
        if (baseJ_.empty()) {
            // its base inertia as it was loaded, to the bit (a reset puts it back, and a vehicle reset after a part
            // left it must fly as a new one does): what the mass balance sums with nothing aboard - every point mass
            // at no weight, every tank empty - is the base inertia alone. (The whole less the rest, as it was taken
            // before, is the same number to a rounding - and a reset aircraft then flew a few bits off a new one.)
            auto pm = fdm_->GetPropertyManager();
            auto propulsion = fdm_->GetPropulsion();
            std::vector<double> weights, contents;
            for (int k = 0;; ++k) {
                const std::string name = "inertia/pointmass-weight-lbs[" + std::to_string(k) + "]";
                if (!pm->GetNode(name, false)) break;
                weights.push_back(fdm_->GetPropertyValue(name));
                fdm_->SetPropertyValue(name, 0.0);
            }
            for (unsigned i = 0; i < propulsion->GetNumTanks(); ++i) {
                contents.push_back(propulsion->GetTank(i)->GetContents());
                propulsion->GetTank(i)->SetContents(0.0);
            }
            runMassBalance();
            const JSBSim::FGMatrix33 base = mb->GetJ();
            for (unsigned r = 1; r <= 3; ++r)
                for (unsigned c = 1; c <= 3; ++c) loadedBaseJ_.push_back(base(r, c));
            for (std::size_t k = 0; k < weights.size(); ++k) fdm_->SetPropertyValue("inertia/pointmass-weight-lbs[" + std::to_string(k) + "]", weights[k]);
            for (unsigned i = 0; i < propulsion->GetNumTanks(); ++i) propulsion->GetTank(i)->SetContents(contents[i]);
            runMassBalance();
            baseJ_ = loadedBaseJ_;
        }
        const double* I = partInertia;
        // (the tensor: its moments on the diagonal, its plain products negated off it)
        const double part[9] = {I[0], -I[3], -I[4], -I[3], I[1], -I[5], -I[4], -I[5], I[2]};
        for (int k = 0; k < 9; ++k) baseJ_[static_cast<std::size_t>(k)] -= part[k] * kSlugFt2PerKgM2;
        const auto& J = baseJ_;
        mb->SetAircraftBaseInertias(JSBSim::FGMatrix33(J[0], J[1], J[2], J[3], J[4], J[5], J[6], J[7], J[8]));
        runMassBalance();
    }
    // the CG's shift (body axes, ft), the state point moved with it in the air (on the ground the mass balance did)
    constexpr double kFtPerIn = 1.0 / 12.0, kLbfSPerNs = 0.224808943099711;
    const auto& cg = mb->GetXYZcg();
    const JSBSim::FGColumnVector3 shift(-(cg(1) - changeCgIn_[0]) * kFtPerIn, (cg(2) - changeCgIn_[1]) * kFtPerIn,
                                        -(cg(3) - changeCgIn_[2]) * kFtPerIn);
    auto propagate = fdm_->GetPropagate();
    // An exact zero displacement must not invalidate native location caches.
    const bool translated=shift(1)!=0.0||shift(2)!=0.0||shift(3)!=0.0;
    if (translated && !fdm_->GetHoldDown() && !fdm_->GetGroundReactions()->GetWOW()) propagate->NudgeBodyLocation(-1.0 * shift);
    // the rest moving as that point of it did, and the reaction on it
    JSBSim::FGColumnVector3 dv = propagate->GetPQR() * shift;
    if (impulseBodyNs && mb->GetMass() > 0.0)
        for (unsigned k = 1; k <= 3; ++k) dv(k) += impulseBodyNs[k - 1] * kLbfSPerNs / mb->GetMass();
    // SetUVW reconstructs authoritative inertial velocity even for +0.
    // Preserve its integrated bits unless this axis actually changes.
    for (unsigned k = 1; k <= 3; ++k)
        if (dv(k)!=0.0) propagate->SetUVW(k, propagate->GetUVW(static_cast<int>(k)) + dv(k));
    return true;
}

// Aircraft files may declare their own <output> (CSV/socket). The platform
// owns logging and recording, so those are disabled - and, because JSBSim
// opens output files in RunIC() even when disabled, redirected to the null
// device so no stray files appear in the working directory.
void JsbsimModel::silenceOutputs() {
    auto output = fdm_->GetOutput();
    for (unsigned i = 0; !output->GetOutputName(i).empty(); ++i) output->SetOutputName(i, kNullDevice);
    fdm_->DisableOutput();
}

// A generic body-frame force and moment at the CG, defined in memory so that
// effects can push on any stock aircraft without editing its XML (design 9.5).
void JsbsimModel::installExternalReaction() {
    auto leaf = [](const char* name, const char* value) {
        auto* e = new JSBSim::Element(name);
        e->AddData(value);
        return e;
    };
    auto triplet = [&](const char* name, const char* x, const char* y, const char* z) {
        auto* e = new JSBSim::Element(name);
        e->AddChildElement(leaf("x", x));
        e->AddChildElement(leaf("y", y));
        e->AddChildElement(leaf("z", z));
        return e;
    };
    // Elements are reference counted (SGSharedPtr): JSBSim's loader takes and
    // drops references while parsing, so hold the root ourselves.
    JSBSim::Element_ptr reactions = new JSBSim::Element("external_reactions");
    auto* force = new JSBSim::Element("force");
    force->AddAttribute("name", "fsim");
    force->AddAttribute("frame", "BODY");
    auto* location = triplet("location", "0", "0", "0");
    location->AddAttribute("unit", "IN");
    force->AddChildElement(location);
    force->AddChildElement(triplet("direction", "1", "0", "0"));
    reactions->AddChildElement(force);
    auto* moment = new JSBSim::Element("moment");
    moment->AddAttribute("name", "fsim");
    moment->AddAttribute("frame", "BODY");
    moment->AddChildElement(triplet("direction", "1", "0", "0"));
    reactions->AddChildElement(moment);
    // Owned passive-plant reaction is independent of World damage/effects.
    auto* passiveForce=new JSBSim::Element("force");
    passiveForce->AddAttribute("name","fsim_rolleron");passiveForce->AddAttribute("frame","BODY");
    auto* passiveLocation=triplet("location","0","0","0");passiveLocation->AddAttribute("unit","IN");
    passiveForce->AddChildElement(passiveLocation);passiveForce->AddChildElement(triplet("direction","1","0","0"));
    reactions->AddChildElement(passiveForce);
    auto* passiveMoment=new JSBSim::Element("moment");
    passiveMoment->AddAttribute("name","fsim_rolleron");passiveMoment->AddAttribute("frame","BODY");
    passiveMoment->AddChildElement(triplet("direction","1","0","0"));reactions->AddChildElement(passiveMoment);
    try {
        // An aircraft with its own <external_reactions> (f16: pushback, hook) has
        // already tied the summary properties; Load() ties them again and logs an
        // error for each, so untie first (the same object re-ties them).
        auto pm = fdm_->GetPropertyManager();
        for (const char* tied : {"moments/l-external-lbsft", "moments/m-external-lbsft", "moments/n-external-lbsft",
                                 "forces/fbx-external-lbs", "forces/fby-external-lbs", "forces/fbz-external-lbs"})
            if (pm->HasNode(tied)) pm->Untie(tied);
        fdm_->GetExternalReactions()->Load(reactions);
    } catch (const std::exception& e) {
        LOG_WARN("sim") << "external reaction not installed: " << e.what();
    }
    extForceMag_ = property("external_reactions/fsim/magnitude");
    extForceX_ = property("external_reactions/fsim/x");
    extForceY_ = property("external_reactions/fsim/y");
    extForceZ_ = property("external_reactions/fsim/z");
    extMomentMag_ = property("external_reactions/fsim/magnitude-lbsft");
    extMomentL_ = property("external_reactions/fsim/l");
    extMomentM_ = property("external_reactions/fsim/m");
    extMomentN_ = property("external_reactions/fsim/n");
    extLocX_ = property("external_reactions/fsim/location-x-in");
    extLocY_ = property("external_reactions/fsim/location-y-in");
    extLocZ_ = property("external_reactions/fsim/location-z-in");
    cgX_ = property("inertia/cg-x-in");
    cgY_ = property("inertia/cg-y-in");
    cgZ_ = property("inertia/cg-z-in");
    extForceMag_.set(0.0);
    extMomentMag_.set(0.0);
    const char* passiveNames[]={"magnitude","x","y","z","magnitude-lbsft","l","m","n","location-x-in","location-y-in","location-z-in"};
    for(std::size_t k=0;k<passiveReaction_.size();++k)passiveReaction_[k]=property(std::string("external_reactions/fsim_rolleron/")+passiveNames[k]);
    passiveReaction_[0].set(0);passiveReaction_[4].set(0);
}

// Engines running with full mixture from the first step (an airborne start
// with a dead engine is never what a scenario means); the throttle is the
// caller's from the next step on.
void JsbsimModel::startEngines() {
    auto propulsion = fdm_->GetPropulsion();
    if (propulsion->GetNumEngines() == 0) return;
    try {
        propulsion->InitRunning(-1);
    } catch (const std::exception& e) {
        LOG_WARN("sim") << "engine start: " << e.what();
    }
}

void JsbsimModel::setWindNed(double north, double east, double down) {
    if (!loaded_) return;
    fdm_->GetWinds()->SetWindNED(units::metresToFeet(north), units::metresToFeet(east), units::metresToFeet(down));
}

void JsbsimModel::setTurbulence(double intensity, double windSpeed20ftMs) {
    if (!loaded_) return;
    auto winds = fdm_->GetWinds();
    if (intensity <= 0.0) {
        winds->SetTurbType(JSBSim::FGWinds::ttNone);
        return;
    }
    // Milspec (Dryden) turbulence: severity index 0..7 (3 light, 4 moderate, 6 severe).
    winds->SetTurbType(JSBSim::FGWinds::ttMilspec);
    winds->SetProbabilityOfExceedence(std::clamp(static_cast<int>(std::lround(1.0 + intensity * 6.0)), 1, 7));
    winds->SetWindspeed20ft(units::metresToFeet(std::max(windSpeed20ftMs, 1.0)));
}

void JsbsimModel::setAtmosphere(double temperatureSeaLevelK, double pressureSeaLevelPa) {
    if (!loaded_) return;
    auto atmosphere = fdm_->GetAtmosphere();
    atmosphere->SetTemperatureSL(temperatureSeaLevelK, JSBSim::FGAtmosphere::eKelvin);
    atmosphere->SetPressureSL(JSBSim::FGAtmosphere::ePascals, pressureSeaLevelPa);
}

void JsbsimModel::setExternalForceBody(const double forceN[3], const double momentNm[3]) {
    if (!loaded_ || !extForceMag_.valid()) return;
    // At the centre of gravity (structural frame, inches), so a pure force makes no moment.
    extLocX_.set(cgX_.get());
    extLocY_.set(cgY_.get());
    extLocZ_.set(cgZ_.get());
    const double f = std::sqrt(forceN[0] * forceN[0] + forceN[1] * forceN[1] + forceN[2] * forceN[2]);
    if (f > 1e-9) {
        extForceX_.set(forceN[0] / f);
        extForceY_.set(forceN[1] / f);
        extForceZ_.set(forceN[2] / f);
    }
    extForceMag_.set(f * units::kNewtonsToPoundsForce);
    const double m = std::sqrt(momentNm[0] * momentNm[0] + momentNm[1] * momentNm[1] + momentNm[2] * momentNm[2]);
    if (m > 1e-9) {
        extMomentL_.set(momentNm[0] / m);
        extMomentM_.set(momentNm[1] / m);
        extMomentN_.set(momentNm[2] / m);
    }
    constexpr double kNewtonMetresToPoundFeet = units::kNewtonsToPoundsForce * units::kMetresToFeet;
    extMomentMag_.set(m * kNewtonMetresToPoundFeet);
}

void JsbsimModel::seed(std::uint64_t value) {
    fdm_->GetRandomGenerator()->seed(static_cast<unsigned int>(value ^ (value >> 32)));
}

void JsbsimModel::applyInitialConditions(const InitialConditions& ic) {
    // JSBSim's IC setters each start from what was set before them: the
    // latitude re-places the position at the altitude last set, the angles
    // turn the velocity last set. So the conditions start from the IC a new
    // model has, and the terrain's queries from a new callback's (no frame
    // kept from the last query) - from where a reused model's last vehicle
    // left them, the same conditions gave another start in the last bits
    // (design 7.2).
    static_cast<ProviderGroundCallback*>(groundCallback_)->forget();
    auto IC = fdm_->GetIC();
    IC->InitializeIC();
    IC->SetGeodLatitudeDegIC(ic.latitudeDeg); // geodetic; SetLatitudeDegIC would be geocentric
    IC->SetLongitudeDegIC(ic.longitudeDeg);
    IC->SetPsiDegIC(ic.headingDeg);
    IC->SetThetaDegIC(ic.pitchDeg);
    IC->SetPhiDegIC(ic.rollDeg);
    if (std::isfinite(ic.velocityNedMs[0]) && std::isfinite(ic.velocityNedMs[1]) && std::isfinite(ic.velocityNedMs[2])) {
        IC->SetVNorthFpsIC(units::metresToFeet(ic.velocityNedMs[0])); // (after the angles: they turn the velocity last set)
        IC->SetVEastFpsIC(units::metresToFeet(ic.velocityNedMs[1]));
        IC->SetVDownFpsIC(units::metresToFeet(ic.velocityNedMs[2]));
    } else {
        IC->SetVtrueKtsIC(units::metresPerSecondToKnots(ic.airspeedTrueMs));
    }
    if (std::isfinite(ic.bodyRatesRadS[0]) && std::isfinite(ic.bodyRatesRadS[1]) && std::isfinite(ic.bodyRatesRadS[2])) {
        IC->SetPRadpsIC(ic.bodyRatesRadS[0]);
        IC->SetQRadpsIC(ic.bodyRatesRadS[1]);
        IC->SetRRadpsIC(ic.bodyRatesRadS[2]);
    }

    if (ic.onGround) {
        // Start with the CG a gear-height above the provider's terrain; the
        // ground trim after RunIC() then settles the gear onto the local slope.
        // (AGL 0 would bury the gear and launch the aircraft off its springs.)
        const double latRad = units::degreesToRadians(ic.latitudeDeg);
        const double lonRad = units::degreesToRadians(ic.longitudeDeg);
        const double terrainM = ground_->heightAboveEllipsoidM(latRad, lonRad);
        IC->SetTerrainElevationFtIC(units::metresToFeet(terrainM));
        IC->SetAltitudeAGLFtIC(units::metresToFeet(kGroundSpawnCgHeightM));
        // When spawning stationary on a moving surface (e.g. steaming aircraft carrier),
        // initialize the aircraft's NED velocity to match the moving deck underneath it
        // so JSBSim's FGLGear tires begin at zero relative slip rather than skidding aft.
        const bool explicitVel = std::isfinite(ic.velocityNedMs[0]) && std::isfinite(ic.velocityNedMs[1]) &&
                                 std::isfinite(ic.velocityNedMs[2]);
        const bool defaultOrZeroAirspeed = !(ic.airspeedTrueMs > 0.1) || std::abs(ic.airspeedTrueMs - 60.0) < 1e-6;
        if (!explicitVel && defaultOrZeroAirspeed) {
            if (const auto* moving = static_cast<const ProviderGroundCallback*>(groundCallback_)->movingProvider()) {
                MovingGroundSampleV1 mg{};
                if (moving->sampleMovingGroundV1(latRad, lonRad, terrainM + kGroundSpawnCgHeightM, mg) && mg.active) {
                    IC->SetVNorthFpsIC(units::metresToFeet(mg.velocityNedMs[0]));
                    IC->SetVEastFpsIC(units::metresToFeet(mg.velocityNedMs[1]));
                    IC->SetVDownFpsIC(units::metresToFeet(mg.velocityNedMs[2]));
                }
            }
        }
    } else {
        IC->SetAltitudeASLFtIC(units::metresToFeet(ic.altitudeMslM));
        // flying: its gear up, where its command puts it (a load's model has it down, and it took 5 s to come up - with its
        // drag, the first seconds of every start in the air: docs/architecture/modules/simulation/flight-autonomy.md, 4.62)
        auto pm = fdm_->GetPropertyManager();
        for (const char* path : {"gear/gear-cmd-norm", "gear/gear-pos-norm"})
            if (auto* n = pm->GetNode(path)) n->setDoubleValue(0.0);
    }
    if (std::isfinite(ic.fuelFraction)) {
        // its fuel tanks each that full (a load's and a reset's own are its design's: FGTank::ResetToIC)
        const double fraction = std::clamp(ic.fuelFraction, 0.0, 1.0);
        const auto& propulsion = fdm_->GetPropulsion();
        for (unsigned i = 0; i < propulsion->GetNumTanks(); ++i) {
            const auto tank = propulsion->GetTank(i);
            if (tank->GetType() == JSBSim::FGTank::ttFUEL) tank->SetContents(fraction * tank->GetCapacity());
        }
    }
}

void JsbsimModel::settleOnGround(const InitialConditions& ic) {
    if (!ic.onGround) return;
    // JSBSim's ground trim: adjusts altitude, pitch and roll until the gear
    // forces balance the weight on the terrain under each wheel.
    try {
        fdm_->DoTrim(JSBSim::tGround);
    } catch (const std::exception& e) {
        LOG_WARN("sim") << "ground trim failed (" << e.what() << "); the vehicle will settle dynamically";
    }
}

void JsbsimModel::cacheCommandNodes() {
    auto pm = fdm_->GetPropertyManager();
    auto node = [&](const char* path) { return PropertyHandle(pm->GetNode(path, true)); };

    aileronCmd_ = node("fcs/aileron-cmd-norm");
    elevatorCmd_ = node("fcs/elevator-cmd-norm");
    rudderCmd_ = node("fcs/rudder-cmd-norm");
    flapCmd_ = node("fcs/flap-cmd-norm");
    gearCmd_ = node("gear/gear-cmd-norm");
    leftBrakeCmd_ = node("fcs/left-brake-cmd-norm");
    rightBrakeCmd_ = node("fcs/right-brake-cmd-norm");
    speedbrakeCmd_ = node("fcs/speedbrake-cmd-norm");
    pitchTrimCmd_ = node("fcs/pitch-trim-cmd-norm");

    // read-only: an aircraft whose FCS has no leading-edge flaps reports none
    lefPosDeg_ = PropertyHandle(pm->GetNode("fcs/lef-pos-deg", false));
    // likewise a battery: one without it has none
    batteryCharge_ = PropertyHandle(pm->GetNode("fsim/battery/charge-j", false));
    batteryCapacity_ = PropertyHandle(pm->GetNode("fsim/battery/capacity-j", false));
    batteryPower_ = PropertyHandle(pm->GetNode("fsim/battery/power-w", false));

    throttleCmd_.clear();
    const auto engines = std::min<std::size_t>(fdm_->GetPropulsion()->GetNumEngines(), ControlInputs::kMaxEngines);
    for (std::size_t i = 0; i < engines; ++i) {
        throttleCmd_.push_back(PropertyHandle(pm->GetNode("fcs/throttle-cmd-norm", static_cast<int>(i), true)));
    }
    rotorRpm_.clear();
    for (std::size_t i = 0; i < std::min<std::size_t>(engines, VehicleState::kMaxEngines); ++i) {
        const auto thruster = fdm_->GetPropulsion()->GetEngine(static_cast<unsigned>(i))->GetThruster();
        const bool ownSpeed = thruster && thruster->GetType() != JSBSim::FGThruster::ttDirect;
        rotorRpm_.push_back(ownSpeed ? PropertyHandle() : PropertyHandle(pm->GetNode("propulsion/engine[" + std::to_string(i) + "]/rotor-rpm", false)));
    }
}

void JsbsimModel::bindPassivePlantV1() {
    auto pm=fdm_->GetPropertyManager();
    const auto read=[&](const std::string& path) {
        const auto* node=pm->GetNode(path,false);
        if(!node||!std::isfinite(node->getDoubleValue()))throw std::runtime_error("missing/nonfinite native plant metadata: "+path);
        return node->getDoubleValue();
    };
    const auto integer=[&](const std::string& path,double maximum) {
        const double value=read(path);
        if(value<0||value>maximum||value!=std::floor(value))throw std::runtime_error("invalid native plant integer: "+path);
        return value;
    };
    const auto inlet=pm->GetNode("fsim/ducted-inlet-v2/version",false);
    if(inlet&&inlet->getDoubleValue()!=0) {
        const double version=read("fsim/ducted-inlet-v2/version");
        const double residence=read("fsim/ducted-inlet-v2/residence-s");
        const double maximum=read("fsim/ducted-inlet-v2/maximum-native-substep-s");
        if(version!=2||residence<=0||!std::isfinite(2*residence)||maximum!=2*residence||
           !std::isfinite(fdm_->GetDeltaT())||fdm_->GetDeltaT()<=0||fdm_->GetDeltaT()>maximum)
            throw std::runtime_error("invalid finite inlet residence/native-substep admission");
    }
    const auto version=pm->GetNode("fsim/passive-rolleron-v1/version",false);
    if(!version||version->getDoubleValue()==0)return;
    if(read("fsim/passive-rolleron-v1/version")!=1)throw std::runtime_error("unsupported passive rolleron version");
    const auto count=static_cast<std::size_t>(integer("fsim/passive-rolleron-v1/count",32));
    if(!count||read("fsim/passive-rolleron-v1/relative-input-uncertainty")<=0)
        throw std::runtime_error("invalid passive rolleron count/uncertainty");
    std::vector<RolleronConfigV1> configs;configs.reserve(count);passiveRolleronOutputs_.reserve(count);
    for(std::size_t k=0;k<count;++k) {
        const auto prefix="fsim/passive-rolleron-v1/fin-"+std::to_string(k)+"/";
        const auto number=[&](const char* name){return read(prefix+name);};
        RolleronConfigV1 c;
        c.finId=static_cast<std::uint32_t>(integer(prefix+"fin-id",4294967295.));
        c.finIndex=static_cast<std::size_t>(integer(prefix+"fin-index",31));
        c.nativeDeflectionSign=number("native-deflection-sign");
        c.centreFromOriginBodyM={number("centre-from-origin-body-m-x"),number("centre-from-origin-body-m-y"),number("centre-from-origin-body-m-z")};
        c.hingeAxisBody={number("hinge-axis-body-x"),number("hinge-axis-body-y"),number("hinge-axis-body-z")};
        c.wheelRadiusM=number("wheel-radius-m");c.captureAreaM2=number("capture-area-m2");
        c.wheelInertiaKgM2=number("wheel-inertia-kg-m2");c.wheelDriveCoefficient=number("wheel-drive-coefficient");
        c.freeSpinRatio=number("free-spin-ratio");c.wheelDragCoefficient=number("wheel-drag-coefficient");
        c.bearingDampingNms=number("bearing-damping-nms");c.hingeInertiaKgM2=number("hinge-inertia-kg-m2");
        c.hingeStiffnessNmRad=number("hinge-stiffness-nm-rad");c.hingeDampingNmsRad=number("hinge-damping-nms-rad");
        c.hingeAerodynamicStiffnessM3=number("hinge-aerodynamic-stiffness-m3");c.limitRad=number("limit-rad");c.rateRadS=number("rate-rad-s");
        const auto generic="fsim/missile-control/fin-"+std::to_string(c.finIndex)+"-";
        if(read(generic+"id")!=c.finId||read(generic+"actuation-kind-v1")!=2||
           read(generic+"min-rad")!=-c.limitRad||read(generic+"max-rad")!=c.limitRad||read(generic+"rate-rad_s")!=c.rateRadS)
            throw std::runtime_error("passive rolleron metadata disagrees with its actual fin identity/bounds");
        const auto angle=pm->GetNode(prefix+"angle-rad",false);
        if(!angle||!pm->GetNode("fcs/fin-"+std::to_string(c.finIndex)+"-delta-rad",false))
            throw std::runtime_error("passive rolleron lacks its actual native aerodynamic fin property");
        passiveRolleronOutputs_.push_back({PropertyHandle(angle),PropertyHandle(pm->GetNode(prefix+"wheel-rad-s",true)),
            PropertyHandle(pm->GetNode(prefix+"rate-rad-s",true))});
        configs.push_back(c);
    }
    passiveRolleron_=std::make_unique<PassiveRolleronV1>(std::move(configs));
}

bool JsbsimModel::nativeThermalSnapshotV1(NativeThermalSnapshotV1& out) const noexcept {
    out={};if(!loaded_)return false;
    const double ambient=fdm_->GetAtmosphere()->GetTemperature()*5./9.;
    if(std::isfinite(ambient)&&ambient>0){out.ambientAvailable=true;out.ambientTemperatureK=ambient;}
    const auto propulsion=fdm_->GetPropulsion();
    if(propulsion->GetNumEngines()>out.engineGasTemperatureK.size())return false;
    out.engineCount=static_cast<unsigned>(propulsion->GetNumEngines());
    for(unsigned k=0;k<out.engineCount;++k) {
        const auto engine=propulsion->GetEngine(k);double temperature=0;
        auto kind=NativeGasTemperatureKindV1::Unavailable;
        if(const auto* turbine=dynamic_cast<const JSBSim::FGTurbine*>(engine.get())) {
            temperature=turbine->GetEGT()+273.15;kind=NativeGasTemperatureKindV1::ExhaustGas;
        } else if(const auto* piston=dynamic_cast<const JSBSim::FGPiston*>(engine.get())) {
            // FGPiston::GetEGT is reset-only in the maintained native plant.
            // Its bound egt-degF getter follows the actual live exhaust state.
            temperature=(piston->getExhaustGasTemp_degF()-32.)*(5./9.)+273.15;kind=NativeGasTemperatureKindV1::ExhaustGas;
        } else if(const auto* turboprop=dynamic_cast<const JSBSim::FGTurboProp*>(engine.get())) {
            temperature=turboprop->GetITT()+273.15;kind=NativeGasTemperatureKindV1::InterTurbine;
        }
        if(kind!=NativeGasTemperatureKindV1::Unavailable&&std::isfinite(temperature)&&temperature>0) {
            out.engineGasTemperatureK[k]=temperature;out.engineGasTemperatureKind[k]=kind;
        }
    }
    return true;
}

bool JsbsimModel::advancePassivePlantV1() {
    if(!passiveRolleron_)return true;
    const auto velocity=fdm_->GetAuxiliary()->GetAeroUVW();const auto omega=fdm_->GetPropagate()->GetPQRi();
    double cg[3];if(!cgFromOriginBodyM(cg))return false;
    RolleronInputV1 input;input.dtS=fdm_->GetDeltaT();input.densityKgM3=fdm_->GetAtmosphere()->GetDensity()*515.3788183931961;
    input.airVelocityBodyMs={velocity(1)*.3048,velocity(2)*.3048,velocity(3)*.3048};
    input.angularRateInertialBodyRadS={omega(1),omega(2),omega(3)};input.cgFromOriginBodyM={cg[0],cg[1],cg[2]};
    const auto result=passiveRolleron_->advance(input);
    if(!result.valid||result.fins.size()!=passiveRolleronOutputs_.size())return false;
    for(std::size_t k=0;k<result.fins.size();++k) {
        passiveRolleronOutputs_[k][0].set(result.fins[k].angleRad);
        passiveRolleronOutputs_[k][1].set(result.fins[k].wheelRadS);
        passiveRolleronOutputs_[k][2].set(result.fins[k].rateRadS);
    }
    const auto force=result.forceBodyN,torque=result.torqueBodyNm;
    const double f=std::hypot(force.x,force.y,force.z),m=std::hypot(torque.x,torque.y,torque.z);
    for(std::size_t k=0;k<3;++k)passiveReaction_[k+8].set(fdm_->GetMassBalance()->GetXYZcg(static_cast<int>(k+1)));
    if(f>0){passiveReaction_[1].set(force.x/f);passiveReaction_[2].set(force.y/f);passiveReaction_[3].set(force.z/f);}
    if(m>0){passiveReaction_[5].set(torque.x/m);passiveReaction_[6].set(torque.y/m);passiveReaction_[7].set(torque.z/m);}
    passiveReaction_[0].set(f*units::kNewtonsToPoundsForce);
    passiveReaction_[4].set(m*units::kNewtonsToPoundsForce*units::kMetresToFeet);
    return true;
}

void JsbsimModel::step(const ControlInputs& in) {
    stepObservedV1(in, NativeStepObserverV1{});
}

void JsbsimModel::stepObservedV1(const ControlInputs& in, NativeStepObserverV1 directObserver) {
    const bool hasPrimed = preStepStatePrimed_;
    preStepStatePrimed_ = false;
    if (!loaded_ || diverged_ || crashed_) return;

    // Preserve TerrainStrikeSourceV1's fixed-tick incoming observation and
    // mass. Numerical substeps must not move that established boundary or
    // replace it with a dissipative contact state. A contact gap invisible
    // at fixed-tick boundaries also cannot rewrite the legacy history.
    // TerrainContactSourceV1 independently records the exact substep below.
    if (!structuralContact_) {
        if (hasPrimed) {
            structuralIncoming_ = primedPreStepState_;
            structuralIncomingMassKg_ = fdm_->GetMassBalance()->GetWeight() * 0.45359237;
        } else {
            const bool farFromTerrain = hasPrevPos_ && !prevOnGround_ && dt_ <= 0.02 &&
                static_cast<const ProviderGroundCallback*>(groundCallback_)->deepestFt() > 1500.0 &&
                fdm_->GetPropagate()->GetDistanceAGL() > 1650.0;
            if (!farFromTerrain) {
                state(structuralIncoming_);
                structuralIncomingMassKg_ = fdm_->GetMassBalance()->GetWeight() * 0.45359237;
            }
        }
    }

    aileronCmd_.set(in.aileron);
    elevatorCmd_.set(in.elevator);
    rudderCmd_.set(in.rudder);
    flapCmd_.set(in.flaps);
    gearCmd_.set(in.gearDown);
    leftBrakeCmd_.set(in.brakeLeft);
    rightBrakeCmd_.set(in.brakeRight);
    for (std::size_t i = 0; i < throttleCmd_.size(); ++i) throttleCmd_[i].set(in.throttle[i]);

    // Hold the SDK input for the complete fixed outer tick. The generated
    // internal step is constant for the model, including reset and coast.
    const int substeps = std::max(1, static_cast<int>(std::llround(dt_ / fdm_->GetDeltaT())));
    contactLoad_ = {};
    const bool hasDirect = directObserver.model == this && directObserver.observe != nullptr;
    const auto tlsObserver = nativeStepObserverV1;
    const bool hasTls = tlsObserver.model == this && tlsObserver.observe != nullptr &&
                        (!hasDirect || tlsObserver.context != directObserver.context ||
                         tlsObserver.observe != directObserver.observe);
    const bool eagerAero = (hasDirect && !directObserver.allowLazyAeroPreFunctions) ||
                           (hasTls && !tlsObserver.allowLazyAeroPreFunctions);
    struct LazyAeroGuard {
        ~LazyAeroGuard() { JSBSim::FsimSetLazyAeroPreFunctions(false); }
    } lazyGuard;
    for (int substep = 0; substep < substeps; ++substep) {
        const bool wasContact=structuralContact_;
        if(!advancePassivePlantV1()) {
            diverged_=true;
            LOG_ERROR("sim") << "invalid native passive-plant state at step " << stepCount_;
            return;
        }
        if (substep == 0 && !hasPrevPos_) {
            const auto prop0 = fdm_->GetPropagate();
            prevLatRad_ = prop0->GetGeodLatitudeRad();
            prevLonRad_ = prop0->GetLongitude();
            prevAltMslM_ = units::feetToMetres(prop0->GetGeodeticAltitude());
            prevOnGround_ = fdm_->GetGroundReactions()->GetWOW();
            hasPrevPos_ = std::isfinite(prevLatRad_) && std::isfinite(prevLonRad_) && std::isfinite(prevAltMslM_);
        }
        // On internal substeps (0 .. substeps-2) when no step observer inspects
        // aerodynamics PreFunctions mid-tick, evaluate aerodynamics PreFunctions
        // lazily on first read. Every force/moment dependency is still computed
        // bit-exact, while unused control/operating-point lookup tables run only
        // on the final substep before returning to World.
        JSBSim::FsimSetLazyAeroPreFunctions(substep + 1 < substeps && !eagerAero);
        fdm_->Run();
        if (hasDirect)
            directObserver.observe(directObserver.context, static_cast<unsigned>(substep + 1), static_cast<unsigned>(substeps));
        if (hasTls)
            tlsObserver.observe(tlsObserver.context, static_cast<unsigned>(substep + 1), static_cast<unsigned>(substeps));
        if (substep == 0) ++stepCount_;
        const auto ground = fdm_->GetGroundReactions();
        const int numGears = ground->GetNumGearUnits();
        structuralContact_ = false;
        if (numGears > 0 &&
            static_cast<const ProviderGroundCallback*>(groundCallback_)->deepestFt() <= 10.0) {
            bool velLoaded = false;
            double vDown = 0.0, tangSpd = 0.0;
            for (int k = 0; k < numGears; ++k) {
                const auto contact = ground->GetGearUnit(k);
                const double compM = units::feetToMetres(contact->GetCompLen());
                if (!(compM > 0.0)) continue;
                if (!velLoaded) {
                    const auto prop = fdm_->GetPropagate();
                    const double vNorth = units::feetToMetres(prop->GetVel(1));
                    const double vEast = units::feetToMetres(prop->GetVel(2));
                    vDown = units::feetToMetres(prop->GetVel(3));
                    tangSpd = std::hypot(vNorth, vEast);
                    velLoaded = true;
                }
                if (!contact->IsBogey()) {
                    structuralContact_ = true;
                    contactLoad_.structuralContact = true;
                    contactLoad_.maxBellyDepthM = std::max(contactLoad_.maxBellyDepthM, compM);
                    contactLoad_.tangentSpeedMs = std::max(contactLoad_.tangentSpeedMs, tangSpd);
                } else if (vDown > 0.0) {
                    contactLoad_.maxGearSinkMs = std::max(contactLoad_.maxGearSinkMs, vDown);
                    contactLoad_.tangentSpeedMs = std::max(contactLoad_.tangentSpeedMs, tangSpd);
                    if (vDown > 6.5) contactLoad_.gearOverload = true;
                }
            }
        }
        if(structuralContact_ && !wasContact && !structuralObservedValid_) {
            state(structuralObserved_.state);
            structuralObserved_.outerStep=stepCount_;
            structuralObserved_.substep=static_cast<unsigned>(substep+1);
            structuralObserved_.substeps=static_cast<unsigned>(substeps);
            structuralObservedValid_=cgFromOriginBodyM(structuralObserved_.cgFromOriginBodyM);
        }
        if (checkDivergence(substep + 1 == substeps)) {
            // Skip redundant swept DEM queries on internal substeps when safely > 900 m AGL
            // (even a Mach 5 missile covers < 15 m per substep); final substep always updates history.
            if (substep + 1 == substeps ||
                static_cast<const ProviderGroundCallback*>(groundCallback_)->deepestFt() <= 3000.0) {
                checkTerrainStrike();
            }
        }
        if (crashed_ || diverged_) break;
    }
    updateGroundSurfaceFilter(dt_);
}

double JsbsimModel::groundRelSpeedMs() const noexcept {
    if (!loaded_ || !fdm_) return 0.0;
    const auto prop = fdm_->GetPropagate();
    const auto ned = prop->GetTb2l() * prop->GetUVW();
    double vN = units::feetToMetres(ned(1));
    double vE = units::feetToMetres(ned(2));
    if (groundCallback_) {
        const auto* cb = static_cast<const ProviderGroundCallback*>(groundCallback_);
        if (const auto* moving = cb->movingProvider()) {
            MovingGroundSampleV1 mg{};
            const double latRad = prop->GetGeodLatitudeRad();
            const double lonRad = prop->GetLongitude();
            const double altMslM = units::feetToMetres(prop->GetAltitudeASL());
            if (moving->sampleMovingGroundV1(latRad, lonRad, altMslM, mg) && mg.active) {
                vN -= mg.velocityNedMs[0];
                vE -= mg.velocityNedMs[1];
            }
        }
    }
    return std::hypot(vN, vE);
}

void JsbsimModel::updateGroundSurfaceFilter(double dt) noexcept {
    if (!loaded_ || !fdm_) return;
    const auto fcs = fdm_->GetFCS();
    const bool onGnd = fdm_->GetGroundReactions()->GetWOW();
    const double rawDa = fcs->GetDaLPos(JSBSim::ofRad);
    const double rawDe = fcs->GetDePos(JSBSim::ofRad);
    const double rawDr = fcs->GetDrPos(JSBSim::ofRad);
    const double rawLef = lefPosDeg_.valid() ? lefPosDeg_.get() * 3.14159265358979323846 / 180.0 : 0.0;

    // Weight-on-Wheels (WOW) Ground Direct-Link Mode:
    // Full suppression of low-qbar aero rate/AoA feedback jitter below 18 m/s relative surface speed,
    // smoothly handing off back to full aerodynamic FBW between 18..34 m/s during takeoff/rollout.
    double targetMask = 0.0;
    if (onGnd) {
        const double vRel = groundRelSpeedMs();
        const double u = std::clamp((34.0 - vRel) / 16.0, 0.0, 1.0);
        targetMask = u * u * (3.0 - 2.0 * u);
    }

    auto deadband = [](double v, double db) noexcept {
        return std::abs(v) <= db ? 0.0 : v;
    };
    const double cmdDa = deadband(aileronCmd_.valid() ? aileronCmd_.get() : 0.0, 0.03);
    const double cmdDe = deadband(elevatorCmd_.valid() ? elevatorCmd_.get() : 0.0, 0.03);
    const double cmdDr = deadband(rudderCmd_.valid() ? rudderCmd_.get() : 0.0, 0.03);
    // Direct pilot/trim surface target (rad) with zero aero alpha/q/beta wave oscillation
    const double directDa = std::clamp(cmdDa * 0.35, -0.40, 0.40);
    const double directDe = std::clamp(cmdDe * 0.35, -0.40, 0.40);
    const double directDr = std::clamp(cmdDr * 0.40, -0.45, 0.45);
    const double directLef = 0.0;

    const double tgtDa = rawDa * (1.0 - targetMask) + directDa * targetMask;
    const double tgtDe = rawDe * (1.0 - targetMask) + directDe * targetMask;
    const double tgtDr = rawDr * (1.0 - targetMask) + directDr * targetMask;
    const double tgtLef = rawLef * (1.0 - targetMask) + directLef * targetMask;

    if (!gndSurfInit_ || !(dt > 0.0)) {
        gndMask_ = targetMask;
        gndAileronRad_ = tgtDa;
        gndElevatorRad_ = tgtDe;
        gndRudderRad_ = tgtDr;
        gndLefRad_ = tgtLef;
        gndSurfInit_ = true;
        return;
    }
    // Smooth hydraulic actuator lag (tau = 0.10 s) prevents abrupt jumps on WOW transition
    const double alphaMask = 1.0 - std::exp(-dt / 0.14);
    const double alphaSurf = 1.0 - std::exp(-dt / 0.10);
    gndMask_ += alphaMask * (targetMask - gndMask_);
    gndAileronRad_ += alphaSurf * (tgtDa - gndAileronRad_);
    gndElevatorRad_ += alphaSurf * (tgtDe - gndElevatorRad_);
    gndRudderRad_ += alphaSurf * (tgtDr - gndRudderRad_);
    gndLefRad_ += alphaSurf * (tgtLef - gndLefRad_);
}

bool JsbsimModel::terrainStrikeSnapshotV1(TerrainStrikeSnapshotV1& incoming) const noexcept {
    if (!crashed_ || !structuralContact_) return false;
    incoming.state = structuralIncoming_;
    incoming.massKg = structuralIncomingMassKg_;
    return true;
}

void JsbsimModel::checkTerrainStrike() {
    // Struck the terrain: a point of it - its CG, a wheel, a wingtip, its nose - more than kStrikeDepthM into the ground
    // under it, deeper than any gear's or structure's give. JSBSim's ground pushes up only, under each point: flown into
    // a hillside the C172 went 330 m into the rock and flew on inside it, the F-16C through the ridge and out of its far
    // side. Stopped where it struck instead, lifted back onto the surface by that depth, its activities ended, until it
    // is reset (docs/architecture/modules/simulation/flight-autonomy.md, 4.68)
    const auto* ground = static_cast<const ProviderGroundCallback*>(groundCallback_);
    const double staticDepthM = -units::feetToMetres(ground->deepestStaticFt());
    const double movingDepthM = -units::feetToMetres(ground->deepestMovingFt());
    if (staticDepthM > kStrikeDepthM || movingDepthM > kMovingDeckStrikeDepthM) {
        const double depthM = (staticDepthM > kStrikeDepthM) ? staticDepthM : movingDepthM;
        structuralContact_ = true;
        const double speed = stopOnTerrain(depthM);
        LOG_WARN("sim") << "vehicle struck the terrain at step " << stepCount_ << ": " << depthM << " m into it at lat "
                        << crashState_.latitudeRad / units::kDegreesToRadians << " lon " << crashState_.longitudeRad / units::kDegreesToRadians
                        << ", " << speed << " m/s; stopped there";
        return;
    }

    // Continuous swept-segment DEM terrain intersection check:
    // High-speed aircraft can tunnel across sharp mountain ridges or terrain cells between
    // discrete JSBSim gear/structure contact queries. Sample 4 points along (prev -> cur)
    // against authoritative pointHeightAboveEllipsoidM (including Terrarium DEM / carrier decks).
    const auto prop = fdm_->GetPropagate();
    const double curLat = prop->GetGeodLatitudeRad();
    const double curLon = prop->GetLongitude();
    const double curAlt = units::feetToMetres(prop->GetGeodeticAltitude());
    const double curAgl = units::feetToMetres(prop->GetDistanceAGL());
    const bool curWow = fdm_->GetGroundReactions()->GetWOW();
    if (std::isfinite(curLat) && std::isfinite(curLon) && std::isfinite(curAlt)) {
        // Earth's highest summit is 8,849 m; skip redundant swept DEM lookups for
        // high-altitude flights/missiles and when safely > 300 m above local terrain
        // (JSBSim's GetDistanceAGL already queried the DEM at curLat/curLon).
        const double estGround = std::isfinite(curAgl) ? (curAlt - curAgl) : 0.0;
        const bool nearTerrain = std::min(prevAltMslM_, curAlt) <= 9000.0 &&
                                 (!std::isfinite(curAgl) || curAgl < 300.0 || (prevAltMslM_ - estGround) < 300.0);
        if (hasPrevPos_ && nearTerrain) {
            const double vN = units::feetToMetres(prop->GetVel(1));
            const double vE = units::feetToMetres(prop->GetVel(2));
            const double vD = units::feetToMetres(prop->GetVel(3));
            const double speedMs = std::hypot(std::hypot(vN, vE), vD);
            const bool airborneFast = (!prevOnGround_ && !curWow && speedMs > 15.0) || (vD > 12.0 && speedMs > 20.0);
            constexpr int kSweepSamples = 4;
            for (int si = 1; si <= kSweepSamples; ++si) {
                const double u = static_cast<double>(si) / static_cast<double>(kSweepSamples);
                const double sLat = prevLatRad_ + u * (curLat - prevLatRad_);
                const double sLon = prevLonRad_ + u * (curLon - prevLonRad_);
                const double sAlt = prevAltMslM_ + u * (curAlt - prevAltMslM_);
                bool onMovingDeck = false;
                const double terrainH = ground->terrainHeightAtM(sLat, sLon, sAlt, &onMovingDeck);
                // Moving carrier decks (including curved STOBAR ski-jumps and heaving pitch/roll)
                // are handled authoritatively by JSBSim FGLGear + CarrierOps; never freeze an
                // aircraft into static world ECEF via terrain sweep while over a carrier deck.
                if (onMovingDeck || !std::isfinite(terrainH)) continue;
                const double penM = terrainH - sAlt;
                // Trigger on deep penetration (> kStrikeDepthM) for any vehicle, or on direct
                // hillside/ridge strike (CG >= 0.25 m inside solid terrain) for airborne fast craft.
                if (penM > kStrikeDepthM || (airborneFast && penM > 0.25)) {
                    structuralContact_ = true;
                    state(crashState_);
                    crashState_.latitudeRad = sLat;
                    crashState_.longitudeRad = sLon;
                    crashState_.altitudeMslM = terrainH;
                    crashState_.altitudeAglM = 0.0;
                    // Recompute WGS-84 ECEF impact point on terrain surface
                    constexpr double kA = 6378137.0;
                    constexpr double kF = 1.0 / 298.257223563;
                    constexpr double kE2 = kF * (2.0 - kF);
                    const double sL = std::sin(sLat), cL = std::cos(sLat);
                    const double sO = std::sin(sLon), cO = std::cos(sLon);
                    const double N = kA / std::sqrt(1.0 - kE2 * sL * sL);
                    crashState_.positionEcef[0] = (N + terrainH) * cL * cO;
                    crashState_.positionEcef[1] = (N + terrainH) * cL * sO;
                    crashState_.positionEcef[2] = (N * (1.0 - kE2) + terrainH) * sL;
                    for (int i = 0; i < 3; ++i) {
                        crashState_.velocityBodyMs[i] = 0.0;
                        crashState_.velocityNedMs[i] = 0.0;
                        crashState_.angularRateBodyRadS[i] = 0.0;
                        crashState_.accelerationBodyMs2[i] = 0.0;
                    }
                    crashState_.airspeedTrueMs = crashState_.airspeedCalibratedMs = crashState_.mach = 0.0;
                    crashState_.alphaRad = crashState_.betaRad = 0.0;
                    crashState_.loadFactor = 1.0;
                    for (double& t : crashState_.thrustN) t = 0.0;
                    crashState_.onGround = crashState_.crashed = true;
                    crashed_ = true;
                    LOG_WARN("sim") << "vehicle swept-struck terrain at step " << stepCount_
                                    << " (pen=" << penM << " m, terrain=" << terrainH << " m) at lat "
                                    << sLat / units::kDegreesToRadians << " lon "
                                    << sLon / units::kDegreesToRadians << ", " << speedMs << " m/s; stopped there";
                    return;
                }
            }
        }
        prevLatRad_ = curLat;
        prevLonRad_ = curLon;
        prevAltMslM_ = curAlt;
        prevOnGround_ = curWow;
        hasPrevPos_ = true;
    }
}

void JsbsimModel::checkSpawnInTerrain(const InitialConditions& ic) {
    // Started in the air inside the terrain - its CG under the ground beneath it: struck it where it starts, stood on
    // its surface a gear's height up (as a start on the ground begins: kGroundSpawnCgHeightM). Flown from there, its
    // gear's springs launched it from 900 m down and its state blew up in its first step (4.68)
    if (ic.onGround || !loaded_) return;
    VehicleState s;
    state(s);
    const double depthM = -s.altitudeAglM;
    if (!(depthM > kStrikeDepthM)) return;
    stopOnTerrain(depthM + kGroundSpawnCgHeightM);
    LOG_WARN("sim") << "vehicle started " << depthM << " m inside the terrain at lat " << ic.latitudeDeg << " lon " << ic.longitudeDeg
                    << " (altitude " << ic.altitudeMslM << " m, the ground " << ic.altitudeMslM + depthM << " m); stopped on its surface";
}

double JsbsimModel::stopOnTerrain(double liftM) {
    state(crashState_);
    const double speed = std::sqrt(crashState_.velocityNedMs[0] * crashState_.velocityNedMs[0] +
                                   crashState_.velocityNedMs[1] * crashState_.velocityNedMs[1] +
                                   crashState_.velocityNedMs[2] * crashState_.velocityNedMs[2]);
    // Clamp the stopped vehicle onto authoritative terrain elevation (preserving realistic contact-point
    // CG offset up to 25 m) so an anomalous depth can never teleport a crashed vehicle into space.
    const auto* ground = static_cast<const ProviderGroundCallback*>(groundCallback_);
    double terrainH = std::numeric_limits<double>::quiet_NaN();
    if (ground && std::isfinite(crashState_.latitudeRad) && std::isfinite(crashState_.longitudeRad)) {
        terrainH = ground->terrainHeightAtM(crashState_.latitudeRad, crashState_.longitudeRad, crashState_.altitudeMslM);
    }
    if (std::isfinite(terrainH) && std::isfinite(crashState_.latitudeRad) && std::isfinite(crashState_.longitudeRad)) {
        const double desiredAltM = std::isfinite(liftM) ? (crashState_.altitudeMslM + liftM) : terrainH;
        const double targetAltM = std::clamp(desiredAltM, terrainH, terrainH + 25.0);
        constexpr double kA = 6378137.0;
        constexpr double kF = 1.0 / 298.257223563;
        constexpr double kE2 = kF * (2.0 - kF);
        const double sL = std::sin(crashState_.latitudeRad), cL = std::cos(crashState_.latitudeRad);
        const double sO = std::sin(crashState_.longitudeRad), cO = std::cos(crashState_.longitudeRad);
        const double N = kA / std::sqrt(1.0 - kE2 * sL * sL);
        crashState_.positionEcef[0] = (N + targetAltM) * cL * cO;
        crashState_.positionEcef[1] = (N + targetAltM) * cL * sO;
        crashState_.positionEcef[2] = (N * (1.0 - kE2) + targetAltM) * sL;
        crashState_.altitudeMslM = targetAltM;
        crashState_.altitudeAglM = targetAltM - terrainH;
    } else {
        const double safeLiftM = std::clamp(std::isfinite(liftM) ? liftM : 0.0, 0.0, 25.0);
        const double cl = std::cos(crashState_.latitudeRad);
        const double up[3] = {cl * std::cos(crashState_.longitudeRad), cl * std::sin(crashState_.longitudeRad), std::sin(crashState_.latitudeRad)};
        for (int i = 0; i < 3; ++i) crashState_.positionEcef[i] += up[i] * safeLiftM;
        crashState_.altitudeMslM += safeLiftM;
        crashState_.altitudeAglM += safeLiftM;
    }
    for (int i = 0; i < 3; ++i) {
        crashState_.velocityBodyMs[i] = crashState_.velocityNedMs[i] = crashState_.angularRateBodyRadS[i] = 0.0;
        crashState_.accelerationBodyMs2[i] = 0.0;
    }
    crashState_.airspeedTrueMs = crashState_.airspeedCalibratedMs = crashState_.mach = 0.0;
    crashState_.alphaRad = crashState_.betaRad = 0.0;
    crashState_.loadFactor = 1.0;
    for (double& t : crashState_.thrustN) t = 0.0;
    crashState_.onGround = crashState_.crashed = true;
    crashed_ = true;
    return speed;
}

void JsbsimModel::setEffectors(const EffectorInputs& e) {
    if (!loaded_) return;
    if (!std::isnan(e.speedbrake)) speedbrakeCmd_.set(e.speedbrake);
    if (!std::isnan(e.pitchTrim)) pitchTrimCmd_.set(e.pitchTrim);
}

bool JsbsimModel::checkDivergence(bool updateLastGood) {
    // A NaN anywhere in position/velocity poisons everything downstream;
    // mark the vehicle so the environment terminates and resets it (design 13).
    const auto prop = fdm_->GetPropagate();
    const auto& loc = prop->GetLocation();
    const auto& uvw = prop->GetUVW();
    const double altM = units::feetToMetres(prop->GetAltitudeASL());
    const double speedMs = units::feetToMetres(uvw.Magnitude());
    // Non-finite, or physically impossible for an aircraft: catches the onset of
    // a numerical blow-up a few steps in instead of after the values overflow.
    const bool ok = finite(loc(1)) && finite(loc(2)) && finite(loc(3)) && finite(uvw(1)) && finite(uvw(2)) &&
                    finite(uvw(3)) && finite(altM) && speedMs < 5000.0 && altM > -1000.0 && altM < 200000.0;
    if (!ok && !diverged_) {
        diverged_ = true;
        LOG_WARN("sim") << "vehicle diverged (non-finite state) at step " << stepCount_ << "; last good state: lat "
                        << lastGood_.latDeg << " lon " << lastGood_.lonDeg << " alt " << lastGood_.altM << " m, agl "
                        << lastGood_.aglM << " m, |v| " << lastGood_.speedMs << " m/s, on ground " << lastGood_.onGround;
    } else if (ok && updateLastGood) {
        // Keep a compact copy of the last finite state for the divergence report.
        lastGood_.latDeg = prop->GetGeodLatitudeDeg();
        lastGood_.lonDeg = prop->GetLongitudeDeg();
        lastGood_.altM = altM;
        lastGood_.aglM = units::feetToMetres(prop->GetDistanceAGL());
        lastGood_.speedMs = speedMs;
        lastGood_.onGround = fdm_->GetGroundReactions()->GetWOW();
    }
    return !diverged_;
}

bool JsbsimModel::readNavigationStateV2(NavigationReadV2& out) const noexcept {
    using namespace units;
    if (crashed_) {
        for (int i = 0; i < 3; ++i) {
            out.positionEcef[i] = crashState_.positionEcef[i];
            out.velocityBodyMs[i] = crashState_.velocityBodyMs[i];
            out.angularRateBodyRadS[i] = crashState_.angularRateBodyRadS[i];
            out.accelerationBodyMs2[i] = crashState_.accelerationBodyMs2[i];
        }
        for (int i = 0; i < 9; ++i) out.rotationBodyToEcef[i] = crashState_.rotationBodyToEcef[i];
        return true;
    }
    if (!loaded_) return false;
    const auto prop = fdm_->GetPropagate();
    const auto accel = fdm_->GetAccelerations();
    const JSBSim::FGLocation& loc = prop->GetLocation();
    const auto& uvw = prop->GetUVW();
    const auto& pqr = prop->GetPQR();
    const auto& uvwDot = accel->GetUVWdot();
    const JSBSim::FGMatrix33& tb2ec = prop->GetTb2ec();
    for (unsigned i = 1; i <= 3; ++i) {
        out.positionEcef[i - 1] = feetToMetres(loc(i));
        out.velocityBodyMs[i - 1] = feetToMetres(uvw(i));
        out.angularRateBodyRadS[i - 1] = pqr(i);
        out.accelerationBodyMs2[i - 1] = feetToMetres(uvwDot(i));
    }
    for (unsigned r = 1; r <= 3; ++r)
        for (unsigned c = 1; c <= 3; ++c) out.rotationBodyToEcef[(r - 1) * 3 + (c - 1)] = tb2ec(r, c);
    return true;
}

void JsbsimModel::state(VehicleState& out) const {
    using namespace units;
    if (crashed_) { // (stopped where it struck)
        out = crashState_;
        return;
    }
    out = VehicleState{};
    out.simTime = fdm_->GetSimTime();
    out.stepCount = stepCount_;
    out.diverged = diverged_;
    if (!loaded_) return;

    const auto prop = fdm_->GetPropagate();
    const auto aux = fdm_->GetAuxiliary();
    const auto fcs = fdm_->GetFCS();
    const auto accel = fdm_->GetAccelerations();
    const auto propulsion = fdm_->GetPropulsion();

    const JSBSim::FGLocation& loc = prop->GetLocation();
    for (int i = 0; i < 3; ++i) out.positionEcef[i] = feetToMetres(loc(static_cast<unsigned>(i + 1)));

    const JSBSim::FGQuaternion q = prop->GetQuaternionECEF(); // ECEF -> body
    for (int i = 0; i < 4; ++i) out.attitudeEcefToBody[i] = q(static_cast<unsigned>(i + 1));

    out.latitudeRad = loc.GetGeodLatitudeRad();
    out.longitudeRad = loc.GetLongitude();
    out.altitudeMslM = feetToMetres(prop->GetAltitudeASL());
    out.altitudeAglM = feetToMetres(prop->GetDistanceAGL());

    const auto& euler = prop->GetEuler();
    const auto& uvw = prop->GetUVW();
    // SetUVW updates authoritative body velocity before the next native step.
    // Derive the same-epoch NED snapshot without using its deferred GetVel cache.
    const auto ned = prop->GetTb2l() * uvw;
    const auto& pqr = prop->GetPQR();
    const auto& uvwDot = accel->GetUVWdot();
    for (unsigned i = 1; i <= 3; ++i) {
        out.eulerRad[i - 1] = euler(i);
        out.velocityBodyMs[i - 1] = feetToMetres(uvw(i));
        out.velocityNedMs[i - 1] = feetToMetres(ned(i));
        out.angularRateBodyRadS[i - 1] = pqr(i);
        out.accelerationBodyMs2[i - 1] = feetToMetres(uvwDot(i));
    }

    out.airspeedTrueMs = feetToMetres(aux->GetVtrueFPS());
    out.airspeedCalibratedMs = knotsToMetresPerSecond(aux->GetVcalibratedKTS());
    out.mach = aux->GetMach();
    out.alphaRad = aux->Getalpha();
    out.betaRad = aux->Getbeta();
    out.loadFactor = aux->GetNlf();

    out.onGround = fdm_->GetGroundReactions()->GetWOW();
    const double relGndSpeedMs = out.onGround ? groundRelSpeedMs() : 0.0;

    const double rawDa = fcs->GetDaLPos(JSBSim::ofRad);
    const double rawDe = fcs->GetDePos(JSBSim::ofRad);
    const double rawDr = fcs->GetDrPos(JSBSim::ofRad);
    const double rawLef = lefPosDeg_.valid() ? lefPosDeg_.get() * 3.14159265358979323846 / 180.0 : 0.0;
    if (gndSurfInit_ && gndMask_ > 1e-4) {
        out.aileronRad = rawDa * (1.0 - gndMask_) + gndAileronRad_ * gndMask_;
        out.elevatorRad = rawDe * (1.0 - gndMask_) + gndElevatorRad_ * gndMask_;
        out.rudderRad = rawDr * (1.0 - gndMask_) + gndRudderRad_ * gndMask_;
        out.leadingEdgeFlapRad = rawLef * (1.0 - gndMask_) + gndLefRad_ * gndMask_;
    } else if (out.onGround && relGndSpeedMs < 18.0) {
        // Initial pre-step spawn on ground/carrier deck: start strictly calm before step 1!
        const double cmdDa = aileronCmd_.valid() ? aileronCmd_.get() : 0.0;
        const double cmdDe = elevatorCmd_.valid() ? elevatorCmd_.get() : 0.0;
        const double cmdDr = rudderCmd_.valid() ? rudderCmd_.get() : 0.0;
        out.aileronRad = std::abs(cmdDa) <= 0.03 ? 0.0 : std::clamp(cmdDa * 0.35, -0.40, 0.40);
        out.elevatorRad = std::abs(cmdDe) <= 0.03 ? 0.0 : std::clamp(cmdDe * 0.35, -0.40, 0.40);
        out.rudderRad = std::abs(cmdDr) <= 0.03 ? 0.0 : std::clamp(cmdDr * 0.40, -0.45, 0.45);
        out.leadingEdgeFlapRad = 0.0;
    } else {
        out.aileronRad = rawDa;
        out.elevatorRad = rawDe;
        out.rudderRad = rawDr;
        out.leadingEdgeFlapRad = rawLef;
    }
    out.flapsRad = fcs->GetDfPos(JSBSim::ofRad);
    out.gearPosition = fcs->GetGearPos();
    out.speedbrakePosition = static_cast<float>(fcs->GetDsbPos(JSBSim::ofNorm)); // (fcs/speedbrake-pos-norm)

    const auto engines = std::min<std::size_t>(propulsion->GetNumEngines(), VehicleState::kMaxEngines);
    out.engineCount = static_cast<int>(engines);
    for (std::size_t i = 0; i < engines; ++i) {
        out.throttlePosition[i] = fcs->GetThrottlePos(static_cast<int>(i));
        const auto engine = propulsion->GetEngine(static_cast<unsigned>(i));
        out.thrustN[i] = units::poundsForceToNewtons(engine->GetThrust());
        out.engineRpm[i] = i < rotorRpm_.size() && rotorRpm_[i].valid() ? rotorRpm_[i].get()
                           : engine->GetThruster()                      ? engine->GetThruster()->GetRPM()
                                                                        : 0.0;
        out.engineN2[i] = out.afterburner[i] = out.nozzlePosition[i] = 0.0;
        if (engine->GetType() == JSBSim::FGEngine::etTurbine) {
            const auto* turbine = static_cast<const JSBSim::FGTurbine*>(engine.get());
            out.engineN2[i] = turbine->GetN2();
            out.nozzlePosition[i] = turbine->GetNozzle();
            // lit: as far as the nozzle has opened with the reheat (a staged
            // one's lit share, cmake/JsbsimPatches.cmake; a throttle-gated
            // one's opening) - what burns, not where the lever is
            if (turbine->GetAugmentation()) out.afterburner[i] = std::min(std::max(turbine->GetNozzle(), 0.0), 1.0);
        }
    }
    // the wheels: each strut's compression, its steering, the wheel's roll
    const bool parkedOnSurface = out.onGround && relGndSpeedMs < 0.35;
    const auto& ground = fdm_->GetGroundReactions();
    out.wheelCount = 0;
    for (int i = 0; i < ground->GetNumGearUnits() && out.wheelCount < VehicleState::kMaxWheels; ++i) {
        const auto unit = ground->GetGearUnit(i);
        if (!unit->IsBogey()) continue;
        const int k = out.wheelCount++;
        out.wheelCompressionM[k] = feetToMetres(unit->GetCompLen());
        out.wheelSteerRad[k] = unit->GetSteerAngleDeg() * 3.14159265358979323846 / 180.0;
        out.wheelSpeedMs[k] = parkedOnSurface ? 0.0 : feetToMetres(unit->GetWheelRollVel());
    }
    for (int k = out.wheelCount; k < VehicleState::kMaxWheels; ++k)
        out.wheelCompressionM[k] = out.wheelSteerRad[k] = out.wheelSpeedMs[k] = 0.0;
    out.fuelKg = propulsion->GetTanksWeight() * 0.45359237; // tank contents, lbs -> kg

    const JSBSim::FGMatrix33& tb2ec = prop->GetTb2ec(); // body -> ECEF
    for (unsigned r = 1; r <= 3; ++r)
        for (unsigned c = 1; c <= 3; ++c) out.rotationBodyToEcef[(r - 1) * 3 + (c - 1)] = tb2ec(r, c);
}

bool JsbsimModel::propulsionExtendedV1(PropulsionExtendedV1& out) const noexcept {
    out = PropulsionExtendedV1{};
    if (!loaded_ || !fdm_) return false;
    const auto& propulsion = fdm_->GetPropulsion();
    const auto& fcs = fdm_->GetFCS();
    const auto engines = std::min<std::size_t>(propulsion->GetNumEngines(), PropulsionExtendedV1::kMaxEngines);
    out.engineCount = static_cast<int>(engines);
    for (std::size_t i = 0; i < engines; ++i) {
        out.throttlePosition[i] = fcs->GetThrottlePos(static_cast<int>(i));
        const auto engine = propulsion->GetEngine(static_cast<unsigned>(i));
        out.thrustN[i] = units::poundsForceToNewtons(engine->GetThrust());
        out.engineRpm[i] = i < rotorRpm_.size() && rotorRpm_[i].valid() ? rotorRpm_[i].get()
                           : engine->GetThruster()                      ? engine->GetThruster()->GetRPM()
                                                                        : 0.0;
        if (engine->GetType() == JSBSim::FGEngine::etTurbine) {
            const auto* turbine = static_cast<const JSBSim::FGTurbine*>(engine.get());
            out.engineN2[i] = turbine->GetN2();
            if (turbine->GetAugmentation()) out.afterburner[i] = std::min(std::max(turbine->GetNozzle(), 0.0), 1.0);
        }
        out.fuelFlowKgS[i] = engineFuelFlowKgS(static_cast<int>(i));
    }
    return true;
}

double JsbsimModel::engineFuelFlowKgS(int engine) const {
    if (!fdm_ || engine < 0) return 0.0;
    const auto& propulsion = fdm_->GetPropulsion();
    if (static_cast<unsigned>(engine) >= propulsion->GetNumEngines()) return 0.0;
    const auto e = propulsion->GetEngine(static_cast<unsigned>(engine));
    if(e->GetStarved())return 0.; // native demand is not supplied fuel after starvation
    // (a rocket's propellant: its fuel's and its oxidiser's, of which a solid motor's grain is all the first)
    double flow = e->GetFuelFlowRate();
    if (e->GetType() == JSBSim::FGEngine::etRocket) {
        // The tied property reads the same native value without coupling the
        // adapter to the generated rocket subclass header.
        const auto path = "propulsion/engine[" + std::to_string(engine) + "]/oxi-flow-rate-pps";
        if (const auto* node = fdm_->GetPropertyManager()->GetNode(path, false)) flow += node->getDoubleValue();
    }
    constexpr double kKgPerLb = 0.45359237;
    return std::isfinite(flow) ? std::max(flow, 0.0) * kKgPerLb : 0.0;
}

EnergyOnBoard JsbsimModel::energy() const {
    EnergyOnBoard e;
    if (!fdm_) return e;
    constexpr double kKgPerLb = 0.45359237;
    const auto& propulsion = fdm_->GetPropulsion();
    double contents = 0.0, capacity = 0.0;
    for (unsigned i = 0; i < propulsion->GetNumTanks(); ++i) {
        const auto tank = propulsion->GetTank(i);
        if (tank->GetType() != JSBSim::FGTank::ttFUEL) continue;
        contents += tank->GetContents();
        capacity += tank->GetCapacity();
    }
    if (capacity > 0.0) {
        double flow = 0.0;
        for (unsigned i = 0; i < propulsion->GetNumEngines(); ++i) {
            const auto engine = propulsion->GetEngine(i);
            // JSBSim may retain a positive requested/idle flow after its
            // supply is exhausted. No fuel is actually burned in that state.
            if(!engine->GetStarved())flow += engine->GetFuelFlowRate(); // lb/s
            // (JSBSim counts an engine no tank feeds as starved: a tail rotor's drive burns nothing)
            if (engine->GetNumSourceTanks() > 0 && engine->GetStarved()) e.starved = true;
        }
        e.fuelKg = contents * kKgPerLb, e.fuelCapacityKg = capacity * kKgPerLb, e.fuelFlowKgS = flow * kKgPerLb;
    }
    if (batteryCapacity_.valid() && batteryCharge_.valid() && batteryPower_.valid())
        e.chargeJ = batteryCharge_.get(), e.chargeCapacityJ = batteryCapacity_.get(), e.powerW = batteryPower_.get();
    e.massKg = fdm_->GetMassBalance()->GetWeight() * kKgPerLb;
    return e;
}

PropertyHandle JsbsimModel::property(std::string_view path) {
    auto* node = fdm_->GetPropertyManager()->GetNode(std::string(path), false);
    if (!node) LOG_WARN("sim") << "unknown JSBSim property '" << path << "'";
    return PropertyHandle(node);
}

std::vector<std::pair<std::string, double>> JsbsimModel::properties(std::string_view prefix) const {
    std::vector<std::pair<std::string, double>> out;
    if (!fdm_) return out;
    const SGPropertyNode* root = fdm_->GetPropertyManager()->GetNode(std::string(prefix), false);
    if (!root) return out;
    // depth first, in the tree's order; a leaf's path joins its ancestors' names below the prefix
    auto walk = [&out](const SGPropertyNode* node, const std::string& path, auto& self) -> void {
        for (int i = 0; i < node->nChildren(); ++i) {
            const SGPropertyNode* child = node->getChild(i);
            std::string name = path.empty() ? child->getNameString() : path + "/" + child->getNameString();
            if (child->getIndex() > 0) name += "[" + std::to_string(child->getIndex()) + "]";
            if (child->nChildren() > 0) self(child, name, self);
            else if (child->hasValue()) out.emplace_back(std::move(name), child->getDoubleValue());
        }
    };
    walk(root, "", walk);
    return out;
}

} // namespace fsim::sim
