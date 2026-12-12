#pragma once

// Hangar-Grade Factually Modeled 3-D US & Chinese Aircraft Carrier Fleet Visuals:
//  - Automatic class & hull-number dispatch from CarrierState::name across ALL active
//    US Navy & PLA Navy carrier classes (zero runtime Vulkan compilation stalls):
//      * USN Nimitz-class (CVN-68..CVN-75): 332.8 m x 76.8 m, 4 steam cats, 4 wires,
//        4 elevators (2 stbd fwd, 1 stbd aft, 1 port aft), classic mid-aft island + twin lattice masts
//      * USN Nimitz Late-Flight (CVN-76 Reagan / CVN-77 Bush): 332.8 m x 76.8 m, 4 steam cats,
//        3 Mk 7 Mod 4 wires, 4 elevators, modernized stepped island & bulbous bow
//      * USN Gerald R. Ford-class (CVN-78 / CVN-79): 337.0 m x 78.0 m, 4 EMALS cats, 3 AAG wires,
//        3 elevators (2 stbd fwd, 1 port aft, ZERO stbd aft), far-aft compact stealth island + DBR/SPY-6
//      * PLAN Type 001 Liaoning (CV-16): 304.5 m x 75.0 m, 14.0 deg curved STOBAR ski-jump bow ramp,
//        3 STOBAR launch spots (105 m C1/C2 + 195 m C3) with pop-up wheel chocks & 3 JBDs, 4 wires,
//        2 starboard elevators, Kuznetsov-heritage long island + Type 346 AESA + Type 1130 CIWS & HQ-10
//      * PLAN Type 002 Shandong (CV-17): 308.0 m x 75.0 m, 12.0 deg curved STOBAR ski-jump bow ramp,
//        3 STOBAR spots + wheel chocks & 3 JBDs, 4 wires, 2 starboard elevators, shortened indigenous
//        island with twin glazing bridges + flat flush Type 346A AESA panels + Type 1130 & HQ-10
//      * PLAN Type 003 Fujian (CV-18): 316.0 m x 76.5 m, flat CATOBAR deck with EXACTLY 3 EMALS
//        catapults (2 bow + 1 angled waist), 3 JBDs, 4 EM arresting wires, 2 starboard elevators,
//        compact stealth faceted integrated-mast island with flush dual-band AESA arrays
//  - Dedicated embedded GLSL GGX PBR shader with:
//      * Analytical sunlit ray-box shadows for class-specific island, mast & raised JBDs
//      * Analytical sunlit aircraft silhouette shadows + wheel contact AO (up to 8 live aircraft)
//      * Human-scale 3.0 m x 3.0 m recessed 5-point-star tie-down padeye grid, safety-net catwalks,
//        life-raft canisters, LSO glass windbreak booth, optical landing box, "Tilly" salvage crane,
//        and touchdown rubber tire skid streaks
//  - Dynamic class-scaled ocean-surface Kelvin V-wake (19.5 deg), bow spray & twin-screw wash

#include "fsim/Carrier.h"

#include <vsg/all.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace fsim::world {

/// Distinct factually modeled US & PLA Navy aircraft carrier architectural classes.
enum class CarrierVisualClass : std::uint8_t {
    NimitzCvn68 = 0,         ///< USN CVN-68..CVN-75 (4 cats, 4 wires, 4 elevators, classic mid-aft island)
    NimitzReaganCvn76 = 1,   ///< USN CVN-76/CVN-77 (4 cats, 3 wires, 4 elevators, modernized stepped island)
    FordCvn78 = 2,           ///< USN CVN-78/CVN-79 (4 EMALS, 3 AAG wires, 3 elevators, far-aft stealth island)
    Type001LiaoningCv16 = 3, ///< PLAN CV-16 Liaoning (14.0 deg curved STOBAR ski-jump, 3 spots, 2 stbd elevs)
    Type002ShandongCv17 = 4, ///< PLAN CV-17 Shandong (12.0 deg curved STOBAR ski-jump, twin-bridge island)
    Type003FujianCv18 = 5,   ///< PLAN CV-18 Fujian (flat CATOBAR, 3 EMALS cats, 4 wires, 2 stbd elevs, stealth mast)
};

class CarrierVisuals {
public:
    static constexpr std::size_t kMaxCarriers = 4;
    static constexpr std::size_t kCarrierClassCount = 6;
    static constexpr std::size_t kMaxAircraftShadowCasters = 8;

    /// Resolved factual geometry, launch/recovery counts, and hull identity for a carrier name.
    struct ResolvedCarrierIdentity {
        CarrierVisualClass visualClass = CarrierVisualClass::FordCvn78;
        std::string hullNumber = "78";
        double lengthM = 337.0;
        double flightDeckWidthM = 78.0;
        double hullWaterlineWidthM = 41.0;
        double deckHeightMslM = 20.1;
        double angledDeckDeg = -9.15;
        double angledDeckLengthM = 238.0;
        double angledDeckWidthM = 26.5;
        double skiJumpExitDeg = 0.0;
        double skiJumpStartXM = 0.0;
        double skiJumpLengthM = 0.0;
        double skiJumpRiseM = 0.0;
        std::size_t catapultCount = 4;
        std::size_t stobarSpotCount = 0;
        std::size_t wireCount = 3;
        std::size_t elevatorCount = 3;
        bool isPlan = false;
        bool isStobar = false;
        bool isEmals = true;
    };

    /// Live aircraft pose & airframe span/length for analytical sunlit deck shadow casting.
    struct AircraftShadowCaster {
        vsg::dvec3 positionEcef{0.0, 0.0, 0.0};
        double rotationBodyToEcef[9] = {1.0, 0.0, 0.0,
                                        0.0, 1.0, 0.0,
                                        0.0, 0.0, 1.0};
        float wingspanM = 12.0f;
        float lengthM = 16.0f;
    };

    struct MeshStats {
        std::uint32_t hullVertices = 0;
        std::uint32_t markingVertices = 0;
        std::uint32_t dynamicWireVertices = 0;
        std::uint32_t steamVertices = 0;
        std::uint32_t iflolsVertices = 0;
        std::uint32_t wakeVertices = 0;
    };

    explicit CarrierVisuals(vsg::ref_ptr<const vsg::Options> options);

    vsg::ref_ptr<vsg::Node> node() const { return root_; }
    std::size_t activeCarrierCount() const noexcept { return activeCount_; }

    /// Resolve carrier visual class, factual dimensions, and 2-digit hull number from CarrierState::name.
    static ResolvedCarrierIdentity resolveCarrierIdentity(const std::string& name) noexcept;

    /// Exact ship-local flight deck surface Z coordinate (ship +z down, so negative above MSL),
    /// including the smooth curved 14.0 deg (CV-16) / 12.0 deg (CV-17) STOBAR ski-jump bow ramp.
    static double deckSurfaceZLocal(const ResolvedCarrierIdentity& id, double x, double y) noexcept;

    /// Optional live sun direction (unit vector toward sun in ECEF) for synchronized PBR lighting & deck shadows.
    /// If never set, a crisp daytime sun vector relative to the ship is used automatically.
    void setSunDirection(const vsg::dvec3& sunDirEcef) noexcept {
        sunDirEcef_ = sunDirEcef;
        hasSunDir_ = true;
    }

    /// Synchronize live environment weather (overcast 0..1, meteorological visibility m,
    /// precipitation 0..1, ambient sea-level temperature K, relative humidity 0..1) so carrier
    /// shadows, wet non-skid deck PBR, marine haze, and C-13 steam condensation align with reality.
    void setWeather(double overcast, double visibilityM = 50000.0, double precipitation = 0.0,
                    double temperatureK = 288.15, double humidity = 0.65) noexcept;

    /// Linear brightness multiplier (1.0 in Realistic mode; dimmed in Tacview).
    void setBrightnessScale(float scale) noexcept {
        brightnessScale_ = (scale >= 0.05f && scale <= 2.0f) ? scale : 1.0f;
    }
    float brightnessScale() const noexcept { return brightnessScale_; }

    /// Provide live aircraft poses so aircraft approaching or parked on the flight deck cast
    /// crisp sunlit silhouette shadows and wheel-contact ambient occlusion onto the nonskid deck.
    void setAircraftShadowCasters(const std::vector<AircraftShadowCaster>& casters);

    /// Update all live carriers and their dynamic wake, arresting wires, catapult steam, IFLOLS, and shadows.
    /// `overlays` may be empty or shorter than `carriers`; entries are matched by `carrierId`.
    void update(const std::vector<effects::CarrierState>& carriers,
                const std::vector<effects::CarrierVisualOverlayState>& overlays,
                double simTimeS,
                float daylight = 1.0f);

    /// Active visual class and hull number currently displayed on carrier slot `slotIndex`.
    CarrierVisualClass activeSlotClass(std::size_t slotIndex) const noexcept;
    std::string activeSlotHullNumber(std::size_t slotIndex) const noexcept;

    /// Pure-CPU geometry builders exposed for deterministic rendering unit tests.
    static MeshStats buildStaticCarrierMesh(const effects::CarrierGeometry& geom,
                                            std::vector<vsg::vec3>& vertices,
                                            std::vector<vsg::vec3>& normals,
                                            std::vector<vsg::vec4>& colors);

    /// Extended PBR carrier mesh builder emitting per-vertex material attributes
    /// (`matParams = vec4(matId, metallic, roughness, bakedAO)`), defaulting to CVN-78 Ford-class.
    static MeshStats buildDetailedCarrierMesh(const effects::CarrierGeometry& geom,
                                              std::vector<vsg::vec3>& vertices,
                                              std::vector<vsg::vec3>& normals,
                                              std::vector<vsg::vec4>& matParams,
                                              std::vector<vsg::vec4>& colors);

    /// Class-dispatched PBR carrier mesh builder for any US or Chinese carrier class & hull number.
    static MeshStats buildDetailedCarrierMeshForClass(const ResolvedCarrierIdentity& identity,
                                                      const effects::CarrierGeometry& geom,
                                                      std::vector<vsg::vec3>& vertices,
                                                      std::vector<vsg::vec3>& normals,
                                                      std::vector<vsg::vec4>& matParams,
                                                      std::vector<vsg::vec4>& colors,
                                                      bool includeHullNumbers = true);

    /// Pure-CPU ocean-surface Kelvin V-wake / bow-wave / stern propeller-wash skirt mesh builder.
    static std::uint32_t buildWakeSkirtMesh(const effects::CarrierGeometry& geom,
                                            std::vector<vsg::vec3>& vertices,
                                            std::vector<vsg::vec2>& wakeCoords);

    static void fillDynamicWireVertices(const effects::CarrierGeometry& geom,
                                        const effects::CarrierVisualOverlayState& overlay,
                                        vsg::vec3* outVerts,
                                        vsg::vec4* outColors,
                                        std::size_t maxVerts,
                                        std::size_t activeWireCount = effects::CarrierGeometry::kWireCount) noexcept;

    static void fillCatapultSteamVertices(const effects::CarrierGeometry& geom,
                                          const effects::CarrierVisualOverlayState& overlay,
                                          double simTimeS,
                                          vsg::vec3* outVerts,
                                          vsg::vec4* outColors,
                                          std::size_t maxVerts,
                                          const ResolvedCarrierIdentity* identity = nullptr,
                                          double ambientTempK = 288.15,
                                          double relativeHumidity = 0.65) noexcept;

    static void fillIflolsVertices(const effects::CarrierGeometry& geom,
                                   const effects::CarrierVisualOverlayState& overlay,
                                   double simTimeS,
                                   float daylight,
                                   vsg::vec3* outVerts,
                                   vsg::vec4* outColors,
                                   std::size_t maxVerts) noexcept;

    static vsg::dmat4 shipToEcefMatrix(const effects::CarrierState& state) noexcept;

    static constexpr std::size_t kWireVertexCount = 4u * 2u * 6u;    // up to 4 wires x 2 V-legs x 2 tris (6 verts)
    static constexpr std::size_t kSteamVertexCount = 4u * 6u * 6u;   // up to 4 cats x 6 ribbon quads x 6 verts
    static constexpr std::size_t kIflolsVertexCount = 14u * 6u;      // datum bars + meatball + wave-off + cut lights
    static constexpr std::size_t kHullNumberMaxVerts = 4096u;        // dynamic hollow-outline bow deck + USN island + shadowed PLAN bow hull stencils
    static constexpr std::size_t kJbdMaxVerts = 3200u;               // dynamic articulated 6-face solid JBDs & 3-D hydraulic rams (up to 4 spots)

private:
    struct CarrierSlot {
        vsg::ref_ptr<vsg::Switch> toggle;
        vsg::ref_ptr<vsg::MatrixTransform> transform;
        vsg::ref_ptr<vsg::Switch> classSwitch;
        vsg::ref_ptr<vsg::vec4Array> pbrUbo;
        vsg::ref_ptr<vsg::vec3Array> numVerts;
        vsg::ref_ptr<vsg::vec3Array> numNorms;
        vsg::ref_ptr<vsg::vec4Array> numMats;
        vsg::ref_ptr<vsg::vec4Array> numCols;
        vsg::ref_ptr<vsg::vec3Array> jbdVerts;
        vsg::ref_ptr<vsg::vec3Array> jbdNorms;
        vsg::ref_ptr<vsg::vec4Array> jbdMats;
        vsg::ref_ptr<vsg::vec4Array> jbdCols;
        vsg::ref_ptr<vsg::vec3Array> wireVerts;
        vsg::ref_ptr<vsg::vec4Array> wireColors;
        vsg::ref_ptr<vsg::vec3Array> steamVerts;
        vsg::ref_ptr<vsg::vec4Array> steamColors;
        vsg::ref_ptr<vsg::vec3Array> iflolsVerts;
        vsg::ref_ptr<vsg::vec4Array> iflolsColors;
        effects::CarrierId lastId = effects::kNoCarrier;
        CarrierVisualClass activeClass = CarrierVisualClass::FordCvn78;
        std::string activeHullNumber = "78";
        std::array<float, 4> jbdRaise01{0.0f, 0.0f, 0.0f, 0.0f};
        std::array<float, 4> lastJbdUploaded{-1.0f, -1.0f, -1.0f, -1.0f};
        bool wiresWereActive = true;
        bool steamWasActive = true;
        float lastIflolsBall = -99.0f;
        float lastIflolsDaylight = -1.0f;
        bool lastIflolsWaveOff = false;
        bool lastIflolsCut = false;
        bool lastIflolsFlash = false;
        double lastSimTimeS = -1.0;
    };

    vsg::ref_ptr<vsg::Group> root_;
    std::array<CarrierSlot, kMaxCarriers> slots_{};
    std::size_t activeCount_ = 0;
    vsg::dvec3 sunDirEcef_{0.0, 0.0, 1.0};
    bool hasSunDir_ = false;
    double weatherOvercast_ = 0.0;
    double weatherVisibilityM_ = 50000.0;
    double weatherPrecipitation_ = 0.0;
    double weatherTempK_ = 288.15;
    double weatherHumidity_ = 0.65;
    float brightnessScale_ = 1.0f;
    std::vector<AircraftShadowCaster> aircraftCasters_;
};

} // namespace fsim::world
