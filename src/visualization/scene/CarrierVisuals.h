#pragma once

// Hangar-Grade Procedural GGX PBR 3-D Aircraft Carrier Visuals (CVN-78 Gerald R. Ford / Nimitz class):
//  - Dedicated embedded GLSL GGX PBR + procedural micro-detail shader (nonskid asphalt grain,
//    touchdown rubber skid streaks, welded hull plate seams, wet waterline sheen, sky/ocean IBL,
//    and Hoffman-Preetham aerial perspective)
//  - Sculpted multi-station flared hull, bulbous bow, overhanging sponsons with structural ribs,
//    3 recessed hangar bays with subtle interior lighting, 3 deck-edge aircraft elevators with
//    hazard stripes, perimeter catwalks & safety rails, CIWS/SeaRAM weapon sponsons, LSO platform,
//    and crisp white hull/deck/island numerals "78"
//  - Detailed aft-starboard Ford-class island with cantilevered PriFly & navigation bridge
//    tinted reflective glazing, 4 canted AN/SPY-6 phased-array radar faces, lattice mainmast,
//    yardarms, SATCOM radomes, and TACAN dome
//  - Exact physics-elevation flight deck (-deckHeightMslM) with angled landing strip (-9.15 deg),
//    alternating red/white foul lines, 4 EMALS catapult tracks & raised hydraulic JBDs
//  - Dynamic procedural ocean-surface Kelvin V-wake (19.5 deg), bow wave collar, and churning
//    white-turquoise twin-screw propeller wash skirt
//  - Bright steel-silver Mk 7 Mod 3 arresting cables (correct -z upward ship-frame normals)
//    V-deflecting dynamically to trapped tailhook, catapult steam trails, and glowing IFLOLS optics

#include "fsim/Carrier.h"

#include <vsg/all.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace fsim::world {

class CarrierVisuals {
public:
    static constexpr std::size_t kMaxCarriers = 4;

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

    /// Optional live sun direction (unit vector toward sun in ECEF) for synchronized PBR lighting.
    /// If never set, a crisp daytime sun vector relative to the ship is used automatically.
    void setSunDirection(const vsg::dvec3& sunDirEcef) noexcept {
        sunDirEcef_ = sunDirEcef;
        hasSunDir_ = true;
    }

    /// Update all live carriers and their dynamic wake, arresting wires, catapult steam, and IFLOLS lights.
    /// `overlays` may be empty or shorter than `carriers`; entries are matched by `carrierId`.
    void update(const std::vector<effects::CarrierState>& carriers,
                const std::vector<effects::CarrierVisualOverlayState>& overlays,
                double simTimeS,
                float daylight = 1.0f);

    /// Pure-CPU geometry builders exposed for deterministic rendering unit tests.
    static MeshStats buildStaticCarrierMesh(const effects::CarrierGeometry& geom,
                                            std::vector<vsg::vec3>& vertices,
                                            std::vector<vsg::vec3>& normals,
                                            std::vector<vsg::vec4>& colors);

    /// Extended PBR carrier mesh builder emitting per-vertex material attributes
    /// (`matParams = vec4(matId, metallic, roughness, bakedAO)`).
    static MeshStats buildDetailedCarrierMesh(const effects::CarrierGeometry& geom,
                                              std::vector<vsg::vec3>& vertices,
                                              std::vector<vsg::vec3>& normals,
                                              std::vector<vsg::vec4>& matParams,
                                              std::vector<vsg::vec4>& colors);

    /// Pure-CPU ocean-surface Kelvin V-wake / bow-wave / stern propeller-wash skirt mesh builder.
    static std::uint32_t buildWakeSkirtMesh(const effects::CarrierGeometry& geom,
                                            std::vector<vsg::vec3>& vertices,
                                            std::vector<vsg::vec2>& wakeCoords);

    static void fillDynamicWireVertices(const effects::CarrierGeometry& geom,
                                        const effects::CarrierVisualOverlayState& overlay,
                                        vsg::vec3* outVerts,
                                        vsg::vec4* outColors,
                                        std::size_t maxVerts) noexcept;

    static void fillCatapultSteamVertices(const effects::CarrierGeometry& geom,
                                          const effects::CarrierVisualOverlayState& overlay,
                                          double simTimeS,
                                          vsg::vec3* outVerts,
                                          vsg::vec4* outColors,
                                          std::size_t maxVerts) noexcept;

    static void fillIflolsVertices(const effects::CarrierGeometry& geom,
                                   const effects::CarrierVisualOverlayState& overlay,
                                   double simTimeS,
                                   float daylight,
                                   vsg::vec3* outVerts,
                                   vsg::vec4* outColors,
                                   std::size_t maxVerts) noexcept;

    static vsg::dmat4 shipToEcefMatrix(const effects::CarrierState& state) noexcept;

    static constexpr std::size_t kWireVertexCount = 4u * 2u * 6u;    // 4 wires x 2 V-legs x 2 tris (6 verts)
    static constexpr std::size_t kSteamVertexCount = 4u * 6u * 6u;   // 4 cats x 6 ribbon quads x 6 verts
    static constexpr std::size_t kIflolsVertexCount = 14u * 6u;      // datum bars + meatball + wave-off + cut lights

private:
    struct CarrierSlot {
        vsg::ref_ptr<vsg::Switch> toggle;
        vsg::ref_ptr<vsg::MatrixTransform> transform;
        vsg::ref_ptr<vsg::vec4Array> pbrUbo;
        vsg::ref_ptr<vsg::vec3Array> wireVerts;
        vsg::ref_ptr<vsg::vec4Array> wireColors;
        vsg::ref_ptr<vsg::vec3Array> steamVerts;
        vsg::ref_ptr<vsg::vec4Array> steamColors;
        vsg::ref_ptr<vsg::vec3Array> iflolsVerts;
        vsg::ref_ptr<vsg::vec4Array> iflolsColors;
        effects::CarrierId lastId = effects::kNoCarrier;
    };

    vsg::ref_ptr<vsg::Group> root_;
    std::array<CarrierSlot, kMaxCarriers> slots_{};
    std::size_t activeCount_ = 0;
    vsg::dvec3 sunDirEcef_{0.0, 0.0, 1.0};
    bool hasSunDir_ = false;
};

} // namespace fsim::world
