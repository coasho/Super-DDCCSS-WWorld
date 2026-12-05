#pragma once

// Procedural PBR 3-D Aircraft Carrier Visuals (Nimitz / Ford class):
//  - Flared hull with anti-fouling red waterline boot-topping & Navy haze-grey topsides
//  - Nonskid flight deck at exact physics elevation (-deckHeightMslM) with crisp
//    angled landing strip markings (-9.15 deg), foul lines, 4 catapult slot tracks & JBDs
//  - Starboard island superstructure, PriFly bridge glazing, and radar mast
//  - 4 dynamically V-deflected Mk 7 Mod 3 arresting wires tracking trapped tailhook pose
//  - Dynamic catapult steam trail ribbons along active 94.5 m strokes
//  - Glowing port-side IFLOLS optical glideslope assembly (green datum bar,
//    vertically tracking amber meatball, flashing red wave-off lights, green cut lights)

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
    };

    explicit CarrierVisuals(vsg::ref_ptr<const vsg::Options> options);

    vsg::ref_ptr<vsg::Node> node() const { return root_; }
    std::size_t activeCarrierCount() const noexcept { return activeCount_; }

    /// Update all live carriers and their dynamic arresting wires, catapult steam, and IFLOLS lights.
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
};

} // namespace fsim::world
