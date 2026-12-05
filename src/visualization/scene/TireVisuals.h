#pragma once

#include <vsg/all.h>

#include <cstdint>
#include <string>
#include <vector>

namespace fsim::world {

/// Real-world per-aircraft tire & rim engineering parameters.
struct TireProfile {
    float rimRatio = 0.50f;         ///< wheel rim radius / tire outer radius (0.42 balloon .. 0.58 fighter)
    float sidewallRoundness = 0.55f;///< 0.35 stiff flat-crowned fighter .. 0.85 bulbous low-pressure balloon
    float crownFlatness = 0.45f;    ///< flatness of tread crown across tire width
    int grooveCount = 5;            ///< circumferential tread grooves (3 GA .. 8 heavy bomber/transport)
    float grooveDepthFrac = 0.032f; ///< groove depth as fraction of tire radius
    bool chinedNose = false;        ///< nose-tire water/FOD deflector chine flange (F-16/F-15/F-18/F-22/F-35/J-20/etc.)
    int lugCount = 8;               ///< tie-bolt / lug bosses around rim hub
    vsg::vec3 rimColor{0.62f, 0.64f, 0.67f}; ///< linear PBR wheel rim finish (white USAF/USN, green RU, satin alloy, etc.)
    float rimMetallic = 0.55f;
    float rimRoughness = 0.36f;
    float staticDeflShare = 0.25f;  ///< fraction of total JSBSim gear compression absorbed by elastic tire vs oleo
    float maxDeflSidewallFrac = 0.34f; ///< physical max tire deflection before rim bottoming (fraction of sidewall height)
    float bulgeFactor = 0.48f;      ///< volume-conserving lateral sidewall bulge multiplier per metre deflection
};

/// Measured tire layout extracted from an existing GLB `fsim:wheel:*` node so replacement
/// high-detail geometry preserves exact wheel count, axial offsets, radii, and widths.
struct MeasuredWheelAxle {
    struct TireSlot {
        float centerX = 0.0f; ///< axial centre along wheel node local +X (m)
        float widthM = 0.22f; ///< section width (m)
        float radiusM = 0.35f;///< outer radius (m)
    };
    std::vector<TireSlot> tires;
    float axleMinX = 0.0f;
    float axleMaxX = 0.0f;
    float axleRadiusM = 0.025f;
    bool hasAxle = false;
};

/// Result of splitting total gear compression + world-space ground clearance into
/// oleo strut stroke and elastic tire contact-patch deflection (strictly preventing
/// both tire ground penetration and floating gaps).
struct WheelContactSolution {
    double oleoVerticalLiftM = 0.0; ///< vertical upward travel absorbed by the oleo piston (m)
    double tireDeflectionM = 0.0;   ///< elastic vertical flattening of the tire rubber (m, >= 0)
    double groundOffsetAlongNormalM = 100.0; ///< signed height of axle center above ground plane along normal (m)
};

/// Resolve authentic per-aircraft tire profile from model key/stem (e.g. "f16c", "c17a", "b52h", "uh60", "c172")
/// and wheel index (`wheelIdx == 0` typically nose gear on tricycle aircraft, or main on taildragger/u2s).
TireProfile resolveTireProfile(const std::string& aircraftStem, int wheelIdx, double wheelRadiusM) noexcept;

/// Inspect all vertices under a `fsim:wheel:*` node to locate exact single/twin/triple tire
/// centres, widths, and axle shaft extents (without shifting wheel positions by even 1 mm).
MeasuredWheelAxle measureWheelAxle(const vsg::Node& wheelNode, double nominalRadiusM);

/// Build a shared high-craft procedural 3D tire + tread + contoured sidewall + recessed alloy rim
/// + vented brake disc + lug-bolt ring + axle shaft `VertexIndexDraw` in wheel-node local space
/// (local +X = spin axle, Y-Z = rolling plane). Vertex layout matches `StripState` (`vec3, vec3, vec2, vec4`).
vsg::ref_ptr<vsg::VertexIndexDraw> buildDetailedWheelMesh(const MeasuredWheelAxle& axle,
                                                          const TireProfile& profile,
                                                          bool isNoseWheel);

/// Shared Vulkan GraphicsPipeline & DescriptorSetLayout for GPU non-wobbling tire contact-patch
/// flattening, sidewall bulge, and aviation PBR rubber/forged-metal shading.
class TireShaderLibrary {
public:
    TireShaderLibrary();
    bool valid() const noexcept { return valid_; }

    /// Wrap shared `mesh` in a per-slot StateGroup carrying a dedicated 64-byte dynamic UBO
    /// (`outUbo` with 4 vec4 entries) so each wheel deforms independently in its own ground frame.
    vsg::ref_ptr<vsg::StateGroup> createWheelInstance(vsg::ref_ptr<vsg::VertexIndexDraw> mesh,
                                                      vsg::ref_ptr<vsg::vec4Array>& outUbo) const;

private:
    bool valid_ = false;
    vsg::ref_ptr<vsg::DescriptorSetLayout> setLayout_;
    vsg::ref_ptr<vsg::PipelineLayout> pipelineLayout_;
    vsg::ref_ptr<vsg::BindGraphicsPipeline> bindPipeline_;
};

/// Compute the physically consistent oleo-vs-tire deflection split and strict anti-penetration
/// clearance for a single wheel.
/// - `jsbsimCompM`: `VehicleState::wheelCompressionM[wheel]` (>= 0)
/// - `wheelRadiusM`: unloaded tire radius `R`
/// - `profile`: aircraft-specific tire stiffness & rim ratio
/// - `maxOleoTravelM`: physical oleo stroke cap (m)
/// - `hasMeasuredAgl`: true when exact terrain/runway height directly under this axle is known
/// - `uncompressedAxleAglM`: height of the UNCOMPRESSED axle center above the ground surface (m)
/// - `onGround`: `VehicleState::onGround`
WheelContactSolution solveWheelContact(double jsbsimCompM,
                                       double wheelRadiusM,
                                       const TireProfile& profile,
                                       double maxOleoTravelM,
                                       bool hasMeasuredAgl,
                                       double uncompressedAxleAglM,
                                       bool onGround) noexcept;

/// Additive contact-patch deformation helper for hard-landing tire burst / strut collapse states:
/// keeps the deflated rubber carcass collapsed down toward the alloy rim with zero ground penetration.
WheelContactSolution solveDamagedWheelContact(double jsbsimCompM,
                                              double wheelRadiusM,
                                              const TireProfile& profile,
                                              double maxOleoTravelM,
                                              bool hasMeasuredAgl,
                                              double uncompressedAxleAglM,
                                              bool onGround,
                                              bool tireBurst,
                                              bool strutCollapsed) noexcept;

/// Normalize an aircraft model key/path into lowercase stem (e.g. ".../f16c.glb|0,0,0" -> "f16c").
std::string extractAircraftStem(const std::string& modelKey);

} // namespace fsim::world
