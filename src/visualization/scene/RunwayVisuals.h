#pragma once

#include "foundation/core/RunwayCatalog.h"

#include <vsg/all.h>

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace fsim::world {

/// Real-time on-approach refined runway mesh & procedural PBR/ICAO renderer.
///
/// Queries `core::RunwayCatalog::global()` in O(1) around the camera/focus point.
/// - Beyond activation range (~24 km): Switch OFF -> 0 draw calls, ~0.001 ms CPU.
/// - Within approach range: builds a refined high-resolution WGS-84-conforming mesh
///   for nearby airports ONCE into a pre-compiled dynamic Vulkan buffer (zero runtime
///   pipeline/node compilation stalls!) and renders all nearby runways in 2 batched draws:
///     1. Opaque depth-writing runway pavement + shoulders + blast pads at exact physics
///        elevation (0.000 mm wheel-contact error, negative depth bias, zero Z-fighting).
///     2. Alpha-feathered outer graded verge skirt seamlessly meeting flattened Earth tiles.
class RunwayVisuals {
public:
    RunwayVisuals(vsg::ref_ptr<const vsg::Options> options, const std::filesystem::path& shaderDir,
                  vsg::ref_ptr<vsg::EllipsoidModel> ellipsoid);

    vsg::ref_ptr<vsg::Node> node() const { return root_; }
    bool valid() const noexcept { return valid_; }

    /// Update active nearby runways, lighting, live visibility haze, precipitation wetness, and optional
    /// environment brightness scale (1.0 in Realistic, dimmed in Tacview) once per frame.
    void update(const vsg::dvec3& focusEcef, const vsg::dvec3& eyeEcef,
                const vsg::dvec3& sunDirEcef, float daylight, float overcast, double simTimeS,
                double visibilityM = 50000.0, double precipitation = 0.0, float brightnessScale = 1.0f);

    /// Number of runways currently built into the active local mesh (diagnostics/tests).
    std::size_t activeRunwayCount() const noexcept { return activeRunways_.size(); }
    /// Total triangles currently active in the opaque + feathered runway meshes.
    std::uint32_t activeTriangleCount() const noexcept { return activeTriangles_; }

    /// Pack a 1..3-character runway designator (e.g. "28R", "08", "10L") into 12 bits for runway.frag.
    static std::uint32_t packRunwayIdent(const std::string& ident) noexcept;

    /// ICAO Annex 14 §5.3.5.24 / FAA AC 150/5340-30J 4-unit PAPI glide-path optical colour readout
    /// (innermost Box 0 = 3.50 deg, Box 1 = 3.17 deg, Box 2 = 2.83 deg, outermost Box 3 = 2.50 deg).
    /// Returns true for White (above unit angle), false for Red (below unit angle).
    static std::array<bool, 4> evalPapiLights(double approachElevationDeg) noexcept;

    /// Build CPU mesh data for a list of runways relative to `anchorEcef` (exposed for headless unit tests).
    struct MeshBuildStats {
        std::uint32_t opaqueVertices = 0;
        std::uint32_t opaqueIndices = 0;
        std::uint32_t vergeIndices = 0;
        double maxChordSagM = 0.0;
    };
    static MeshBuildStats appendRunwayMesh(const core::RunwaySpec& r,
                                           const vsg::EllipsoidModel& ellipsoid,
                                           const vsg::dvec3& anchorEcef,
                                           std::vector<vsg::vec3>& positions,
                                           std::vector<vsg::vec3>& normals,
                                           std::vector<vsg::vec4>& geoms,
                                           std::vector<vsg::vec4>& specs,
                                           std::vector<vsg::vec4>& marks,
                                           std::vector<std::uint32_t>& opaqueIdx,
                                           std::vector<std::uint32_t>& vergeIdx,
                                           std::vector<vsg::vec3>* outFwds = nullptr);

private:
    static constexpr std::uint32_t kMaxVertices = 65536u;
    static constexpr std::uint32_t kMaxIndices = 196608u;
    static constexpr double kActivationRadiusM = 24000.0;
    static constexpr double kRebuildMoveThresholdM = 2500.0;

    void rebuildBuffer(const vsg::dvec3& anchorEcef, const std::vector<core::RunwaySpec>& runways);

    vsg::ref_ptr<vsg::EllipsoidModel> ellipsoid_;
    vsg::ref_ptr<vsg::Group> root_;
    vsg::ref_ptr<vsg::Switch> switch_;
    vsg::ref_ptr<vsg::MatrixTransform> anchorXf_;

    vsg::ref_ptr<vsg::vec4Array> frameUbo_;
    vsg::ref_ptr<vsg::vec3Array> positions_;
    vsg::ref_ptr<vsg::vec3Array> normals_;
    vsg::ref_ptr<vsg::vec4Array> geoms_;
    vsg::ref_ptr<vsg::vec4Array> specs_;
    vsg::ref_ptr<vsg::vec4Array> marks_;
    vsg::ref_ptr<vsg::vec3Array> fwds_;
    vsg::ref_ptr<vsg::uintArray> opaqueIndices_;
    vsg::ref_ptr<vsg::uintArray> vergeIndices_;
    vsg::ref_ptr<vsg::VertexIndexDraw> opaqueDraw_;
    vsg::ref_ptr<vsg::VertexIndexDraw> vergeDraw_;

    bool valid_ = false;
    bool hasAnchor_ = false;
    vsg::dvec3 lastQueryEcef_{0.0, 0.0, 0.0};
    vsg::dvec3 anchorEcef_{0.0, 0.0, 0.0};
    std::vector<core::RunwaySpec> activeRunways_;
    std::uint32_t activeTriangles_ = 0;
};

} // namespace fsim::world
