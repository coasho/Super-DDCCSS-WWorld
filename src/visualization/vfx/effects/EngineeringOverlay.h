#pragma once

// VIS-M15 3-D Engineering Showcase Overlay Renderer:
//   - 3-D RCS Polar Lobe Shell (Clean vs. Loaded Stores B-37)
//   - Translucent Airframe Internal X-Ray Cutaway (fuel tanks, engines, crew,
//     control actuators, live 3-D CG B-33, control-surface / finite-fin deflection vectors)
//   - Terminal Kill-Cam 3-D Forensic Layer (FragmentFieldV1 rays, proximity-fuze ring,
//     Kingery-Bulmash 50/20 kPa blast overpressure spheres, Project THOR struck components)
//
// Strictly read-only presentation of native AvionicsShowcaseFrameV1 + VehicleVisuals
// manifest geometry. Zero GPU cost when overlayMask == 0 (switch parked OFF).

#include "contracts/world_stream/AvionicsShowcaseLayoutV1.h"
#include "foundation/core/Span.h"
#include "foundation/transport/AvionicsShowcaseSegmentV1.h"
#include "fsim/VehicleState.h"
#include "visualization/scene/VehicleVisuals.h"

#include <vsg/all.h>

#include <cstdint>
#include <filesystem>
#include <vector>

namespace fsim::world {

class EngineeringOverlay {
public:
    static constexpr std::uint32_t kMaxVertices = 49152u;

    static constexpr std::uint32_t kMaskRcsLoaded = 1u << 0;
    static constexpr std::uint32_t kMaskRcsClean  = 1u << 1;
    static constexpr std::uint32_t kMaskXRay      = 1u << 2;
    static constexpr std::uint32_t kMaskKillCam   = 1u << 3;

    EngineeringOverlay(vsg::ref_ptr<const vsg::Options> options, const std::filesystem::path& shaders);
    ~EngineeringOverlay() = default;

    bool valid() const noexcept { return valid_; }

    /// Build Vulkan overPass pipeline (call before Viewer::setScene, wire node() into overScene).
    bool build(vsg::ref_ptr<vsg::ImageInfo> sceneDepth);

    /// Park switch OFF after Viewer::setScene() compilation (0.000 ms when unused).
    void compiled();

    vsg::ref_ptr<vsg::Node> node() const { return root_; }

    /// Rebuild eye-relative 3-D engineering geometry from native read-only snapshots.
    void update(std::uint32_t overlayMask,
                const ipc::AvionicsShowcaseFrameV1* avionics,
                Span<const sim::VehicleState> states,
                const std::vector<unsigned char>& alive,
                const VehicleVisuals* visuals,
                int selectedSlot,
                const vsg::dmat4& projection,
                const vsg::dvec3& eyeEcef,
                std::uint32_t screenWidth,
                std::uint32_t screenHeight,
                float daylight,
                double simTime,
                double wallTime,
                const vsg::dvec3& sunDirEcef = vsg::dvec3(0.0, 0.0, 0.0));

    std::uint32_t lastVertexCount() const noexcept { return lastVertexCount_; }

private:
    void pushVert(const vsg::dvec3& worldEcef, float u,
                  const vsg::dvec3& normalEcef, float v,
                  const vsg::vec4& color, const vsg::vec4& params) noexcept;
    void pushTri(const vsg::dvec3& p0, float u0, const vsg::dvec3& n0, float v0,
                 const vsg::dvec3& p1, float u1, const vsg::dvec3& n1, float v1,
                 const vsg::dvec3& p2, float u2, const vsg::dvec3& n2, float v2,
                 const vsg::vec4& color, const vsg::vec4& params) noexcept;
    void pushTriColored(const vsg::dvec3& p0, float u0, const vsg::dvec3& n0, float v0, const vsg::vec4& c0,
                        const vsg::dvec3& p1, float u1, const vsg::dvec3& n1, float v1, const vsg::vec4& c1,
                        const vsg::dvec3& p2, float u2, const vsg::dvec3& n2, float v2, const vsg::vec4& c2,
                        const vsg::vec4& params) noexcept;
    void pushRibbon(const vsg::dvec3& a, const vsg::dvec3& b, float halfPx,
                    const vsg::vec4& color, float dashFreq = 0.0f) noexcept;
    void pushRing(const vsg::dvec3& center, const vsg::dvec3& axisU, const vsg::dvec3& axisV,
                  double radius, int segments, float halfPx, const vsg::vec4& color, float dashFreq = 0.0f) noexcept;
    void pushBox(const vsg::dvec3& center, const vsg::dvec3& ax, const vsg::dvec3& ay, const vsg::dvec3& az,
                 const vsg::dvec3& half, const vsg::vec4& color, float pulseFlag = 0.0f) noexcept;
    void pushSphere(const vsg::dvec3& center, double radius, int stacks, int slices,
                    const vsg::vec4& color, float style) noexcept;

    void emitRcsPolar(const ipc::AvionicsRcsPolarWireV1& rcs,
                      const sim::VehicleState& st,
                      double baseReachM,
                      bool showLoaded,
                      bool showClean);
    void emitXRayCutaway(const ipc::AvionicsShowcaseFrameV1& avionics,
                         const sim::VehicleState& st,
                         const VehicleVisuals* visuals,
                         int slot);
    void emitTerminalKillCam(const ipc::AvionicsShowcaseFrameV1& avionics,
                             Span<const sim::VehicleState> states,
                             const std::vector<unsigned char>& alive);

    std::filesystem::path shaders_;
    bool valid_ = false;
    bool built_ = false;
    vsg::dvec3 eyeEcef_{0.0, 0.0, 0.0};

    vsg::ref_ptr<vsg::Group> root_;
    vsg::ref_ptr<vsg::Switch> switch_;
    vsg::ref_ptr<vsg::MatrixTransform> transform_;
    vsg::ref_ptr<vsg::Draw> draw_;
    vsg::ref_ptr<vsg::vec4Array> vertexStaging_;
    vsg::ref_ptr<vsg::vec4Array> frameUbo_;

    std::uint32_t cursor_ = 0u;
    std::uint32_t lastVertexCount_ = 0u;
    std::uint32_t lastUploadedVertexCount_ = 0u;
    std::uint64_t lastUploadedVertexHash_ = 0u;
};

} // namespace fsim::world
