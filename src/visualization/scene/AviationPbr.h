#pragma once

#include <vsg/all.h>
#include <vsg/utils/ShaderSet.h>

#include <cstdint>

namespace fsim::world {

// Upgrades VSG's default PBR ShaderSet for outdoor aviation models without
// adding descriptors, uniforms, or extra render passes:
//  1. Replaces the cotangent-frame normal-map helper with a handedness- and
//     NaN-safe TBN so mirrored atlas projections bevel cleanly without black
//     pixels.
//  2. Derives physically based analytical sky/horizon/sun/ground IBL directly
//     from the already-bound ViewDependentState lightData (ambient, sun, sky,
//     ground) so metallic titanium nozzles, gold-ITO canopies, and tactical
//     airframe paint respond realistically to the atmosphere.
//  3. Enforces LINEAR coordinate space on normalMap, aoMap, and mrMap so packed
//     ORM and tangent-space normal maps never incur sRGB decoding errors.
void addAviationPbrEnvironment(vsg::ShaderSet& shaderSet);

/// Tactical force color assignment for true 3-D Tacview aircraft, ship and weapon meshes.
enum class TacviewForce : std::uint8_t {
    Neutral = 0,
    Blue = 1,
    Red = 2,
    Weapon = 3,
};

/// Linear-space base albedo and view-space Fresnel rim colors for a Tacview 3-D entity.
void tacviewColorsForForce(TacviewForce force,
                           bool selected,
                           vsg::vec4& outBaseColor,
                           vsg::vec4& outRimColor) noexcept;

/// Shared Vulkan pipeline for high-contrast force-colored Fresnel rim-lit 3-D Tacview meshes.
/// Renders full 3-D aircraft and missile GLB geometry (reusing existing vertex positions and normals)
/// with studio 3-point directional lighting, aerodynamic crease emphasis, metallic GGX sheen,
/// and razor-sharp Fresnel rim glow so silhouettes and banking attitude read cleanly at 50+ km BVR.
class TacviewEntityShaderLibrary {
public:
    TacviewEntityShaderLibrary();

    bool valid() const noexcept { return valid_; }

    /// Wraps a stripped (vec3 pos, vec3 normal) geometry subgraph in a StateGroup bound to a
    /// per-slot 64-byte dynamic UBO controlling force color, Fresnel rim glow, and selection state.
    vsg::ref_ptr<vsg::StateGroup> createEntityInstance(vsg::ref_ptr<vsg::Node> strippedGeometry,
                                                       vsg::ref_ptr<vsg::vec4Array>& outUbo,
                                                       TacviewForce force = TacviewForce::Neutral,
                                                       bool selected = false) const;

    /// Updates a per-slot Tacview entity UBO in place and marks it dirty.
    static void writeEntityUbo(vsg::vec4Array& ubo,
                               TacviewForce force,
                               bool selected,
                               float scaleFactor = 1.0f) noexcept;

private:
    bool valid_ = false;
    vsg::ref_ptr<vsg::DescriptorSetLayout> setLayout_;
    vsg::ref_ptr<vsg::PipelineLayout> pipelineLayout_;
    vsg::ref_ptr<vsg::BindGraphicsPipeline> bindPipeline_;
};

} // namespace fsim::world
