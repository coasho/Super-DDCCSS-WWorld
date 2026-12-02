#pragma once

#include <vsg/utils/ShaderSet.h>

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

} // namespace fsim::world
