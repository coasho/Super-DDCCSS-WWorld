#pragma once

// Internal native contact-episode state, not an installed/public SDK value.
#include "simulation/mission_systems/damage/LiquidSceneV1.h"

namespace fsim::ms::damage {
struct MaterialFacetKey {
    std::uint64_t victim=0,generation=0;
    std::size_t panel=0,triangle=0;
    std::shared_ptr<const ContactGeometryV1> geometry;
    double thickness=0;
    Target boundaryTarget;
    bool freshBoundary=false,paid=true;
    bool operator==(const MaterialFacetKey& other) const noexcept {
        return victim==other.victim&&generation==other.generation&&panel==other.panel&&triangle==other.triangle&&
            geometry==other.geometry&&thickness==other.thickness;
    }
};
struct MaterialContactHistory {
    struct Particle {std::vector<MaterialFacetKey> active;};
    bool initialized=false;
    FragmentFieldV1 expected;
    std::vector<Particle> particles;
};
struct MaterialOwnerHandoff {
    std::uint64_t from=0,fromGeneration=0,to=0,toGeneration=0;
    std::shared_ptr<const ContactGeometryV1> fromGeometry,toGeometry;
    std::vector<std::size_t> panels;
};
bool prepareMaterialOwnerHandoffV3(MaterialOwnerHandoff&,const Airframe&,const AttachedGeometryView&);
bool rebindMaterialContactOwnerV3(MaterialContactHistory&,const MaterialOwnerHandoff&,const Target&);
// Both entrypoints stage all history and publish it ONLY with a valid result.
// Historical V1 crossedFaces remains an observed-face list, not active state.
SceneAssessmentV1 assessSceneMaterialContactsV3(const FragmentFieldV1&,const std::vector<SceneVictimV1>&,
    const SceneEnvironmentV1&,MaterialContactHistory&);
SceneLiquidAssessment assessSceneLiquidsMaterialContactsV3(const FragmentFieldV1&,
    const std::vector<SceneVictimV1>&,const std::vector<SceneLiquidOnlyVictim>&,
    const SceneEnvironmentV1&,const SceneLiquidInputs&,MaterialContactHistory&);
} // namespace fsim::ms::damage
