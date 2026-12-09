#pragma once

#include <vsg/maths/vec3.h>

#include <cstddef>
#include <string>
#include <vector>

namespace fsim::world {

/// Minimal vehicle metadata used to decide whether an incoming `World::focusViewer` request for a
/// launched weapon should switch the viewer camera.
struct FocusVehicleInfo {
    bool alive = false;
    bool isWeapon = false;
    std::string name;
    vsg::dvec3 posEcef{0.0, 0.0, 0.0};
    bool hasPos = false;
};

enum class WeaponFocusDecision {
    Switch, ///< accept focus request and switch camera to requested vehicle
    Ignore, ///< reject and consume focus request, keeping current camera target
    Defer   ///< wait for the weapon's first valid position snapshot before deciding
};

/// Decide whether a `World::focusViewer` request for `requestedSlot` should switch the viewer camera.
/// Non-weapon focus requests always switch. Weapon focus requests require `followLaunchedWeapon`,
/// never hijack an active Free camera (`isFreeCamera == true`), and — once the viewer is following
/// a live vehicle — only switch when currently following that weapon's launching aircraft (matched
/// by native `<carrier>-...` name prefix or, as fallback, nearest live aircraft within
/// `proximityFallbackM`).
inline WeaponFocusDecision decideWeaponFocusSwitch(
    const std::vector<FocusVehicleInfo>& vehicles,
    std::size_t requestedSlot,
    int currentSlot,
    bool hadFollowedVehicle,
    bool followLaunchedWeapon,
    double proximityFallbackM = 200.0,
    bool isFreeCamera = false) noexcept {
    if (requestedSlot >= vehicles.size() || !vehicles[requestedSlot].alive) return WeaponFocusDecision::Ignore;
    // Never hijack an active Free Camera onto any scenario-requested entity or launched weapon.
    if (isFreeCamera) return WeaponFocusDecision::Ignore;
    const auto& req = vehicles[requestedSlot];
    if (!req.isWeapon) return WeaponFocusDecision::Switch;

    if (!hadFollowedVehicle) return WeaponFocusDecision::Switch;
    if (!followLaunchedWeapon) return WeaponFocusDecision::Ignore;

    if (currentSlot < 0 || static_cast<std::size_t>(currentSlot) >= vehicles.size()) return WeaponFocusDecision::Ignore;
    const std::size_t curIdx = static_cast<std::size_t>(currentSlot);
    if (curIdx == requestedSlot) return WeaponFocusDecision::Switch;
    const auto& cur = vehicles[curIdx];
    if (!cur.alive || cur.isWeapon) return WeaponFocusDecision::Ignore;

    // 1. Native naming prefix match: World::releaseWeapon names launched stores `<carrier>-<card>-<seq>`.
    int prefixLauncher = -1;
    std::size_t bestPrefixLen = 0;
    for (std::size_t i = 0; i < vehicles.size(); ++i) {
        const auto& v = vehicles[i];
        if (!v.alive || v.isWeapon || v.name.empty()) continue;
        if (req.name.size() > v.name.size() &&
            req.name.compare(0, v.name.size(), v.name) == 0 &&
            (req.name[v.name.size()] == '-' || req.name[v.name.size()] == ':') &&
            v.name.size() > bestPrefixLen) {
            bestPrefixLen = v.name.size();
            prefixLauncher = static_cast<int>(i);
        }
    }
    if (prefixLauncher >= 0) {
        return (prefixLauncher == currentSlot) ? WeaponFocusDecision::Switch : WeaponFocusDecision::Ignore;
    }

    // 2. Fallback for custom-named weapons: match nearest live non-weapon aircraft at spawn.
    if (!req.hasPos) return WeaponFocusDecision::Defer;
    int nearestLauncher = -1;
    double bestDist2 = proximityFallbackM * proximityFallbackM;
    for (std::size_t i = 0; i < vehicles.size(); ++i) {
        const auto& v = vehicles[i];
        if (!v.alive || v.isWeapon || !v.hasPos) continue;
        const vsg::dvec3 d = req.posEcef - v.posEcef;
        const double d2 = d.x * d.x + d.y * d.y + d.z * d.z;
        if (d2 <= bestDist2) {
            bestDist2 = d2;
            nearestLauncher = static_cast<int>(i);
        }
    }
    if (nearestLauncher >= 0) {
        return (nearestLauncher == currentSlot) ? WeaponFocusDecision::Switch : WeaponFocusDecision::Ignore;
    }
    return WeaponFocusDecision::Ignore;
}

} // namespace fsim::world
