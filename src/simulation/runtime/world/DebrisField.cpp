#include "simulation/runtime/world/DebrisField.h"

#include "foundation/core/Units.h"
#include "simulation/mission_systems/damage/Debris.h"

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wall"
#pragma GCC diagnostic ignored "-Wextra"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wold-style-cast"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#endif

#include <Jolt/Jolt.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif

#include <algorithm>
#include <cmath>
#include <mutex>
#include <unordered_map>

namespace fsim::session {

namespace {

using ms::damage::V3;
using ms::damage::cross;
using ms::damage::dot;
using ms::damage::length;
using ms::damage::normalized;

constexpr double kPi = 3.14159265358979323846;
constexpr double kG = 9.80665;

V3 v3(const double a[3]) noexcept { return {a[0], a[1], a[2]}; }
void store(double dst[3], const V3& v) noexcept { dst[0] = v.x; dst[1] = v.y; dst[2] = v.z; }

// Convert row-major 3x3 rotation matrix to unit quaternion [x, y, z, w].
void mat3ToQuat(const double R[9], double q[4]) noexcept {
    const double trace = R[0] + R[4] + R[8];
    double x = 0.0, y = 0.0, z = 0.0, w = 1.0;
    if (trace > 0.0) {
        const double s = 2.0 * std::sqrt(trace + 1.0);
        w = 0.25 * s;
        x = (R[7] - R[5]) / s;
        y = (R[2] - R[6]) / s;
        z = (R[3] - R[1]) / s;
    } else if (R[0] > R[4] && R[0] > R[8]) {
        const double s = 2.0 * std::sqrt(std::max(1.0 + R[0] - R[4] - R[8], 1e-12));
        w = (R[7] - R[5]) / s;
        x = 0.25 * s;
        y = (R[1] + R[3]) / s;
        z = (R[2] + R[6]) / s;
    } else if (R[4] > R[8]) {
        const double s = 2.0 * std::sqrt(std::max(1.0 + R[4] - R[0] - R[8], 1e-12));
        w = (R[2] - R[6]) / s;
        x = (R[1] + R[3]) / s;
        y = 0.25 * s;
        z = (R[5] + R[7]) / s;
    } else {
        const double s = 2.0 * std::sqrt(std::max(1.0 + R[8] - R[0] - R[4], 1e-12));
        w = (R[3] - R[1]) / s;
        x = (R[2] + R[6]) / s;
        y = (R[5] + R[7]) / s;
        z = 0.25 * s;
    }
    const double len = std::sqrt(x * x + y * y + z * z + w * w);
    if (len > 1e-12) {
        const double inv = 1.0 / len;
        q[0] = x * inv; q[1] = y * inv; q[2] = z * inv; q[3] = w * inv;
    } else {
        q[0] = q[1] = q[2] = 0.0; q[3] = 1.0;
    }
}

void quatToMat3(const double q[4], double R[9]) noexcept {
    const double x = q[0], y = q[1], z = q[2], w = q[3];
    const double xx = x * x, yy = y * y, zz = z * z;
    const double xy = x * y, xz = x * z, yz = y * z;
    const double wx = w * x, wy = w * y, wz = w * z;
    R[0] = 1.0 - 2.0 * (yy + zz); R[1] = 2.0 * (xy - wz);       R[2] = 2.0 * (xz + wy);
    R[3] = 2.0 * (xy + wz);       R[4] = 1.0 - 2.0 * (xx + zz); R[5] = 2.0 * (yz - wx);
    R[6] = 2.0 * (xz - wy);       R[7] = 2.0 * (yz + wx);       R[8] = 1.0 - 2.0 * (xx + yy);
}

V3 mulMat3(const double R[9], const V3& v) noexcept {
    return {R[0] * v.x + R[1] * v.y + R[2] * v.z,
            R[3] * v.x + R[4] * v.y + R[5] * v.z,
            R[6] * v.x + R[7] * v.y + R[8] * v.z};
}

V3 quatRotate(const double q[4], const V3& v) noexcept {
    const V3 u{q[0], q[1], q[2]};
    const double w = q[3];
    const V3 t = cross(u, v) * 2.0;
    return v + t * w + cross(u, t);
}

V3 quatRotateInverse(const double q[4], const V3& v) noexcept {
    const double qi[4] = {-q[0], -q[1], -q[2], q[3]};
    return quatRotate(qi, v);
}

void quatMul(const double a[4], const double b[4], double out[4]) noexcept {
    const double ax = a[0], ay = a[1], az = a[2], aw = a[3];
    const double bx = b[0], by = b[1], bz = b[2], bw = b[3];
    out[0] = aw * bx + ax * bw + ay * bz - az * by;
    out[1] = aw * by - ax * bz + ay * bw + az * bx;
    out[2] = aw * bz + ax * by - ay * bx + az * bw;
    out[3] = aw * bw - ax * bx - ay * by - az * bz;
    const double len = std::sqrt(out[0] * out[0] + out[1] * out[1] + out[2] * out[2] + out[3] * out[3]);
    if (len > 1e-12) {
        const double inv = 1.0 / len;
        for (int k = 0; k < 4; ++k) out[k] *= inv;
    } else {
        out[0] = out[1] = out[2] = 0.0; out[3] = 1.0;
    }
}

void integrateQuat(double q[4], const V3& omegaBody, double dt) noexcept {
    const double qx = q[0], qy = q[1], qz = q[2], qw = q[3];
    const double ox = omegaBody.x, oy = omegaBody.y, oz = omegaBody.z;
    const double dx = 0.5 * ( qw * ox + qy * oz - qz * oy);
    const double dy = 0.5 * ( qw * oy - qx * oz + qz * ox);
    const double dz = 0.5 * ( qw * oz + qx * oy - qy * ox);
    const double dw = 0.5 * (-qx * ox - qy * oy - qz * oz);
    q[0] += dx * dt;
    q[1] += dy * dt;
    q[2] += dz * dt;
    q[3] += dw * dt;
    const double len = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (len > 1e-12) {
        const double inv = 1.0 / len;
        for (int k = 0; k < 4; ++k) q[k] *= inv;
    } else {
        q[0] = q[1] = q[2] = 0.0; q[3] = 1.0;
    }
}

V3 randomUnitSphere(Rng& rng) noexcept {
    const double z = 2.0 * rng.uniform() - 1.0;
    const double phi = 2.0 * kPi * rng.uniform();
    const double r = std::sqrt(std::max(0.0, 1.0 - z * z));
    return {r * std::cos(phi), r * std::sin(phi), z};
}

void randomUnitQuat(Rng& rng, double q[4]) noexcept {
    const double u1 = rng.uniform();
    const double u2 = 2.0 * kPi * rng.uniform();
    const double u3 = 2.0 * kPi * rng.uniform();
    const double a = std::sqrt(std::max(0.0, 1.0 - u1));
    const double b = std::sqrt(std::max(0.0, u1));
    q[0] = a * std::sin(u2);
    q[1] = a * std::cos(u2);
    q[2] = b * std::sin(u3);
    q[3] = b * std::cos(u3);
}

void orthonormalBasis(const V3& n, V3& t1, V3& t2) noexcept {
    const V3 ref = std::abs(n.z) < 0.9 ? V3{0.0, 0.0, 1.0} : V3{1.0, 0.0, 0.0};
    t1 = normalized(cross(ref, n));
    t2 = normalized(cross(n, t1));
}

/// Encode right-handed surface tangent frame [fwd, side, normal] as a unit quaternion [x, y, z, w].
void surfaceFrameQuat(const V3& alignDir, const V3& normal, double q[4]) noexcept {
    const V3 n = length(normal) > 1e-6 ? normalized(normal) : V3{0.0, 0.0, 1.0};
    V3 f = alignDir - n * dot(alignDir, n);
    if (length(f) > 1e-6) {
        f = normalized(f);
    } else {
        V3 t1, t2;
        orthonormalBasis(n, t1, t2);
        f = t1;
    }
    const V3 s = normalized(cross(n, f));
    // Columns [f, s, n] -> row-major M where col0 = f, col1 = s, col2 = n.
    const double M[9] = {f.x, s.x, n.x, f.y, s.y, n.y, f.z, s.z, n.z};
    mat3ToQuat(M, q);
}

bool isSolidRigidBody(ipc::DebrisArchetypeV1 a) noexcept {
    return a == ipc::DebrisArchetypeV1::AirframeHull || a == ipc::DebrisArchetypeV1::WingFragment ||
           a == ipc::DebrisArchetypeV1::PanelShard || a == ipc::DebrisArchetypeV1::BurningChunk;
}

bool isEjectionArchetype(ipc::DebrisArchetypeV1 a) noexcept {
    return a == ipc::DebrisArchetypeV1::EjectionCanopy || a == ipc::DebrisArchetypeV1::EjectionSeat ||
           a == ipc::DebrisArchetypeV1::EjectionParachute;
}

bool usesJoltRigidBody(const DebrisBody& b) noexcept {
    return isSolidRigidBody(b.archetype) && !b.onCarrierDeck;
}

void attachBodyToCarrierDeck(DebrisBody& b, const effects::CarrierState& cs, const V3& worldPos,
                             const V3& worldVel, const double worldQuat[4], bool clampOnDeck,
                             double deckOffsetM) noexcept {
    const double relPosArr[3] = {
        worldPos.x - cs.positionEcef[0],
        worldPos.y - cs.positionEcef[1],
        worldPos.z - cs.positionEcef[2]
    };
    double locPos[3] = {};
    effects::carrier_math::mulMat3TVec(cs.rotationShipToEcef, relPosArr, locPos);

    if (clampOnDeck) {
        const double halfLen = std::max(0.5 * cs.geometry.lengthM - 2.0, 10.0);
        locPos[0] = std::clamp(locPos[0], -halfLen, halfLen);
        double yPort = -25.0, yStbd = 25.0;
        if (cs.geometry.deckEdgesAtX(locPos[0], yPort, yStbd)) {
            locPos[1] = std::clamp(locPos[1], yPort + 1.5, yStbd - 1.5);
        }
        // Keep outside starboard island superstructure boxes on the flight deck.
        std::array<effects::CarrierGeometry::CollisionBox, 4> islBoxes{};
        const std::size_t nIsl = cs.geometry.islandCollisionBoxes(islBoxes);
        const double zDeck = -cs.geometry.deckSurfaceHeightLocalM(locPos[0], locPos[1]);
        for (std::size_t bi = 0; bi < nIsl; ++bi) {
            const auto& bx = islBoxes[bi];
            if (zDeck - 0.5 < bx.zMin || zDeck - 0.5 > bx.zMax) continue;
            if (locPos[0] >= bx.xMin - 0.8 && locPos[0] <= bx.xMax + 0.8 &&
                locPos[1] >= bx.yMin - 0.8 && locPos[1] <= bx.yMax + 0.8) {
                locPos[1] = bx.yMin - 1.2;
            }
        }
        locPos[2] = -cs.geometry.deckSurfaceHeightLocalM(locPos[0], locPos[1]) - deckOffsetM;
    }

    double rotVelShip[3] = {};
    effects::carrier_math::cross3(cs.angularRateShipRadS, locPos, rotVelShip);
    double rotVelEcef[3] = {};
    effects::carrier_math::mulMat3Vec(cs.rotationShipToEcef, rotVelShip, rotVelEcef);
    const double relVelArr[3] = {
        worldVel.x - cs.velocityEcefMs[0] - rotVelEcef[0],
        worldVel.y - cs.velocityEcefMs[1] - rotVelEcef[1],
        worldVel.z - cs.velocityEcefMs[2] - rotVelEcef[2]
    };
    double locVel[3] = {};
    effects::carrier_math::mulMat3TVec(cs.rotationShipToEcef, relVelArr, locVel);
    locVel[2] = 0.0;

    double qShip[4] = {0.0, 0.0, 0.0, 1.0};
    mat3ToQuat(cs.rotationShipToEcef, qShip);
    const double qShipInv[4] = {-qShip[0], -qShip[1], -qShip[2], qShip[3]};
    double qLoc[4] = {0.0, 0.0, 0.0, 1.0};
    quatMul(qShipInv, worldQuat, qLoc);

    b.attachedCarrierId = cs.id;
    b.onCarrierDeck = true;
    b.grounded = true;
    for (int k = 0; k < 3; ++k) {
        b.shipLocalPosM[k] = locPos[k];
        b.shipLocalVelMs[k] = locVel[k];
    }
    for (int k = 0; k < 4; ++k) b.shipLocalQuat[k] = qLoc[k];

    double outPos[3] = {};
    effects::carrier_math::shipLocalToEcef(cs, locPos, outPos);
    for (int k = 0; k < 3; ++k) b.positionEcef[k] = outPos[k];
    quatMul(qShip, qLoc, b.quatBodyToEcef);
}

int archetypePriority(ipc::DebrisArchetypeV1 a) noexcept {
    switch (a) {
    case ipc::DebrisArchetypeV1::EjectionParachute: return 6;
    case ipc::DebrisArchetypeV1::EjectionSeat: return 6;
    case ipc::DebrisArchetypeV1::EjectionCanopy: return 5;
    case ipc::DebrisArchetypeV1::AirframeHull: return 5;
    case ipc::DebrisArchetypeV1::WingFragment: return 4;
    case ipc::DebrisArchetypeV1::BurningChunk: return 3;
    case ipc::DebrisArchetypeV1::PanelShard: return 2;
    case ipc::DebrisArchetypeV1::SplashPlume: return 1;
    case ipc::DebrisArchetypeV1::SparkEmber: return 0;
    }
    return 0;
}

// --- Jolt Physics 5.3 deterministic layers & global one-time type registration ---
namespace jolt_layers {
constexpr JPH::ObjectLayer kTerrain = 0;
constexpr JPH::ObjectLayer kDebris = 1;
constexpr JPH::ObjectLayer kNumLayers = 2;

namespace bp {
constexpr JPH::BroadPhaseLayer kTerrain(0);
constexpr JPH::BroadPhaseLayer kDebris(1);
constexpr JPH::uint kNumLayers = 2;
} // namespace bp

class BroadPhaseLayerInterfaceImpl final : public JPH::BroadPhaseLayerInterface {
public:
    JPH::uint GetNumBroadPhaseLayers() const override { return bp::kNumLayers; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer inLayer) const override {
        return inLayer == kTerrain ? bp::kTerrain : bp::kDebris;
    }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer inLayer) const override {
        return inLayer == bp::kTerrain ? "TERRAIN" : "DEBRIS";
    }
#endif
};

class ObjectVsBroadPhaseLayerFilterImpl final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer inLayer1, JPH::BroadPhaseLayer inLayer2) const override {
        if (inLayer1 == kTerrain) return inLayer2 == bp::kDebris;
        return inLayer2 == bp::kTerrain;
    }
};

class ObjectLayerPairFilterImpl final : public JPH::ObjectLayerPairFilter {
public:
    // Collide every dynamic wreckage rigid body & fuselage against terrain HeightField,
    // without spawning artificial overlap impulses between freshly-shattered adjacent airframe sections.
    bool ShouldCollide(JPH::ObjectLayer inObject1, JPH::ObjectLayer inObject2) const override {
        return inObject1 != inObject2;
    }
};

void ensureJoltInitialized() {
    static std::once_flag once;
    std::call_once(once, []() {
        JPH::RegisterDefaultAllocator();
        if (!JPH::Factory::sInstance) JPH::Factory::sInstance = new JPH::Factory();
        JPH::RegisterTypes();
    });
}

} // namespace jolt_layers

} // namespace

// Local EUN (+X East, +Y Up, +Z South -> right-handed, native Jolt Y-up!) tangent physics world.
struct DebrisField::JoltWorld {
    // Must construct BEFORE tempAlloc / jobSystem / physics so JPH::RegisterDefaultAllocator()
    // and JPH::Factory / JPH::RegisterTypes() are active before any Jolt allocation occurs.
    struct InitGuard {
        InitGuard() { jolt_layers::ensureJoltInitialized(); }
    } initGuard;
    JPH::TempAllocatorImpl tempAlloc{4 * 1024 * 1024};
    JPH::JobSystemSingleThreaded jobSystem{JPH::cMaxPhysicsJobs};
    jolt_layers::BroadPhaseLayerInterfaceImpl bpLayerInterface;
    jolt_layers::ObjectVsBroadPhaseLayerFilterImpl objVsBpFilter;
    jolt_layers::ObjectLayerPairFilterImpl objPairFilter;
    JPH::PhysicsSystem physics;

    bool initialized = false;
    bool hasTerrain = false;
    JPH::BodyID terrainBodyId;
    double terrainCenterX = 0.0;
    double terrainCenterZ = 0.0;

    V3 originEcef{};
    V3 east{1, 0, 0}, up{0, 1, 0}, south{0, 0, 1};
    double originGroundH = 0.0;
    double eunToEcefQuat[4] = {0, 0, 0, 1};
    double ecefToEunQuat[4] = {0, 0, 0, 1};

    struct WreckMeta {
        JPH::BodyID bodyId;
        ms::damage::SurfaceKind surface = ms::damage::SurfaceKind::Soil;
        double halfExtentsM[3] = {5.5, 1.35, 1.35};
        double dragAreaM2 = 5.2;
        bool alive = false;
    };
    std::unordered_map<std::uint32_t, WreckMeta> wrecks;
    std::uint32_t nextWreckHandle = 1;

    JoltWorld() {
        jolt_layers::ensureJoltInitialized();
        physics.Init(1024, 0, 2048, 2048, bpLayerInterface, objVsBpFilter, objPairFilter);
        physics.SetGravity(JPH::Vec3(0.0f, static_cast<float>(-kG), 0.0f));
        JPH::PhysicsSettings ps = physics.GetPhysicsSettings();
        ps.mNumVelocitySteps = 8;
        ps.mNumPositionSteps = 3;
        ps.mPenetrationSlop = 0.015f;
        physics.SetPhysicsSettings(ps);
    }

    ~JoltWorld() {
        auto& bi = physics.GetBodyInterfaceNoLock();
        for (const auto& [h, w] : wrecks) {
            (void)h;
            if (w.alive && !w.bodyId.IsInvalid()) {
                bi.RemoveBody(w.bodyId);
                bi.DestroyBody(w.bodyId);
            }
        }
        if (hasTerrain && !terrainBodyId.IsInvalid()) {
            bi.RemoveBody(terrainBodyId);
            bi.DestroyBody(terrainBodyId);
        }
    }

    void setupFrame(const double refEcef[3], const sim::GroundProvider* ground) {
        double lat = 0.0, lon = 0.0, h = 0.0;
        ms::damage::geodetic(v3(refEcef), lat, lon, h);
        const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
        east = {-so, co, 0.0};
        up = {cl * co, cl * so, sl};
        const V3 north{-sl * co, -sl * so, cl};
        south = north * (-1.0);
        originGroundH = ground ? ground->pointHeightAboveEllipsoidM(lat, lon) : 0.0;
        // Place local origin on the ground surface directly underneath the event so terrain Y ~ 0.
        originEcef = v3(refEcef) + up * (originGroundH - h);

        // Column basis [east, up, south] transforms EUN -> ECEF.
        const double M[9] = {east.x, up.x, south.x, east.y, up.y, south.y, east.z, up.z, south.z};
        mat3ToQuat(M, eunToEcefQuat);
        ecefToEunQuat[0] = -eunToEcefQuat[0];
        ecefToEunQuat[1] = -eunToEcefQuat[1];
        ecefToEunQuat[2] = -eunToEcefQuat[2];
        ecefToEunQuat[3] = eunToEcefQuat[3];
        initialized = true;
        rebuildTerrain(0.0, 0.0, ground);
    }

    JPH::Vec3 posToEun(const V3& ecef) const noexcept {
        const V3 d = ecef - originEcef;
        return JPH::Vec3(static_cast<float>(dot(d, east)), static_cast<float>(dot(d, up)), static_cast<float>(dot(d, south)));
    }

    V3 posToEcef(const JPH::Vec3& p) const noexcept {
        return originEcef + east * static_cast<double>(p.GetX()) + up * static_cast<double>(p.GetY()) + south * static_cast<double>(p.GetZ());
    }

    JPH::Vec3 vecToEun(const V3& v) const noexcept {
        return JPH::Vec3(static_cast<float>(dot(v, east)), static_cast<float>(dot(v, up)), static_cast<float>(dot(v, south)));
    }

    V3 vecToEcef(const JPH::Vec3& v) const noexcept {
        return east * static_cast<double>(v.GetX()) + up * static_cast<double>(v.GetY()) + south * static_cast<double>(v.GetZ());
    }

    JPH::Quat quatBodyToEun(const double qBodyToEcef[4]) const noexcept {
        double qEun[4];
        quatMul(ecefToEunQuat, qBodyToEcef, qEun);
        return JPH::Quat(static_cast<float>(qEun[0]), static_cast<float>(qEun[1]), static_cast<float>(qEun[2]), static_cast<float>(qEun[3])).Normalized();
    }

    void quatEunToBodyEcef(const JPH::Quat& qBodyToEun, double qBodyToEcef[4]) const noexcept {
        const double qEun[4] = {qBodyToEun.GetX(), qBodyToEun.GetY(), qBodyToEun.GetZ(), qBodyToEun.GetW()};
        quatMul(eunToEcefQuat, qEun, qBodyToEcef);
    }

    void rebuildTerrain(double centerX, double centerZ, const sim::GroundProvider* ground) {
        auto& bi = physics.GetBodyInterfaceNoLock();
        if (hasTerrain && !terrainBodyId.IsInvalid()) {
            bi.RemoveBody(terrainBodyId);
            bi.DestroyBody(terrainBodyId);
            hasTerrain = false;
        }
        // 128x128 Jolt HeightFieldShape covering 1.52 km x 1.52 km at 12 m spacing so steep mountain slopes & ridges
        // collide crisply with tumbling aircraft wreckage instead of smoothing out cliffs.
        constexpr JPH::uint32 kN = 128;
        constexpr float kStepM = 12.0f;
        constexpr float kHalfM = 0.5f * static_cast<float>(kN - 1) * kStepM;
        std::vector<float> samples(static_cast<std::size_t>(kN) * kN, 0.0f);
        if (ground) {
            for (JPH::uint32 iz = 0; iz < kN; ++iz) {
                const double z = centerZ - static_cast<double>(kHalfM) + static_cast<double>(iz) * static_cast<double>(kStepM);
                for (JPH::uint32 ix = 0; ix < kN; ++ix) {
                    const double x = centerX - static_cast<double>(kHalfM) + static_cast<double>(ix) * static_cast<double>(kStepM);
                    const V3 pEcef = originEcef + east * x + south * z;
                    double lat = 0.0, lon = 0.0, h = 0.0;
                    ms::damage::geodetic(pEcef, lat, lon, h);
                    const double gh = ground->pointHeightAboveEllipsoidM(lat, lon);
                    // Account for Earth curvature drop relative to tangent plane so ECEF altitude matches exact surface!
                    const double ySample = (std::isfinite(gh) ? gh : originGroundH) - h;
                    samples[static_cast<std::size_t>(iz) * kN + ix] = static_cast<float>(ySample);
                }
            }
        }
        JPH::HeightFieldShapeSettings hf(samples.data(),
                                         JPH::Vec3(static_cast<float>(centerX) - kHalfM, 0.0f, static_cast<float>(centerZ) - kHalfM),
                                         JPH::Vec3(kStepM, 1.0f, kStepM), kN);
        auto shapeRes = hf.Create();
        if (shapeRes.HasError()) {
            // Fallback static ground slab at y = 0.
            JPH::BodyCreationSettings bcs(new JPH::BoxShape(JPH::Vec3(4000.0f, 10.0f, 4000.0f)),
                                          JPH::RVec3(static_cast<float>(centerX), -10.0f, static_cast<float>(centerZ)),
                                          JPH::Quat::sIdentity(), JPH::EMotionType::Static, jolt_layers::kTerrain);
            bcs.mFriction = 0.72f;
            bcs.mRestitution = 0.14f;
            terrainBodyId = bi.CreateAndAddBody(bcs, JPH::EActivation::DontActivate);
        } else {
            JPH::BodyCreationSettings bcs(shapeRes.Get(), JPH::RVec3::sZero(), JPH::Quat::sIdentity(), JPH::EMotionType::Static,
                                          jolt_layers::kTerrain);
            bcs.mFriction = 0.72f;
            bcs.mRestitution = 0.14f;
            terrainBodyId = bi.CreateAndAddBody(bcs, JPH::EActivation::DontActivate);
        }
        hasTerrain = !terrainBodyId.IsInvalid();
        terrainCenterX = centerX;
        terrainCenterZ = centerZ;
    }
};

DebrisField::DebrisField() { clear(); }
DebrisField::~DebrisField() = default;

void DebrisField::clear() noexcept {
    jolt_.reset();
    for (auto& b : bodies_) b = DebrisBody{};
    activeCount_ = 0;
    nextId_ = 1;
}

void DebrisField::ensureJolt(const double originEcef[3], const sim::GroundProvider* ground) {
    if (!jolt_) jolt_ = std::make_unique<JoltWorld>();
    if (!jolt_->initialized) jolt_->setupFrame(originEcef, ground);
}

void DebrisField::unregisterJoltBody(DebrisBody& b) noexcept {
    if (jolt_ && b.joltBodyId != 0xFFFFFFFFu) {
        auto& bi = jolt_->physics.GetBodyInterfaceNoLock();
        const JPH::BodyID bid(b.joltBodyId);
        if (bi.IsAdded(bid)) bi.RemoveBody(bid);
        bi.DestroyBody(bid);
        b.joltBodyId = 0xFFFFFFFFu;
    }
}

void DebrisField::registerJoltBody(DebrisBody& b) {
    if (!isSolidRigidBody(b.archetype) || !jolt_ || !jolt_->initialized) return;
    unregisterJoltBody(b);
    auto& bi = jolt_->physics.GetBodyInterfaceNoLock();
    const float hx = static_cast<float>(std::clamp(b.halfExtentsM[0], 0.02, 28.0));
    const float hy = static_cast<float>(std::clamp(b.halfExtentsM[1], 0.02, 28.0));
    const float hz = static_cast<float>(std::clamp(b.halfExtentsM[2], 0.015, 10.0));
    const float convR = std::min(0.08f, std::min({hx, hy, hz}) * 0.25f);
    auto shape = new JPH::BoxShape(JPH::Vec3(hx, hy, hz), convR);
    JPH::BodyCreationSettings bcs(shape, jolt_->posToEun(v3(b.positionEcef)), jolt_->quatBodyToEun(b.quatBodyToEcef),
                                  JPH::EMotionType::Dynamic, jolt_layers::kDebris);
    bcs.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
    bcs.mMassPropertiesOverride.mMass = static_cast<float>(std::clamp(b.massKg, 0.005, 100000.0));
    bcs.mFriction = b.inWater ? 0.38f : 0.68f;
    bcs.mRestitution = b.inWater ? 0.22f : 0.20f;
    bcs.mLinearDamping = 0.0f;
    bcs.mAngularDamping = 0.06f;
    bcs.mMaxLinearVelocity = 1500.0f;
    bcs.mMaxAngularVelocity = 40.0f;
    bcs.mLinearVelocity = jolt_->vecToEun(v3(b.velocityEcef));
    // Convert body angular velocity to EUN world angular velocity.
    const V3 omegaEcef = quatRotate(b.quatBodyToEcef, v3(b.omegaBodyRadS));
    bcs.mAngularVelocity = jolt_->vecToEun(omegaEcef);
    const JPH::BodyID bid = bi.CreateAndAddBody(bcs, JPH::EActivation::Activate);
    if (!bid.IsInvalid()) b.joltBodyId = bid.GetIndexAndSequenceNumber();
}

void DebrisField::retire(DebrisBody& b) noexcept {
    if (!b.alive) return;
    unregisterJoltBody(b);
    b.alive = false;
    if (activeCount_ > 0) --activeCount_;
}

DebrisBody& DebrisField::allocate(ipc::DebrisArchetypeV1 archetype) noexcept {
    for (auto& b : bodies_) {
        if (!b.alive) {
            b = DebrisBody{};
            b.id = nextId_++;
            b.archetype = archetype;
            b.alive = true;
            ++activeCount_;
            return b;
        }
    }
    std::size_t victim = 0;
    int bestPrio = 99;
    double bestAge = -1.0;
    for (std::size_t i = 0; i < bodies_.size(); ++i) {
        const int p = archetypePriority(bodies_[i].archetype);
        if (p < bestPrio || (p == bestPrio && bodies_[i].ageS > bestAge)) {
            bestPrio = p;
            bestAge = bodies_[i].ageS;
            victim = i;
        }
    }
    DebrisBody& b = bodies_[victim];
    unregisterJoltBody(b);
    b = DebrisBody{};
    b.id = nextId_++;
    b.archetype = archetype;
    b.alive = true;
    return b;
}

void DebrisField::spawnSectionBreakup(const SectionBreakupSpawn& in, Rng& rng) {
    const V3 secPos = v3(in.sectionPositionEcef);
    const V3 rootPos = v3(in.rootPositionEcef);
    const V3 secVel = v3(in.sectionVelocityEcef);
    const double sScale = std::clamp(in.sizeScale, 0.03, 4.0);
    const bool water = (in.surface == ms::damage::SurfaceKind::Water);

    constexpr int kShardCount = 8;
    const int sparkCount = water ? 0 : (sScale < 0.25 ? 4 : 8);
    const double totalMass = std::max(in.sectionMassKg, 0.01);
    const double shardPoolMass = in.spawnPrimaryChunk ? totalMass * 0.10 : std::min(totalMass * 0.08, 35.0 * sScale);
    const double primaryMass = std::max(totalMass - shardPoolMass, 0.005);

    std::array<V3, kShardCount> shardDv{};
    V3 sumP{};
    double sumM = 0.0;
    std::array<double, kShardCount> shardM{};
    for (int i = 0; i < kShardCount; ++i) {
        const double m = (shardPoolMass / kShardCount) * (0.5 + rng.uniform());
        shardM[static_cast<std::size_t>(i)] = m;
        const V3 dir = randomUnitSphere(rng);
        const double spd = (6.0 + 24.0 * rng.uniform()) * std::clamp(std::sqrt(sScale), 0.25, 1.5);
        shardDv[static_cast<std::size_t>(i)] = dir * spd;
        sumP += shardDv[static_cast<std::size_t>(i)] * m;
        sumM += m;
    }
    const V3 meanDv = sumM > 1e-9 ? sumP * (1.0 / sumM) : V3{};

    if (in.spawnPrimaryChunk) {
        auto& body = allocate(in.isWing ? ipc::DebrisArchetypeV1::WingFragment : ipc::DebrisArchetypeV1::AirframeHull);
        body.ownerVehicleId = in.ownerVehicleId;
        body.partTag = in.partTag;
        store(body.positionEcef, secPos);
        store(body.velocityEcef, secVel);
        mat3ToQuat(in.rotationBodyToEcef, body.quatBodyToEcef);
        body.omegaBodyRadS[0] = in.angularRateBodyRadS[0] + (rng.uniform() - 0.5) * 3.8;
        body.omegaBodyRadS[1] = in.angularRateBodyRadS[1] + (rng.uniform() - 0.5) * 3.2;
        body.omegaBodyRadS[2] = in.angularRateBodyRadS[2] + (rng.uniform() - 0.5) * 3.8;
        body.massKg = primaryMass;
        const double span = std::clamp(in.spanM, 0.15, 32.0);
        if (in.isWing) {
            body.halfExtentsM[0] = std::clamp(0.45 * span, 0.10, 14.0);
            body.halfExtentsM[1] = std::clamp(0.50 * span, 0.10, 16.0);
            body.halfExtentsM[2] = std::clamp(0.06 * span, 0.03, 1.4);
            body.areaM2 = std::clamp(0.24 * span * span, 0.02, 160.0);
        } else {
            body.halfExtentsM[0] = std::clamp(0.60 * span, 0.10, 16.0);
            body.halfExtentsM[1] = std::clamp(0.38 * span, 0.08, 10.0);
            body.halfExtentsM[2] = std::clamp(0.34 * span, 0.08, 7.0);
            body.areaM2 = std::clamp(0.32 * span * span, 0.02, 180.0);
        }
        body.fuelRemainingKg = std::max(0.0, in.fuelKg);
        body.burning = !water && (in.burning || (in.fuelKg > 15.0 && rng.uniform() < 0.65));
        body.burnRateKgS = body.burning ? std::clamp(body.fuelRemainingKg / 25.0, 0.25, 4.5) : 0.0;
        body.temperatureK = body.burning ? 1450.0 : (water ? 320.0 : 520.0);
        body.smokeIntensity = body.burning ? 0.95 : (water ? 0.0 : (sScale < 0.3 ? 0.10 : 0.35));
        body.inWater = water;
        body.maxAgeS = water ? 18.0 : 90.0;
        if (jolt_ && jolt_->initialized) registerJoltBody(body);
    }

    const double shardScale = std::clamp(sScale, 0.05, 2.2);
    for (int i = 0; i < kShardCount; ++i) {
        const bool hotChunk = !water && in.burning && (in.fuelKg > 1.0) && (i < 4);
        auto& s = allocate(hotChunk ? ipc::DebrisArchetypeV1::BurningChunk : ipc::DebrisArchetypeV1::PanelShard);
        s.ownerVehicleId = in.ownerVehicleId;
        s.partTag = static_cast<ipc::DebrisPartTagV1>(static_cast<std::uint8_t>(ipc::DebrisPartTagV1::VoronoiShard0) + (i % 6));
        const V3 jitter = randomUnitSphere(rng) * ((0.4 + 1.2 * rng.uniform()) * shardScale);
        store(s.positionEcef, rootPos + jitter);
        store(s.velocityEcef, secVel + (shardDv[static_cast<std::size_t>(i)] - meanDv));
        randomUnitQuat(rng, s.quatBodyToEcef);
        s.omegaBodyRadS[0] = (rng.uniform() - 0.5) * 12.0;
        s.omegaBodyRadS[1] = (rng.uniform() - 0.5) * 12.0;
        s.omegaBodyRadS[2] = (rng.uniform() - 0.5) * 12.0;
        s.massKg = shardM[static_cast<std::size_t>(i)];
        const double l = (0.15 + 0.19 * rng.uniform()) * shardScale;
        s.halfExtentsM[0] = std::clamp(l, 0.015, 1.4);
        s.halfExtentsM[1] = std::clamp(l * (0.45 + 0.42 * rng.uniform()), 0.012, 1.0);
        s.halfExtentsM[2] = std::clamp((0.04 + 0.03 * rng.uniform()) * shardScale, 0.008, 0.25);
        s.areaM2 = 2.2 * s.halfExtentsM[0] * s.halfExtentsM[1];
        s.burning = hotChunk;
        s.fuelRemainingKg = hotChunk ? std::min(in.fuelKg * 0.15, (3.0 + 5.0 * rng.uniform()) * shardScale) : 0.0;
        s.burnRateKgS = hotChunk ? 0.30 * std::clamp(shardScale, 0.3, 2.5) : 0.0;
        s.temperatureK = hotChunk ? 1650.0 : (water ? 320.0 : 620.0 + 280.0 * rng.uniform());
        s.smokeIntensity = hotChunk ? 0.75 : (water ? 0.0 : 0.10);
        s.inWater = water;
        s.maxAgeS = water ? 16.0 : 30.0;
        if (jolt_ && jolt_->initialized) registerJoltBody(s);
    }

    const double sparkScale = std::clamp(sScale, 0.12, 1.8);
    for (int i = 0; i < sparkCount; ++i) {
        auto& sp = allocate(ipc::DebrisArchetypeV1::SparkEmber);
        sp.ownerVehicleId = in.ownerVehicleId;
        store(sp.positionEcef, rootPos + randomUnitSphere(rng) * (0.6 * shardScale));
        store(sp.velocityEcef, secVel + randomUnitSphere(rng) * ((18.0 + 45.0 * rng.uniform()) * std::clamp(std::sqrt(sScale), 0.3, 1.5)));
        randomUnitQuat(rng, sp.quatBodyToEcef);
        sp.massKg = 0.05;
        sp.areaM2 = 0.008;
        sp.halfExtentsM[0] = 0.25 * sparkScale; sp.halfExtentsM[1] = 0.06 * sparkScale; sp.halfExtentsM[2] = 0.06 * sparkScale;
        sp.burning = true;
        sp.temperatureK = 2250.0;
        sp.smokeIntensity = 0.0;
        sp.maxAgeS = (1.6 + 2.0 * rng.uniform()) * std::clamp(std::sqrt(sScale), 0.35, 1.3);
    }
}

void DebrisField::spawnCatastrophicKill(const CatastrophicSpawn& in, Rng& rng) {
    const V3 origin = v3(in.positionEcef);
    const V3 parentVel = v3(in.velocityEcef);
    const double totalMass = std::max(in.airframeMassKg, 0.01);
    const double sScale = std::clamp(in.sizeScale, 0.015, 4.0);
    const double shardScale = std::clamp(sScale, 0.03, 2.4);
    const bool hasFuel = in.remainingFuelKg > 1.0;
    const bool isMicro = (totalMass < 15.0 || sScale < 0.15);
    // Physical radial blast velocity scale for real tearing separation without unnatural hyper-scatter.
    const double blastScale = std::clamp(std::sqrt(std::max(in.explosionTntKg, 0.15) * 65.0), isMicro ? 5.0 : 12.0, 56.0);

    // Real 5 aircraft structural sections (rendered from actual aircraft GLB fsim:section:* subgraphs!)
    // spawned right at their true body offsets with exact parent orientation -> ZERO teleport, ZERO pop!
    static constexpr double kDefaultOffsets[5][3] = {
        { 3.84,  0.00, -0.03}, // SectionNose
        { 0.00,  0.00,  0.00}, // SectionCentre (ruptured core)
        { 0.27, -2.13, -0.24}, // SectionLeftWing
        { 0.27,  2.13, -0.24}, // SectionRightWing
        {-4.30,  0.00,  0.34}, // SectionTail
    };
    static constexpr double kSectionMassShare[5] = {0.16, 0.34, 0.14, 0.14, 0.14};
    static constexpr ipc::DebrisArchetypeV1 kSectionArch[5] = {
        ipc::DebrisArchetypeV1::AirframeHull,
        ipc::DebrisArchetypeV1::AirframeHull,
        ipc::DebrisArchetypeV1::WingFragment,
        ipc::DebrisArchetypeV1::WingFragment,
        ipc::DebrisArchetypeV1::AirframeHull,
    };
    static constexpr ipc::DebrisPartTagV1 kSectionTag[5] = {
        ipc::DebrisPartTagV1::SectionNose,
        ipc::DebrisPartTagV1::SectionCentre,
        ipc::DebrisPartTagV1::SectionLeftWing,
        ipc::DebrisPartTagV1::SectionRightWing,
        ipc::DebrisPartTagV1::SectionTail,
    };
    static constexpr double kSectionHalf[5][3] = {
        {2.2, 0.72, 0.72}, // nose
        {2.6, 0.95, 0.85}, // centre
        {1.8, 2.15, 0.18}, // left wing
        {1.8, 2.15, 0.18}, // right wing
        {2.1, 1.55, 1.25}, // tail + vertical fin
    };

    constexpr int kSections = 5;
    const int voronoiShards = isMicro ? 6 : 12;
    const int burningChunks = hasFuel ? (isMicro ? 0 : 6) : 0;
    const int sparks = isMicro ? 8 : 24;
    const int totalShards = voronoiShards + burningChunks;
    const int structuralTotal = kSections + totalShards;

    std::vector<double> masses(static_cast<std::size_t>(structuralTotal), 0.0);
    std::vector<V3> dvs(static_cast<std::size_t>(structuralTotal));
    std::vector<V3> offsets(static_cast<std::size_t>(structuralTotal));
    V3 sumP{};

    // Use only sections that exist in the aircraft GLB and have not already separated earlier.
    // Unsectioned aircraft (cf2/iris/uh1h/uh60, availableSectionsMask == 0) emit proportional structural chunks instead!
    const bool hasAnyGlbSections = (in.availableSectionsMask != 0u);
    const std::uint8_t activeMask = hasAnyGlbSections
                                        ? static_cast<std::uint8_t>(in.availableSectionsMask & ~in.alreadySeparatedMask)
                                        : (isMicro ? 0u : static_cast<std::uint8_t>(0x1Fu & ~in.alreadySeparatedMask));
    double sumSec = 0.0;
    for (int i = 0; i < kSections; ++i) {
        if ((activeMask & (1u << i)) == 0u) continue;
        sumSec += kSectionMassShare[i];
    }
    const double secMassTotal = sumSec > 1e-6 ? totalMass * (hasAnyGlbSections ? 0.92 : 0.78) : 0.0;
    for (int i = 0; i < kSections; ++i) {
        if ((activeMask & (1u << i)) == 0u || !(sumSec > 1e-6)) {
            masses[static_cast<std::size_t>(i)] = 0.0;
            continue;
        }
        masses[static_cast<std::size_t>(i)] = secMassTotal * (kSectionMassShare[i] / sumSec);
        const double ox = in.hasSectionOffsets ? in.sectionOffsetsBodyM[i][0] : (kDefaultOffsets[i][0] * sScale);
        const double oy = in.hasSectionOffsets ? in.sectionOffsetsBodyM[i][1] : (kDefaultOffsets[i][1] * sScale);
        const double oz = in.hasSectionOffsets ? in.sectionOffsetsBodyM[i][2] : (kDefaultOffsets[i][2] * sScale);
        const V3 bodyOff{ox, oy, oz};
        offsets[static_cast<std::size_t>(i)] = mulMat3(in.rotationBodyToEcef, bodyOff);
        V3 sepBody = (i == 1) ? V3{0.2, 0.15 * (rng.uniform() - 0.5), 0.35}
                              : normalized(bodyOff + V3{(rng.uniform() - 0.5) * 0.6 * sScale,
                                                        (rng.uniform() - 0.5) * 0.6 * sScale,
                                                        (rng.uniform() - 0.5) * 0.6 * sScale});
        const double sepSpd = (i == 1) ? (3.0 + 3.0 * rng.uniform()) : (blastScale * (0.28 + 0.25 * rng.uniform()));
        dvs[static_cast<std::size_t>(i)] = mulMat3(in.rotationBodyToEcef, sepBody * sepSpd);
        sumP += dvs[static_cast<std::size_t>(i)] * masses[static_cast<std::size_t>(i)];
    }

    double shardWeightSum = 0.0;
    std::vector<double> sw(static_cast<std::size_t>(totalShards), 0.0);
    for (int j = 0; j < totalShards; ++j) {
        sw[static_cast<std::size_t>(j)] = (j < burningChunks ? 2.0 : 0.8) * (0.6 + 0.8 * rng.uniform());
        shardWeightSum += sw[static_cast<std::size_t>(j)];
    }
    const double shardPoolTotal = totalMass - secMassTotal;
    for (int j = 0; j < totalShards; ++j) {
        const std::size_t idx = static_cast<std::size_t>(kSections + j);
        masses[idx] = shardWeightSum > 1e-9 ? shardPoolTotal * (sw[static_cast<std::size_t>(j)] / shardWeightSum) : 0.0;
        const V3 dir = randomUnitSphere(rng);
        offsets[idx] = dir * ((0.6 + 2.4 * rng.uniform()) * shardScale);
        const double spd = blastScale * (j < burningChunks ? (0.50 + 0.55 * rng.uniform()) : (0.75 + 0.85 * rng.uniform()));
        dvs[idx] = dir * spd;
        sumP += dvs[idx] * masses[idx];
    }
    // Exact linear momentum conservation: sum(m_i * v_i) == M_total * v_parent!
    const V3 dvCorrection = sumP * (1.0 / totalMass);

    const double fuelPerSection = std::max(0.0, in.remainingFuelKg) * 0.65 / 4.0;
    for (int i = 0; i < structuralTotal; ++i) {
        const bool isSection = i < kSections;
        if (isSection && !(masses[static_cast<std::size_t>(i)] > 0.0)) continue;
        const bool isBurnChunk = !isSection && (i - kSections) < burningChunks;
        const ipc::DebrisArchetypeV1 arch =
            isSection ? kSectionArch[i] : (isBurnChunk ? ipc::DebrisArchetypeV1::BurningChunk : ipc::DebrisArchetypeV1::PanelShard);
        auto& b = allocate(arch);
        b.ownerVehicleId = in.ownerVehicleId;
        b.partTag = (isSection && hasAnyGlbSections)
                        ? kSectionTag[i]
                        : static_cast<ipc::DebrisPartTagV1>(static_cast<std::uint8_t>(ipc::DebrisPartTagV1::VoronoiShard0) + (i % 6));
        store(b.positionEcef, origin + offsets[static_cast<std::size_t>(i)]);
        store(b.velocityEcef, parentVel + dvs[static_cast<std::size_t>(i)] - dvCorrection);
        if (isSection) {
            mat3ToQuat(in.rotationBodyToEcef, b.quatBodyToEcef);
            const double tumble = (i == 1) ? 1.8 : 4.2;
            b.omegaBodyRadS[0] = in.angularRateBodyRadS[0] + (rng.uniform() - 0.5) * tumble;
            b.omegaBodyRadS[1] = in.angularRateBodyRadS[1] + (rng.uniform() - 0.5) * tumble;
            b.omegaBodyRadS[2] = in.angularRateBodyRadS[2] + (rng.uniform() - 0.5) * tumble;
            if (in.hasSectionHalfExtents && in.sectionHalfExtentsM[i][0] > 1e-3) {
                b.halfExtentsM[0] = in.sectionHalfExtentsM[i][0];
                b.halfExtentsM[1] = in.sectionHalfExtentsM[i][1];
                b.halfExtentsM[2] = in.sectionHalfExtentsM[i][2];
            } else {
                const double secMul = hasAnyGlbSections ? sScale : (0.55 * sScale);
                b.halfExtentsM[0] = std::clamp(kSectionHalf[i][0] * secMul, 0.05, 16.0);
                b.halfExtentsM[1] = std::clamp(kSectionHalf[i][1] * secMul, 0.05, 16.0);
                b.halfExtentsM[2] = std::clamp(kSectionHalf[i][2] * secMul, 0.04, 8.0);
            }
            b.areaM2 = 2.6 * b.halfExtentsM[0] * b.halfExtentsM[1];
            const bool burns = hasFuel && (i == 1 || i == 2 || i == 4);
            b.burning = burns;
            b.fuelRemainingKg = burns ? std::max(std::min(in.remainingFuelKg * 0.25, 18.0), fuelPerSection * (i == 1 ? 1.8 : 0.7)) : 0.0;
            b.burnRateKgS = burns ? std::clamp(b.fuelRemainingKg / 18.0, 0.35, 12.0) : 0.0;
            b.temperatureK = burns ? (i == 1 ? 1850.0 : 1550.0) : (hasFuel ? 780.0 : 420.0);
            b.smokeIntensity = burns ? 1.0 : (hasFuel ? 0.45 : 0.08);
            b.maxAgeS = isMicro ? 25.0 : 120.0;
        } else {
            randomUnitQuat(rng, b.quatBodyToEcef);
            b.omegaBodyRadS[0] = (rng.uniform() - 0.5) * 14.0;
            b.omegaBodyRadS[1] = (rng.uniform() - 0.5) * 14.0;
            b.omegaBodyRadS[2] = (rng.uniform() - 0.5) * 14.0;
            const double rawLen = (isBurnChunk ? (0.18 + 0.18 * rng.uniform()) : (0.14 + 0.20 * rng.uniform())) * shardScale;
            b.halfExtentsM[0] = std::clamp(rawLen, 0.015, 1.35);
            b.halfExtentsM[1] = std::clamp(b.halfExtentsM[0] * (0.45 + 0.42 * rng.uniform()), 0.012, 0.95);
            b.halfExtentsM[2] = std::clamp((isBurnChunk ? 0.09 : 0.04) * shardScale, 0.008, 0.30);
            b.areaM2 = 2.2 * b.halfExtentsM[0] * b.halfExtentsM[1];
            b.burning = isBurnChunk;
            b.fuelRemainingKg = isBurnChunk ? std::min(in.remainingFuelKg * 0.08, (3.5 + 6.0 * rng.uniform()) * shardScale) : 0.0;
            b.burnRateKgS = isBurnChunk ? 0.45 * std::clamp(shardScale, 0.3, 2.5) : 0.0;
            b.temperatureK = isBurnChunk ? (1600.0 + 400.0 * rng.uniform()) : (hasFuel ? 680.0 + 300.0 * rng.uniform() : 420.0);
            b.smokeIntensity = isBurnChunk ? 0.85 : (hasFuel ? 0.08 : 0.0);
            b.maxAgeS = isMicro ? 18.0 : 65.0;
        }
        b.massKg = masses[static_cast<std::size_t>(i)];
        if (jolt_ && jolt_->initialized) registerJoltBody(b);
    }

    const double sparkScale = std::clamp(sScale, 0.10, 1.8);
    for (int i = 0; i < sparks; ++i) {
        auto& sp = allocate(ipc::DebrisArchetypeV1::SparkEmber);
        sp.ownerVehicleId = in.ownerVehicleId;
        store(sp.positionEcef, origin + randomUnitSphere(rng) * ((0.5 + 1.8 * rng.uniform()) * shardScale));
        store(sp.velocityEcef, parentVel + randomUnitSphere(rng) * (blastScale * (1.2 + 1.8 * rng.uniform())));
        randomUnitQuat(rng, sp.quatBodyToEcef);
        sp.massKg = 0.06;
        sp.areaM2 = 0.01;
        sp.halfExtentsM[0] = 0.36 * sparkScale; sp.halfExtentsM[1] = 0.07 * sparkScale; sp.halfExtentsM[2] = 0.07 * sparkScale;
        sp.burning = true;
        sp.temperatureK = 2400.0;
        sp.smokeIntensity = 0.0;
        sp.maxAgeS = (1.6 + 2.4 * rng.uniform()) * std::clamp(std::sqrt(sScale), 0.30, 1.3);
    }
}

void DebrisField::spawnImpactCloud(const ImpactCloudSpawn& in, Rng& rng) {
    const V3 pos = v3(in.positionEcef);
    const V3 normal = normalized(v3(in.normalEcef));
    const V3 after = v3(in.afterVelocityEcef);
    const V3 incoming = v3(in.incomingVelocityEcef);
    const double afterSpeed = length(after);
    const double inSpeed = length(incoming);
    V3 t1, t2;
    orthonormalBasis(normal, t1, t2);
    const bool water = (in.surface == ms::damage::SurfaceKind::Water);
    const bool rock = (in.surface == ms::damage::SurfaceKind::Rock);
    const double normalIn = -dot(incoming, normal);
    const bool steepLandDive = !water && in.hullDisintegrated && (normalIn > 0.65 * std::max(inSpeed, 1.0) || normalIn >= 55.0);
    const V3 fwdHoriz = length(after - normal * dot(after, normal)) > 1.0
                            ? normalized(after - normal * dot(after, normal))
                            : (length(incoming - normal * dot(incoming, normal)) > 1.0
                                   ? normalized(incoming - normal * dot(incoming, normal))
                                   : t1);
    const V3 sideHoriz = normalized(cross(normal, fwdHoriz));

    const double sScale = std::clamp(in.sizeScale, 0.015, 4.0);
    const double mScale = std::clamp(in.massScale, 0.015, 3.0);
    const double shardScale = std::clamp(sScale, 0.03, 2.2);
    const bool hasFuel = (in.fireballKg + in.poolKg) > 1.0;
    const bool isMicro = (in.massKg < 15.0 || sScale < 0.15);
    const double dustTempK = rock ? 345.0 : 300.0; // >325 K signals cool grey-tan granite/rock dust on steep mountain slopes
    const double sparkScale = std::clamp(sScale, 0.08, 1.8);
    const V3 carrierBaseVel = in.carrier ? v3(in.carrier->velocityEcefMs) : V3{};

    if (in.hullDisintegrated) {
        // Real 5 aircraft GLB sections hurled violently out of steep land dive, mountainside strike, or water shatter!
        static constexpr ipc::DebrisPartTagV1 kTags[5] = {
            ipc::DebrisPartTagV1::SectionTail,
            ipc::DebrisPartTagV1::SectionLeftWing,
            ipc::DebrisPartTagV1::SectionRightWing,
            ipc::DebrisPartTagV1::SectionNose,
            ipc::DebrisPartTagV1::SectionCentre,
        };
        static constexpr ipc::DebrisArchetypeV1 kArchs[5] = {
            ipc::DebrisArchetypeV1::AirframeHull,
            ipc::DebrisArchetypeV1::WingFragment,
            ipc::DebrisArchetypeV1::WingFragment,
            ipc::DebrisArchetypeV1::AirframeHull,
            ipc::DebrisArchetypeV1::AirframeHull,
        };
        // Map loop index -> canonical section bit (0=nose, 1=centre, 2=left-wing, 3=right-wing, 4=tail)
        static constexpr int kSecIdx[5] = {4, 2, 3, 0, 1};
        static constexpr double kHalf[5][3] = {
            {2.0, 1.5, 1.2}, {1.8, 2.1, 0.18}, {1.8, 2.1, 0.18}, {2.0, 0.72, 0.72}, {2.4, 0.92, 0.82},
        };
        const bool hasGlbSections = (in.availableSectionsMask != 0u);
        for (int i = 0; i < 5; ++i) {
            const int si = kSecIdx[i];
            const std::uint8_t bit = static_cast<std::uint8_t>(1u << si);
            if ((in.alreadySeparatedMask & bit) != 0u) continue;
            if (hasGlbSections && (in.availableSectionsMask & bit) == 0u) continue;
            if (!hasGlbSections && isMicro) continue; // micro-drones shatter into scaled carbon shards below, never 5 hull blocks!
            auto& b = allocate(kArchs[i]);
            b.ownerVehicleId = in.ownerVehicleId;
            b.partTag = hasGlbSections
                            ? kTags[i]
                            : static_cast<ipc::DebrisPartTagV1>(static_cast<std::uint8_t>(ipc::DebrisPartTagV1::VoronoiShard0) + (i % 6));
            const double posSpread = std::clamp(sScale, 0.12, 2.6);
            if (steepLandDive) {
                const double az = (static_cast<double>(i) / 5.0) * 2.0 * kPi + (rng.uniform() - 0.5) * 0.65;
                const V3 radDir = fwdHoriz * std::cos(az) + sideHoriz * std::sin(az);
                store(b.positionEcef, pos + radDir * ((1.8 + 2.6 * rng.uniform()) * posSpread) + normal * ((2.6 + 2.8 * rng.uniform()) * posSpread));
                const double velScale = std::clamp(inSpeed / 180.0, 0.35, 1.35);
                const double upSpd = (18.0 + 18.0 * rng.uniform()) * velScale;
                const double outSpd = (14.0 + 18.0 * rng.uniform()) * velScale;
                store(b.velocityEcef, carrierBaseVel + radDir * outSpd + fwdHoriz * ((4.0 + 6.0 * rng.uniform()) * velScale) + normal * upSpd);
            } else {
                const double sideSign = (i == 1) ? -1.0 : ((i == 2) ? 1.0 : (rng.uniform() - 0.5) * 1.4);
                store(b.positionEcef, pos + fwdHoriz * ((1.0 + 1.8 * i) * posSpread) + sideHoriz * (sideSign * (1.5 + 2.0 * rng.uniform()) * posSpread) +
                                          normal * ((water ? (1.0 + 1.0 * rng.uniform()) : (2.0 + 2.0 * rng.uniform())) * posSpread));
                const double upSpd = water ? (1.8 + 0.022 * inSpeed * (0.25 + 0.75 * rng.uniform()))
                                           : (12.0 + 0.14 * inSpeed * (0.45 + 0.85 * rng.uniform()));
                const double fwdSpd = (water ? 0.17 : 0.42) * inSpeed * (0.50 + 0.55 * rng.uniform());
                const double latSpd = (water ? (3.5 + 0.045 * inSpeed) : (5.0 + 0.09 * inSpeed)) * sideSign * (0.5 + 0.7 * rng.uniform());
                store(b.velocityEcef, carrierBaseVel + fwdHoriz * fwdSpd + sideHoriz * latSpd + normal * upSpd);
            }
            mat3ToQuat(in.rotationBodyToEcef, b.quatBodyToEcef);
            b.omegaBodyRadS[0] = (rng.uniform() - 0.5) * 7.5;
            b.omegaBodyRadS[1] = (rng.uniform() - 0.5) * 7.0;
            b.omegaBodyRadS[2] = (rng.uniform() - 0.5) * 7.5;
            b.massKg = std::max(0.05, in.massKg * 0.16);
            if (in.hasSectionHalfExtents && in.sectionHalfExtentsM[si][0] > 1e-3) {
                b.halfExtentsM[0] = in.sectionHalfExtentsM[si][0];
                b.halfExtentsM[1] = in.sectionHalfExtentsM[si][1];
                b.halfExtentsM[2] = in.sectionHalfExtentsM[si][2];
            } else {
                const double secMul = hasGlbSections ? sScale : (0.52 * sScale);
                b.halfExtentsM[0] = std::clamp(kHalf[i][0] * secMul, 0.05, 16.0);
                b.halfExtentsM[1] = std::clamp(kHalf[i][1] * secMul, 0.05, 16.0);
                b.halfExtentsM[2] = std::clamp(kHalf[i][2] * secMul, 0.04, 8.0);
            }
            b.areaM2 = 2.5 * b.halfExtentsM[0] * b.halfExtentsM[1];
            b.burning = hasFuel && (steepLandDive ? (i != 3) : (!water && (i == 0 || i == 4)));
            b.fuelRemainingKg = b.burning ? std::min(in.poolKg * (steepLandDive ? 0.18 : 0.15), std::clamp(45.0 * mScale, 5.0, 220.0)) : 0.0;
            b.burnRateKgS = b.burning ? std::clamp((steepLandDive ? 1.8 : 1.2) * mScale, 0.3, 8.0) : 0.0;
            b.temperatureK = b.burning ? (steepLandDive ? 1750.0 : 1600.0) : (water ? 360.0 : (hasFuel ? 620.0 : 380.0));
            b.smokeIntensity = b.burning ? 1.0 : (water ? 0.12 : (hasFuel ? 0.30 : 0.05));
            b.inWater = water;
            b.maxAgeS = water ? 18.0 : 75.0;
            if (jolt_ && jolt_->initialized) registerJoltBody(b);
        }
    }

    // Real manifold Voronoi painted aircraft shards bouncing/skipping away from impact!
    // Low-speed / low-momentum deform-only impacts bend the airframe without blowing it into flying shards.
    const int shardCount = in.deformOnly
                               ? (normalIn >= 12.0 && !isMicro ? 3 : 0)
                               : (isMicro ? 6 : (steepLandDive ? 24 : (in.hullDisintegrated ? 16 : 14)));
    for (int i = 0; i < shardCount; ++i) {
        const bool hotChunk = !in.deformOnly && !water && hasFuel && (steepLandDive ? (i < 8) : (i < 4));
        auto& b = allocate(hotChunk ? ipc::DebrisArchetypeV1::BurningChunk : ipc::DebrisArchetypeV1::PanelShard);
        b.ownerVehicleId = in.ownerVehicleId;
        b.partTag = static_cast<ipc::DebrisPartTagV1>(static_cast<std::uint8_t>(ipc::DebrisPartTagV1::VoronoiShard0) + (i % 6));
        const double ang = 2.0 * kPi * rng.uniform();
        const V3 radial = t1 * std::cos(ang) + t2 * std::sin(ang);
        const double spreadR = std::clamp(sScale, 0.04, 2.5);
        store(b.positionEcef, pos + radial * ((1.2 + 3.8 * rng.uniform()) * spreadR) + normal * ((1.0 + 2.2 * rng.uniform()) * spreadR));
        const double spdScale = isMicro ? std::clamp(inSpeed / 40.0, 0.12, 0.55) : std::clamp(inSpeed / 180.0, 0.35, 1.35);
        if (steepLandDive) {
            const double upSpd = (16.0 + 28.0 * rng.uniform()) * spdScale;
            const double outSpd = (12.0 + 26.0 * rng.uniform()) * spdScale;
            store(b.velocityEcef, carrierBaseVel + normal * upSpd + radial * outSpd + fwdHoriz * ((3.0 + 6.0 * rng.uniform()) * spdScale));
        } else {
            const double upSpd = (8.0 + 0.15 * inSpeed) * (0.4 + 0.9 * rng.uniform()) * (isMicro ? 0.35 : 1.0);
            const double outSpd = (7.0 + 0.14 * inSpeed) * (0.4 + 0.8 * rng.uniform()) * (isMicro ? 0.35 : 1.0);
            const V3 afterRel = after - carrierBaseVel;
            store(b.velocityEcef, carrierBaseVel + afterRel * (0.42 + 0.38 * rng.uniform()) + normal * upSpd + radial * outSpd);
        }
        randomUnitQuat(rng, b.quatBodyToEcef);
        b.omegaBodyRadS[0] = (rng.uniform() - 0.5) * 12.0;
        b.omegaBodyRadS[1] = (rng.uniform() - 0.5) * 12.0;
        b.omegaBodyRadS[2] = (rng.uniform() - 0.5) * 12.0;
        b.massKg = std::max(0.005, (14.0 + 22.0 * rng.uniform()) * (mScale * mScale * mScale));
        b.halfExtentsM[0] = std::clamp((0.35 + 0.45 * rng.uniform()) * shardScale, 0.015, 1.85);
        b.halfExtentsM[1] = std::clamp((0.22 + 0.30 * rng.uniform()) * shardScale, 0.012, 1.25);
        b.halfExtentsM[2] = std::clamp((0.08 + 0.06 * rng.uniform()) * shardScale, 0.008, 0.35);
        b.areaM2 = 2.2 * b.halfExtentsM[0] * b.halfExtentsM[1];
        b.burning = hotChunk;
        b.fuelRemainingKg = hotChunk ? std::min(in.poolKg * 0.05, (steepLandDive ? 7.5 : 4.0) * mScale) : 0.0;
        b.burnRateKgS = hotChunk ? 0.55 * std::clamp(mScale, 0.3, 2.5) : 0.0;
        b.temperatureK = hotChunk ? 1750.0 : (water ? 320.0 : (hasFuel ? 600.0 : 340.0));
        b.smokeIntensity = hotChunk ? 0.92 : (hasFuel ? 0.05 : 0.0);
        b.inWater = water;
        b.maxAgeS = water ? 16.0 : (isMicro ? 20.0 : 55.0);
        if (jolt_ && jolt_->initialized) registerJoltBody(b);
    }

    if (water) {
        // Quench & hydrodynamically decelerate ALL already-separated sections AND retire any sparks spawned during impact!
        for (auto& existing : bodies_) {
            if (!existing.alive || existing.ownerVehicleId != in.ownerVehicleId) continue;
            if (existing.archetype == ipc::DebrisArchetypeV1::SparkEmber) {
                retire(existing);
                continue;
            }
            if (!isSolidRigidBody(existing.archetype)) continue;
            if (!existing.inWater) {
                for (int k = 0; k < 3; ++k) existing.velocityEcef[k] *= 0.40;
                if (jolt_ && jolt_->initialized && existing.joltBodyId != 0xFFFFFFFFu) {
                    jolt_->physics.GetBodyInterfaceNoLock().SetLinearVelocity(
                        JPH::BodyID(existing.joltBodyId), jolt_->vecToEun(v3(existing.velocityEcef)));
                }
            }
            existing.inWater = true;
            existing.burning = false;
            existing.fuelRemainingKg = 0.0;
            existing.burnRateKgS = 0.0;
            existing.smokeIntensity = 0.0;
            existing.temperatureK = 320.0;
            existing.maxAgeS = std::min(existing.maxAgeS, 18.0);
        }
        // Kinetic-energy cube-root hydrodynamic water geyser scaling (1.0 for 12t F-16C @ 200 m/s):
        // cf2 (0.03 kg) -> ~0.04 (~1.2 m splash), uh60 (7.5t) -> ~0.52 (~20 m), b52h/c17a (220t @ 200 m/s) -> ~2.4 (~85-95 m!)
        const double impactKE = std::max(in.massKg, 0.01) * std::max(inSpeed, 2.0) * std::max(inSpeed, 2.0);
        constexpr double kRefFighterKE = 12000.0 * 200.0 * 200.0;
        const double splashScale = std::clamp(std::cbrt(impactKE / kRefFighterKE), 0.04, 2.5);
        const int spireCount = isMicro ? 6 : 24;
        const int outerStart = (spireCount * 14) / 24;
        // 1) Towering hollow-centered white seawater spire/geyser erupting skyward from entry cavity
        for (int i = 0; i < spireCount; ++i) {
            auto& p = allocate(ipc::DebrisArchetypeV1::SplashPlume);
            p.ownerVehicleId = in.ownerVehicleId;
            p.partTag = ipc::DebrisPartTagV1::Generic;
            const double ang = (static_cast<double>(i) / static_cast<double>(spireCount)) * 2.0 * kPi + (rng.uniform() - 0.5) * 0.35;
            const bool outerCrown = (i >= outerStart);
            const double rad = (outerCrown ? (5.2 + 5.5 * rng.uniform()) : (1.4 + 4.4 * rng.uniform())) * splashScale;
            const double fwdOff = 2.6 * splashScale + std::cos(ang) * rad * 1.10;
            const double sideOff = std::sin(ang) * rad;
            store(p.positionEcef, pos + fwdHoriz * fwdOff + sideHoriz * sideOff + normal * std::max(0.25, 1.0 * splashScale));
            const double outDrift = (outerCrown ? (4.8 + 7.5 * rng.uniform()) : (1.8 + 3.8 * rng.uniform())) * std::clamp(splashScale, 0.25, 2.2);
            store(p.velocityEcef, fwdHoriz * (std::cos(ang) * outDrift + 4.2 * splashScale) + sideHoriz * (std::sin(ang) * outDrift));
            randomUnitQuat(rng, p.quatBodyToEcef);
            p.massKg = 45.0 * splashScale;
            p.areaM2 = 5.5 * splashScale * splashScale;
            p.halfExtentsM[0] = std::clamp((outerCrown ? (4.6 + 3.0 * rng.uniform()) : (4.2 + 3.0 * rng.uniform())) * splashScale, 0.25, 22.0);
            p.halfExtentsM[1] = std::clamp((outerCrown ? (11.0 + 9.0 * rng.uniform()) : (24.0 + 16.0 * (0.60 + 0.45 * rng.uniform()))) * splashScale, 0.7, 96.0);
            p.halfExtentsM[2] = std::max(0.35, 1.8 * splashScale);
            p.burning = false;
            p.inWater = true;
            p.grounded = true;
            p.temperatureK = 288.0;
            p.smokeIntensity = 0.85;
            p.maxAgeS = (outerCrown ? (2.1 + 1.0 * rng.uniform()) : (2.8 + 1.2 * rng.uniform())) * std::clamp(std::sqrt(splashScale), 0.45, 1.55);
        }
        // 2) Circular radial base-surge mist & lacy seafoam ring expanding around the entry cavity
        const int foamCount = isMicro ? 3 : 8;
        for (int i = 0; i < foamCount; ++i) {
            auto& fw = allocate(ipc::DebrisArchetypeV1::SplashPlume);
            fw.ownerVehicleId = in.ownerVehicleId;
            fw.partTag = ipc::DebrisPartTagV1::FoamWake;
            const double ang = (static_cast<double>(i) / static_cast<double>(foamCount)) * 2.0 * kPi + (rng.uniform() - 0.5) * 0.45;
            const double rad = (1.5 + 3.8 * rng.uniform()) * splashScale;
            const V3 radial = fwdHoriz * std::cos(ang) + sideHoriz * std::sin(ang);
            store(fw.positionEcef, pos + fwdHoriz * (1.2 * splashScale) + radial * rad + normal * 0.35);
            store(fw.velocityEcef, radial * ((4.5 + 6.5 * rng.uniform()) * std::clamp(splashScale, 0.25, 2.2)) + fwdHoriz * ((2.0 + 2.5 * rng.uniform()) * splashScale));
            randomUnitQuat(rng, fw.quatBodyToEcef);
            fw.massKg = 100.0;
            fw.areaM2 = 12.0;
            const double r = std::clamp((4.2 + 2.4 * rng.uniform()) * splashScale, 0.28, 22.0);
            fw.halfExtentsM[0] = r; fw.halfExtentsM[1] = r; fw.halfExtentsM[2] = 0.6;
            fw.inWater = true;
            fw.grounded = true;
            fw.temperatureK = 288.0;
            fw.smokeIntensity = (i < 3) ? 0.54 : (0.32 + 0.16 * rng.uniform());
            fw.maxAgeS = (8.0 + 4.0 * rng.uniform()) * std::clamp(std::sqrt(splashScale), 0.40, 1.4);
        }
    } else if (steepLandDive || (in.isSteelDeck && !in.deformOnly)) {
        const double fuelScale = hasFuel ? std::clamp(std::cbrt(std::max(in.fireballKg + in.poolKg, 1.0) / 1500.0), 0.22, 2.6) : 0.0;
        const double craterScale = hasFuel ? std::clamp(0.45 * sScale + 0.55 * fuelScale, 0.22, 2.8) : 0.0;
        const double dustScale = std::clamp(0.45 * sScale + 0.55 * mScale, 0.06, 2.8);
        // 1) Irregular charred burn mark / crater floor aligned strictly to surface normal (locked to moving carrier deck when on a carrier!).
        if (hasFuel && craterScale > 0.05) {
            const int nScorch = in.isSteelDeck ? 6 : 8;
            for (int i = 0; i < nScorch; ++i) {
                auto& sc = allocate(ipc::DebrisArchetypeV1::SplashPlume);
                sc.ownerVehicleId = in.ownerVehicleId;
                sc.partTag = ipc::DebrisPartTagV1::ScorchMark;
                const double ang = (static_cast<double>(i) / static_cast<double>(nScorch)) * 2.0 * kPi + (rng.uniform() - 0.5) * 0.4;
                const V3 radial = t1 * std::cos(ang) + t2 * std::sin(ang);
                const double off = (i == 0) ? 0.0 : ((2.6 + 4.8 * rng.uniform()) * craterScale);
                const V3 scPos = pos + radial * off + normal * 0.18;
                store(sc.positionEcef, scPos);
                store(sc.velocityEcef, in.carrier ? carrierBaseVel : radial);
                surfaceFrameQuat(radial, normal, sc.quatBodyToEcef);
                sc.massKg = 100.0;
                sc.areaM2 = 18.0;
                const double r = std::clamp(((i == 0) ? 8.2 : (4.8 + 3.2 * rng.uniform())) * craterScale, 0.8, in.isSteelDeck ? 14.0 : 30.0);
                sc.halfExtentsM[0] = r * 1.25; sc.halfExtentsM[1] = r; sc.halfExtentsM[2] = 0.25;
                sc.grounded = true;
                sc.temperatureK = 350.0;
                sc.smokeIntensity = 0.90;
                sc.maxAgeS = in.isSteelDeck ? 60.0 : 35.0;
                if (in.isSteelDeck && in.carrier != nullptr) {
                    attachBodyToCarrierDeck(sc, *in.carrier, scPos, carrierBaseVel, sc.quatBodyToEcef, true, 0.14);
                }
            }
        }
        // 1b) On a moving steel carrier flight deck: anchor 3 charred burning JP-5 wreckage cores directly on deck
        //     so fire, black soot plumes, and glowing scorched wreckage ride 100% locked with the steaming ship!
        if (in.isSteelDeck && in.carrier != nullptr && hasFuel && !isMicro) {
            const V3 afterRel = after - carrierBaseVel;
            const V3 slideRel = afterRel - normal * dot(afterRel, normal);
            const double slideSpd = std::min(length(slideRel), 28.0);
            const V3 slideDir = (slideSpd > 0.5) ? (slideRel * (1.0 / length(slideRel))) : fwdHoriz;
            for (int i = 0; i < 3; ++i) {
                auto& bc = allocate(ipc::DebrisArchetypeV1::BurningChunk);
                bc.ownerVehicleId = in.ownerVehicleId;
                bc.partTag = static_cast<ipc::DebrisPartTagV1>(
                    static_cast<std::uint8_t>(ipc::DebrisPartTagV1::VoronoiShard0) + (i % 3));
                const double ang = (static_cast<double>(i) / 3.0) * 2.0 * kPi + 0.4;
                const V3 radial = t1 * std::cos(ang) + t2 * std::sin(ang);
                const V3 bcPos = pos + radial * ((i == 0) ? 0.0 : (2.2 + 1.8 * rng.uniform()) * std::clamp(sScale, 0.5, 1.8)) + normal * 0.35;
                const V3 bcVel = carrierBaseVel + slideDir * (slideSpd * (0.20 + 0.25 * rng.uniform()));
                store(bc.positionEcef, bcPos);
                store(bc.velocityEcef, bcVel);
                surfaceFrameQuat(slideDir, normal, bc.quatBodyToEcef);
                bc.massKg = 120.0 * mScale;
                bc.halfExtentsM[0] = std::clamp((1.15 - 0.15 * i) * sScale, 0.45, 2.4);
                bc.halfExtentsM[1] = std::clamp((0.85 - 0.10 * i) * sScale, 0.35, 1.8);
                bc.halfExtentsM[2] = std::clamp(0.28 * sScale, 0.14, 0.65);
                bc.areaM2 = 2.0 * bc.halfExtentsM[0] * bc.halfExtentsM[1];
                bc.burning = true;
                bc.fuelRemainingKg = std::clamp(in.poolKg * 0.22, 18.0, 220.0);
                bc.burnRateKgS = std::clamp(bc.fuelRemainingKg / 36.0, 0.7, 3.5);
                bc.temperatureK = 1650.0;
                bc.smokeIntensity = 0.96;
                bc.maxAgeS = 45.0 + 12.0 * rng.uniform();
                attachBodyToCarrierDeck(bc, *in.carrier, bcPos, bcVel, bc.quatBodyToEcef, true,
                                        std::max(bc.halfExtentsM[2], 0.20));
            }
        }
        // 2) Continuous overlapping shockwave dust skirt hugging the ground/mountainside
        //    (NEVER emit fake granite/soil dirt dust on a steel aircraft carrier flight deck!).
        const int dustCount = in.isSteelDeck ? 0 : (isMicro ? 4 : 14);
        for (int i = 0; i < dustCount; ++i) {
            auto& d = allocate(ipc::DebrisArchetypeV1::SplashPlume);
            d.ownerVehicleId = in.ownerVehicleId;
            d.partTag = ipc::DebrisPartTagV1::DustPlume;
            const double ang = (static_cast<double>(i) / static_cast<double>(dustCount)) * 2.0 * kPi + (rng.uniform() - 0.5) * 0.22;
            const V3 radial = t1 * std::cos(ang) + t2 * std::sin(ang);
            const double velScale = std::clamp(dustScale, 0.05, 2.2);
            store(d.positionEcef, pos + radial * ((3.2 + 3.2 * rng.uniform()) * dustScale) + normal * ((1.0 + 1.0 * rng.uniform()) * dustScale));
            store(d.velocityEcef, radial * ((6.5 + 7.5 * rng.uniform()) * velScale) + normal * ((1.2 + 2.2 * rng.uniform()) * velScale));
            randomUnitQuat(rng, d.quatBodyToEcef);
            d.massKg = 28.0;
            d.areaM2 = 5.0;
            const double r = std::clamp((4.4 + 2.0 * rng.uniform()) * dustScale, 0.14, 16.0);
            d.halfExtentsM[0] = r; d.halfExtentsM[1] = r; d.halfExtentsM[2] = r;
            d.temperatureK = dustTempK;
            d.smokeIntensity = rock ? 0.72 : 0.65;
            d.maxAgeS = (3.8 + 1.6 * rng.uniform()) * std::clamp(std::sqrt(dustScale), 0.35, 1.5);
        }
        // 3) Incandescent crater / HY-100 steel impact sparks showering out of the impact!
        const int sparkCount = isMicro ? 4 : (in.isSteelDeck ? 52 : (hasFuel ? 44 : (rock ? 18 : 12)));
        for (int i = 0; i < sparkCount; ++i) {
            auto& sp = allocate(ipc::DebrisArchetypeV1::SparkEmber);
            sp.ownerVehicleId = in.ownerVehicleId;
            const double ang = 2.0 * kPi * rng.uniform();
            const V3 radial = t1 * std::cos(ang) + t2 * std::sin(ang);
            store(sp.positionEcef, pos + radial * ((0.8 + 3.2 * rng.uniform()) * dustScale) + normal * ((1.0 + 2.0 * rng.uniform()) * dustScale));
            const double vMul = isMicro ? 0.25 : std::clamp(inSpeed / 180.0, 0.45, 1.4);
            store(sp.velocityEcef, carrierBaseVel + normal * ((14.0 + 28.0 * rng.uniform()) * vMul) + radial * ((12.0 + 28.0 * rng.uniform()) * vMul));
            randomUnitQuat(rng, sp.quatBodyToEcef);
            sp.massKg = 0.07;
            sp.areaM2 = 0.01;
            sp.halfExtentsM[0] = 0.44 * sparkScale; sp.halfExtentsM[1] = 0.075 * sparkScale; sp.halfExtentsM[2] = 0.075 * sparkScale;
            sp.burning = true;
            sp.temperatureK = 2500.0;
            sp.smokeIntensity = 0.0;
            sp.maxAgeS = (1.6 + 2.2 * rng.uniform()) * std::clamp(std::sqrt(sScale), 0.30, 1.3);
        }
    } else {
        // Shallow ground / hillside belly-slide crash: scaled soil/rock dust ejecta + scraping sparks!
        const double dustScale = std::clamp(0.45 * sScale + 0.55 * mScale, 0.04, 2.8) * (in.deformOnly ? 0.65 : 1.0);
        const double velScale = std::clamp(dustScale, 0.04, 2.0) * (in.deformOnly ? std::clamp(inSpeed / 40.0, 0.25, 0.70) : 1.0);
        const int dustCount = in.isSteelDeck ? 0 : (in.deformOnly ? (isMicro ? 2 : 7) : (isMicro ? 3 : 16));
        for (int i = 0; i < dustCount; ++i) {
            auto& d = allocate(ipc::DebrisArchetypeV1::SplashPlume);
            d.ownerVehicleId = in.ownerVehicleId;
            d.partTag = ipc::DebrisPartTagV1::DustPlume;
            const double ang = 2.0 * kPi * rng.uniform();
            const V3 radial = t1 * std::cos(ang) + t2 * std::sin(ang);
            store(d.positionEcef, pos + radial * ((1.5 + 4.5 * rng.uniform()) * dustScale) + normal * ((0.5 + 1.2 * rng.uniform()) * dustScale));
            store(d.velocityEcef, after * (isMicro ? 0.05 : (0.18 + 0.22 * rng.uniform())) +
                                      normal * ((3.5 + 7.5 * rng.uniform()) * velScale) +
                                      radial * ((3.0 + 7.0 * rng.uniform()) * velScale));
            randomUnitQuat(rng, d.quatBodyToEcef);
            d.massKg = 25.0;
            d.areaM2 = 5.0;
            const double r = std::clamp((2.6 + 2.6 * rng.uniform()) * dustScale, 0.10, 14.0);
            d.halfExtentsM[0] = r; d.halfExtentsM[1] = r; d.halfExtentsM[2] = r;
            d.temperatureK = dustTempK;
            d.smokeIntensity = in.deformOnly ? 0.50 : 0.75;
            d.maxAgeS = (3.8 + 2.6 * rng.uniform()) * std::clamp(std::sqrt(dustScale), 0.28, 1.4);
        }
        const int sparkCount = (in.deformOnly && !in.isSteelDeck) || isMicro ? 0 : (in.massKg < 50.0 ? 6 : 24);
        for (int i = 0; i < sparkCount; ++i) {
            auto& sp = allocate(ipc::DebrisArchetypeV1::SparkEmber);
            sp.ownerVehicleId = in.ownerVehicleId;
            const double ang = 2.0 * kPi * rng.uniform();
            const V3 radial = t1 * std::cos(ang) + t2 * std::sin(ang);
            store(sp.positionEcef, pos + radial * ((1.0 + 3.0 * rng.uniform()) * dustScale) + normal * (0.8 * dustScale));
            store(sp.velocityEcef, carrierBaseVel + (after - carrierBaseVel) * (0.45 + 0.40 * rng.uniform()) + normal * (6.0 + 18.0 * rng.uniform()) + radial * (8.0 + 22.0 * rng.uniform()));
            randomUnitQuat(rng, sp.quatBodyToEcef);
            sp.massKg = 0.06;
            sp.areaM2 = 0.01;
            sp.halfExtentsM[0] = 0.38 * sparkScale; sp.halfExtentsM[1] = 0.06 * sparkScale; sp.halfExtentsM[2] = 0.06 * sparkScale;
            sp.burning = true;
            sp.temperatureK = 2400.0;
            sp.smokeIntensity = 0.0;
            sp.maxAgeS = (1.2 + 1.8 * rng.uniform()) * std::clamp(std::sqrt(sScale), 0.35, 1.3);
        }
    }
    (void)afterSpeed;
}

void DebrisField::spawnMunitionCrater(const MunitionCraterSpawn& in, Rng& rng) {
    const V3 pos = v3(in.positionEcef);
    const V3 normal = length(v3(in.normalEcef)) > 0.5 ? normalized(v3(in.normalEcef)) : V3{0.0, 0.0, 1.0};
    V3 t1, t2;
    orthonormalBasis(normal, t1, t2);
    const double tntKg = std::max(in.tntKg, 0.5);
    // Normalize scale to a 500-lb Mk 82 (~89 kg TNT eq -> scale = 1.0).
    const double craterScale = std::clamp(std::cbrt(tntKg / 89.0), 0.28, 2.8);
    const bool water = (in.surface == ms::damage::SurfaceKind::Water);
    const bool rock = (in.surface == ms::damage::SurfaceKind::Rock);
    const double dustTempK = rock ? 345.0 : 300.0;

    if (water) {
        // Towering central ocean geyser + ring curtains + expanding seafoam collar (zero fire/scorch over water).
        auto& core = allocate(ipc::DebrisArchetypeV1::SplashPlume);
        core.ownerVehicleId = in.ownerVehicleId;
        core.partTag = ipc::DebrisPartTagV1::Generic;
        store(core.positionEcef, pos + normal * 1.2);
        store(core.velocityEcef, {0.0, 0.0, 0.0});
        randomUnitQuat(rng, core.quatBodyToEcef);
        core.massKg = 120.0;
        core.areaM2 = 16.0;
        core.halfExtentsM[0] = std::clamp(4.2 * craterScale, 1.0, 16.0);
        core.halfExtentsM[1] = std::clamp(34.0 * craterScale, 8.0, 72.0);
        core.halfExtentsM[2] = 2.0 * craterScale;
        core.inWater = true;
        core.grounded = true;
        core.temperatureK = 288.0;
        core.smokeIntensity = 0.92;
        core.maxAgeS = (3.4 + 1.1 * rng.uniform()) * std::clamp(std::sqrt(craterScale), 0.65, 1.5);

        for (int i = 0; i < 5; ++i) {
            auto& jet = allocate(ipc::DebrisArchetypeV1::SplashPlume);
            jet.ownerVehicleId = in.ownerVehicleId;
            jet.partTag = ipc::DebrisPartTagV1::Generic;
            const double ang = (static_cast<double>(i) / 5.0) * 2.0 * kPi + (rng.uniform() - 0.5) * 0.3;
            const V3 radial = t1 * std::cos(ang) + t2 * std::sin(ang);
            store(jet.positionEcef, pos + radial * (2.6 * craterScale) + normal * 0.8);
            store(jet.velocityEcef, radial * ((5.0 + 4.0 * rng.uniform()) * craterScale));
            randomUnitQuat(rng, jet.quatBodyToEcef);
            jet.massKg = 80.0;
            jet.areaM2 = 10.0;
            jet.halfExtentsM[0] = std::clamp((2.8 + 1.0 * rng.uniform()) * craterScale, 0.8, 12.0);
            jet.halfExtentsM[1] = std::clamp((18.0 + 9.0 * rng.uniform()) * craterScale, 5.0, 48.0);
            jet.halfExtentsM[2] = 1.4 * craterScale;
            jet.inWater = true;
            jet.grounded = true;
            jet.temperatureK = 288.0;
            jet.smokeIntensity = 0.82;
            jet.maxAgeS = (2.6 + 0.9 * rng.uniform()) * std::clamp(std::sqrt(craterScale), 0.60, 1.4);
        }
        for (int i = 0; i < 6; ++i) {
            auto& fw = allocate(ipc::DebrisArchetypeV1::SplashPlume);
            fw.ownerVehicleId = in.ownerVehicleId;
            fw.partTag = ipc::DebrisPartTagV1::FoamWake;
            const double ang = (static_cast<double>(i) / 6.0) * 2.0 * kPi + (rng.uniform() - 0.5) * 0.35;
            const V3 radial = t1 * std::cos(ang) + t2 * std::sin(ang);
            store(fw.positionEcef, pos + radial * (1.8 * craterScale) + normal * 0.35);
            store(fw.velocityEcef, radial * ((4.0 + 4.5 * rng.uniform()) * craterScale));
            randomUnitQuat(rng, fw.quatBodyToEcef);
            fw.massKg = 90.0;
            fw.areaM2 = 12.0;
            const double r = std::clamp((4.5 + 2.2 * rng.uniform()) * craterScale, 1.2, 22.0);
            fw.halfExtentsM[0] = r; fw.halfExtentsM[1] = r; fw.halfExtentsM[2] = 0.5;
            fw.inWater = true;
            fw.grounded = true;
            fw.temperatureK = 288.0;
            fw.smokeIntensity = 0.48;
            fw.maxAgeS = 9.5 + 4.0 * rng.uniform();
        }
        return;
    }

    // 1. Persistent terrain-slope-aligned scorched blast crater floor + radiating scorch petals (90 s persistence).
    for (int i = 0; i < 6; ++i) {
        auto& sc = allocate(ipc::DebrisArchetypeV1::SplashPlume);
        sc.ownerVehicleId = in.ownerVehicleId;
        sc.partTag = ipc::DebrisPartTagV1::ScorchMark;
        const double ang = (static_cast<double>(i) / 5.0) * 2.0 * kPi + (rng.uniform() - 0.5) * 0.45;
        const V3 radial = t1 * std::cos(ang) + t2 * std::sin(ang);
        const double off = (i == 0) ? 0.0 : ((2.2 + 3.0 * rng.uniform()) * craterScale);
        store(sc.positionEcef, pos + radial * off + normal * 0.16);
        store(sc.velocityEcef, radial);
        surfaceFrameQuat(radial, normal, sc.quatBodyToEcef);
        sc.massKg = 100.0;
        sc.areaM2 = 16.0;
        const double r = std::clamp(((i == 0) ? 6.8 : (3.8 + 2.4 * rng.uniform())) * craterScale, 1.2, 24.0);
        sc.halfExtentsM[0] = (i == 0) ? r : (r * 1.35);
        sc.halfExtentsM[1] = r;
        sc.halfExtentsM[2] = 0.20;
        sc.grounded = true;
        sc.temperatureK = 360.0;
        sc.smokeIntensity = 0.92;
        sc.maxAgeS = 90.0;
    }

    // 2. Inverted-cone soil/rock dust ejecta curtain + shockwave ground skirt.
    const int dustCount = 12;
    for (int i = 0; i < dustCount; ++i) {
        auto& d = allocate(ipc::DebrisArchetypeV1::SplashPlume);
        d.ownerVehicleId = in.ownerVehicleId;
        d.partTag = ipc::DebrisPartTagV1::DustPlume;
        const double ang = (static_cast<double>(i) / static_cast<double>(dustCount)) * 2.0 * kPi + (rng.uniform() - 0.5) * 0.25;
        const V3 radial = t1 * std::cos(ang) + t2 * std::sin(ang);
        const bool upperPlume = (i % 3 == 0);
        store(d.positionEcef, pos + radial * ((1.5 + 3.2 * rng.uniform()) * craterScale) + normal * ((0.8 + 1.8 * rng.uniform()) * craterScale));
        store(d.velocityEcef, radial * ((upperPlume ? 4.0 : 8.5) + 6.0 * rng.uniform()) * craterScale +
                                  normal * ((upperPlume ? 11.0 : 2.8) + 6.5 * rng.uniform()) * craterScale);
        randomUnitQuat(rng, d.quatBodyToEcef);
        d.massKg = 25.0;
        d.areaM2 = 5.0;
        const double r = std::clamp((3.2 + 2.2 * rng.uniform()) * craterScale, 0.7, 15.0);
        d.halfExtentsM[0] = r; d.halfExtentsM[1] = r; d.halfExtentsM[2] = r;
        d.temperatureK = dustTempK;
        d.smokeIntensity = rock ? 0.78 : 0.72;
        d.maxAgeS = (5.0 + 3.0 * rng.uniform()) * std::clamp(std::sqrt(craterScale), 0.60, 1.5);
    }

    // 3. Ballistic soil clods / rock fragments / munition casing shards arcing out along the crater rim cone.
    const int ejectaCount = 8;
    for (int i = 0; i < ejectaCount; ++i) {
        auto& sh = allocate(ipc::DebrisArchetypeV1::PanelShard);
        sh.ownerVehicleId = in.ownerVehicleId;
        sh.partTag = static_cast<ipc::DebrisPartTagV1>(static_cast<std::uint8_t>(ipc::DebrisPartTagV1::VoronoiShard0) + (i % 6));
        const double ang = (static_cast<double>(i) / static_cast<double>(ejectaCount)) * 2.0 * kPi + (rng.uniform() - 0.5) * 0.4;
        const V3 radial = t1 * std::cos(ang) + t2 * std::sin(ang);
        const double elevRad = (0.72 + 0.55 * rng.uniform()); // ~41..73 deg ballistic crater cone
        const V3 launchDir = normalized(radial * std::cos(elevRad) + normal * std::sin(elevRad));
        const double spd = (18.0 + 26.0 * rng.uniform()) * std::clamp(std::sqrt(craterScale), 0.55, 1.6);
        store(sh.positionEcef, pos + radial * (0.8 * craterScale) + normal * (0.65 * craterScale));
        store(sh.velocityEcef, launchDir * spd);
        randomUnitQuat(rng, sh.quatBodyToEcef);
        sh.omegaBodyRadS[0] = (rng.uniform() - 0.5) * 14.0;
        sh.omegaBodyRadS[1] = (rng.uniform() - 0.5) * 14.0;
        sh.omegaBodyRadS[2] = (rng.uniform() - 0.5) * 14.0;
        sh.massKg = (4.0 + 10.0 * rng.uniform()) * craterScale;
        sh.halfExtentsM[0] = std::clamp((0.26 + 0.22 * rng.uniform()) * craterScale, 0.08, 0.95);
        sh.halfExtentsM[1] = sh.halfExtentsM[0] * (0.55 + 0.35 * rng.uniform());
        sh.halfExtentsM[2] = sh.halfExtentsM[0] * 0.35;
        sh.areaM2 = 2.0 * sh.halfExtentsM[0] * sh.halfExtentsM[1];
        sh.temperatureK = 650.0;
        sh.smokeIntensity = 0.0;
        sh.maxAgeS = 28.0 + 12.0 * rng.uniform();
        if (jolt_ && jolt_->initialized) registerJoltBody(sh);
    }

    // 4. Incandescent crater detonation sparks.
    const int sparkCount = 28;
    for (int i = 0; i < sparkCount; ++i) {
        auto& sp = allocate(ipc::DebrisArchetypeV1::SparkEmber);
        sp.ownerVehicleId = in.ownerVehicleId;
        const double ang = 2.0 * kPi * rng.uniform();
        const V3 radial = t1 * std::cos(ang) + t2 * std::sin(ang);
        store(sp.positionEcef, pos + radial * (0.6 + 2.2 * rng.uniform()) * craterScale + normal * (0.5 + 1.4 * rng.uniform()) * craterScale);
        store(sp.velocityEcef, normal * ((20.0 + 34.0 * rng.uniform()) * std::sqrt(craterScale)) +
                                  radial * ((14.0 + 28.0 * rng.uniform()) * std::sqrt(craterScale)));
        randomUnitQuat(rng, sp.quatBodyToEcef);
        sp.massKg = 0.07;
        sp.areaM2 = 0.01;
        sp.halfExtentsM[0] = 0.42 * std::clamp(craterScale, 0.5, 1.8);
        sp.halfExtentsM[1] = 0.07 * std::clamp(craterScale, 0.5, 1.8);
        sp.halfExtentsM[2] = 0.07 * std::clamp(craterScale, 0.5, 1.8);
        sp.burning = true;
        sp.temperatureK = 2600.0;
        sp.smokeIntensity = 0.0;
        sp.maxAgeS = 1.4 + 2.0 * rng.uniform();
    }

    // 5. Grounded residual burning crater core (smoldering charred embers + rising dark smoke for 45..65 s).
    const int burnCores = (tntKg >= 30.0) ? 3 : 2;
    for (int i = 0; i < burnCores; ++i) {
        auto& bc = allocate(ipc::DebrisArchetypeV1::BurningChunk);
        bc.ownerVehicleId = in.ownerVehicleId;
        bc.partTag = static_cast<ipc::DebrisPartTagV1>(static_cast<std::uint8_t>(ipc::DebrisPartTagV1::VoronoiShard0) + (i % 3));
        const double ang = (static_cast<double>(i) / static_cast<double>(burnCores)) * 2.0 * kPi + 0.5;
        const V3 radial = t1 * std::cos(ang) + t2 * std::sin(ang);
        const double rOff = (i == 0) ? 0.0 : (1.15 * craterScale);
        store(bc.positionEcef, pos + radial * rOff + normal * (0.24 * craterScale));
        store(bc.velocityEcef, {0.0, 0.0, 0.0});
        surfaceFrameQuat(radial, normal, bc.quatBodyToEcef);
        bc.massKg = 45.0 * craterScale;
        bc.halfExtentsM[0] = std::clamp((0.85 - 0.12 * i) * craterScale, 0.38, 2.2);
        bc.halfExtentsM[1] = std::clamp((0.62 - 0.08 * i) * craterScale, 0.30, 1.6);
        bc.halfExtentsM[2] = std::clamp(0.22 * craterScale, 0.10, 0.65);
        bc.areaM2 = 2.0 * bc.halfExtentsM[0] * bc.halfExtentsM[1];
        bc.grounded = true;
        bc.burning = true;
        bc.fuelRemainingKg = std::clamp(tntKg * 0.30, 8.0, 120.0);
        bc.burnRateKgS = bc.fuelRemainingKg / (48.0 + 12.0 * rng.uniform());
        bc.temperatureK = 1480.0;
        bc.smokeIntensity = 0.88;
        bc.maxAgeS = 50.0 + 15.0 * rng.uniform();
        if (jolt_ && jolt_->initialized) registerJoltBody(bc);
    }
}

void DebrisField::spawnPilotEjection(const PilotEjectionSpawn& in, Rng& rng) {
    const V3 origin = v3(in.positionEcef);
    const V3 parentVel = v3(in.velocityEcef);
    const V3 fwdBody = normalized(mulMat3(in.rotationBodyToEcef, {1.0, 0.0, 0.0}));
    const V3 upBody = normalized(mulMat3(in.rotationBodyToEcef, {0.0, 0.0, -1.0}));
    const V3 cockpitPos = origin + mulMat3(in.rotationBodyToEcef, v3(in.cockpitOffsetBodyM));

    // Bias ejection vector upward if aircraft was rolled/inverted so pilot clears cleanly above wreck.
    double lat = 0.0, lon = 0.0, altM = 0.0;
    ms::damage::geodetic(cockpitPos, lat, lon, altM);
    const V3 zenith{std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat)};
    const V3 ejectUp = (dot(upBody, zenith) > -0.15) ? normalized(upBody * 0.80 + zenith * 0.20)
                                                     : normalized(upBody * 0.35 + zenith * 0.85);

    // Full 5-layer U.S. Standard Atmosphere 1976 / ICAO Doc 7488 density/pressure/temperature helper
    // (0-11 km troposphere -6.5 K/km, 11-20 km lower stratosphere isothermal, 20-32 km +1.0 K/km, 32-47 km +2.8 K/km).
    auto isa5Layer = [](double altIn, double tSlIn, double pSlIn,
                        double& rhoOut, double& pressRatioOut, double& ambKOut) noexcept {
        constexpr double kR = 287.05287;
        const double h = std::isfinite(altIn) ? std::clamp(altIn, -500.0, 47000.0) : 0.0;
        const double dtOff = tSlIn - 288.15;
        auto evalLayer = [&](double h0, double h1, double t0, double p0, double lapse, double& tEnd, double& pEnd) noexcept {
            const double dh = std::max(0.0, h1 - h0);
            if (std::abs(lapse) < 1e-9) {
                tEnd = t0;
                pEnd = p0 * std::exp(-kG * dh / (kR * std::max(t0, 150.0)));
            } else {
                tEnd = std::max(150.0, t0 + lapse * dh);
                pEnd = p0 * std::pow(tEnd / std::max(t0, 150.0), -kG / (lapse * kR));
            }
        };
        double tCur = std::max(180.0, tSlIn);
        double pCur = pSlIn;
        if (h <= 11000.0) {
            evalLayer(0.0, h, tCur, pCur, -0.0065, tCur, pCur);
        } else {
            evalLayer(0.0, 11000.0, tCur, pCur, -0.0065, tCur, pCur);
            if (h <= 20000.0) {
                evalLayer(11000.0, h, tCur, pCur, 0.0, tCur, pCur);
            } else {
                evalLayer(11000.0, 20000.0, tCur, pCur, 0.0, tCur, pCur);
                // Stratospheric inversion layers (20-32 km: +1.0 K/km; 32-47 km: +2.8 K/km)
                const double t20 = std::max(180.0, 216.65 + dtOff * 0.25);
                if (h <= 32000.0) {
                    evalLayer(20000.0, h, t20, pCur, +0.0010, tCur, pCur);
                } else {
                    evalLayer(20000.0, 32000.0, t20, pCur, +0.0010, tCur, pCur);
                    evalLayer(32000.0, h, tCur, pCur, +0.0028, tCur, pCur);
                }
            }
        }
        ambKOut = tCur;
        pCur = std::max(pCur, 10.0);
        pressRatioOut = pCur / 101325.0;
        rhoOut = std::max(1e-4, pCur / (kR * std::max(tCur, 150.0)));
    };

    double initRho = 1.225, initPr = 1.0, initAmb = 288.15;
    isa5Layer(altM, 288.15, 101325.0, initRho, initPr, initAmb);
    const double initTas = length(parentVel);
    const double initEas = initTas * std::sqrt(initRho / 1.225);
    // MIL-S-9479 / ACES II (USAF T.O. 11A-1-63) mode selection:
    //   Mode 1: EAS < 250 KEAS (128.6 m/s) AND alt < 15,000 ft (4,572 m MSL) -> immediate main recovery canopy
    //   Mode 2: EAS >= 250 KEAS AND alt < 15,000 ft -> hemisflo drogue deceleration before main canopy
    //   Mode 3: alt >= 15,000 ft (4,572 m MSL) -> drogue-stabilized free-fall until barostatic aneroid < 15,000 ft
    constexpr double kMode2EasMs = 128.611; // 250 KEAS
    constexpr double kMode3AltM = 4572.0;   // 15,000 ft MSL barostatic aneroid
    const std::uint8_t acMode = (altM >= kMode3AltM) ? 3u : ((initEas >= kMode2EasMs) ? 2u : 1u);

    // 1. Jettisoned cockpit canopy (EjectionCanopy): blasts up and aft, tumbling clear.
    {
        auto& can = allocate(ipc::DebrisArchetypeV1::EjectionCanopy);
        can.ownerVehicleId = in.ownerVehicleId;
        can.partTag = ipc::DebrisPartTagV1::Generic;
        store(can.positionEcef, cockpitPos + ejectUp * 0.55);
        store(can.velocityEcef, parentVel + ejectUp * 11.5 - fwdBody * 6.5);
        mat3ToQuat(in.rotationBodyToEcef, can.quatBodyToEcef);
        can.omegaBodyRadS[0] = 0.7 + 0.6 * (rng.uniform() - 0.5);
        can.omegaBodyRadS[1] = 3.8 + 0.9 * rng.uniform();
        can.omegaBodyRadS[2] = 0.4 * (rng.uniform() - 0.5);
        can.massKg = 45.0;
        can.areaM2 = 1.6;
        can.halfExtentsM[0] = 1.15;
        can.halfExtentsM[1] = 0.48;
        can.halfExtentsM[2] = 0.28;
        can.temperatureK = 300.0;
        can.smokeIntensity = 0.0;
        can.maxAgeS = 38.0;
    }

    // 2. Rocket-propelled ejection seat (EjectionSeat): CKU-5/A catapult + 0.32 s STAPAC sustaining rocket along ejectUp.
    {
        auto& seat = allocate(ipc::DebrisArchetypeV1::EjectionSeat);
        seat.ownerVehicleId = in.ownerVehicleId;
        seat.partTag = ipc::DebrisPartTagV1::Generic;
        store(seat.positionEcef, cockpitPos + ejectUp * 0.25);
        store(seat.velocityEcef, parentVel + ejectUp * 16.0);
        store(seat.ejectThrustDirEcef, ejectUp);
        seat.ejectionMode = acMode;
        mat3ToQuat(in.rotationBodyToEcef, seat.quatBodyToEcef);
        seat.omegaBodyRadS[0] = 0.3 * (rng.uniform() - 0.5);
        seat.omegaBodyRadS[1] = 1.4;
        seat.omegaBodyRadS[2] = 0.2 * (rng.uniform() - 0.5);
        seat.massKg = 95.0;
        seat.areaM2 = 0.90;
        seat.halfExtentsM[0] = 0.36;
        seat.halfExtentsM[1] = 0.34;
        seat.halfExtentsM[2] = 0.62;
        seat.burning = true;
        seat.fuelRemainingKg = 1.45;
        seat.burnRateKgS = 4.5; // ~0.32 s CKU-5/A + STAPAC rocket burn (~14.5 g, ~45 m/s delta-V)
        seat.temperatureK = 2250.0;
        seat.smokeIntensity = 0.95;
        seat.maxAgeS = 48.0;
    }

    // 3. Pilot + ACES II Mode 1/2/3 recovery sequence (EjectionParachute).
    {
        auto& chute = allocate(ipc::DebrisArchetypeV1::EjectionParachute);
        chute.ownerVehicleId = in.ownerVehicleId;
        chute.partTag = ipc::DebrisPartTagV1::Generic;
        store(chute.positionEcef, cockpitPos + ejectUp * 0.45);
        store(chute.velocityEcef, parentVel + ejectUp * 16.5);
        store(chute.ejectThrustDirEcef, ejectUp);
        chute.ejectionMode = acMode;
        chute.mainDeployAgeS = -1.0;
        surfaceFrameQuat(fwdBody, zenith, chute.quatBodyToEcef);
        chute.massKg = 92.0;
        chute.areaM2 = 28.0; // inflated main recovery canopy area
        chute.halfExtentsM[0] = 0.45;
        chute.halfExtentsM[1] = 0.45;
        chute.halfExtentsM[2] = 0.85;
        chute.burning = false;
        chute.temperatureK = 305.0;
        chute.smokeIntensity = 0.0;
        chute.maxAgeS = (acMode == 3u) ? 420.0 : 180.0;
    }
}

void DebrisField::spawnSlideSparks(const SlideSparkSpawn& in, Rng& rng) {
    const V3 pos = v3(in.positionEcef);
    const V3 vel = v3(in.velocityEcef);
    const V3 normal = normalized(v3(in.normalEcef));
    const double speed = length(vel);
    if (!(speed > 4.0) || in.massKg < 25.0) return; // tiny plastic/carbon drones don't carve supersonic jet skid furrows
    V3 t1, t2;
    orthonormalBasis(normal, t1, t2);
    const V3 fwd = normalized(vel - normal * dot(vel, normal));
    const V3 sideDir = normalized(cross(normal, fwd));
    const bool water = (in.surface == ms::damage::SurfaceKind::Water);
    const bool rock = (in.surface == ms::damage::SurfaceKind::Rock);
    const double sScale = std::clamp(in.sizeScale, 0.25, 3.8);
    const double sparkScale = std::clamp(sScale, 0.35, 1.8);

    if (water) {
        for (int i = 0; i < 4; ++i) {
            auto& p = allocate(ipc::DebrisArchetypeV1::SplashPlume);
            p.ownerVehicleId = in.ownerVehicleId;
            p.partTag = (i == 0) ? ipc::DebrisPartTagV1::FoamWake : ipc::DebrisPartTagV1::Generic;
            const double side = (rng.uniform() - 0.5) * 4.5 * sScale;
            store(p.positionEcef, pos + sideDir * side + normal * (i == 0 ? 0.4 : 1.2 * sScale));
            store(p.velocityEcef, vel * 0.25 + normal * (i == 0 ? 0.0 : (7.0 + 0.18 * speed * rng.uniform())) + sideDir * (side * 2.5));
            randomUnitQuat(rng, p.quatBodyToEcef);
            p.massKg = 25.0;
            p.areaM2 = 3.0;
            const double r = std::clamp(((i == 0) ? 3.5 : (1.8 + 1.6 * rng.uniform())) * sScale, 0.5, 16.0);
            p.halfExtentsM[0] = r; p.halfExtentsM[1] = r; p.halfExtentsM[2] = r;
            p.inWater = true;
            p.grounded = (i == 0);
            p.temperatureK = 288.0;
            p.smokeIntensity = 0.80;
            p.maxAgeS = (i == 0) ? 7.0 : (2.2 + 1.4 * rng.uniform());
        }
        return;
    }

    // Ground / rocky slope / steel flight deck belly-slide:
    // 1) Incandescent belly-friction sparks spraying aft & sideways
    const double sparkThreshMs = in.isSteelDeck ? 8.0 : 24.0;
    const int nSparks = (in.suppressSparks || speed < sparkThreshMs) ? 0 : (in.isSteelDeck ? 10 : (rock ? 8 : 6));
    const V3 carrierBaseVel = in.carrier ? v3(in.carrier->velocityEcefMs) : V3{};
    for (int i = 0; i < nSparks; ++i) {
        auto& sp = allocate(ipc::DebrisArchetypeV1::SparkEmber);
        sp.ownerVehicleId = in.ownerVehicleId;
        const double side = (rng.uniform() - 0.5) * 2.2 * sScale;
        store(sp.positionEcef, pos + fwd * ((-1.0 + 2.5 * rng.uniform()) * sScale) + sideDir * side - normal * (0.65 * std::min(sScale, 2.2)));
        store(sp.velocityEcef, carrierBaseVel + (vel - carrierBaseVel) * (0.28 + 0.35 * rng.uniform()) +
                                   normal * (2.5 + 0.09 * speed * rng.uniform()) +
                                   sideDir * ((rng.uniform() - 0.5) * (6.0 + 0.14 * speed)));
        randomUnitQuat(rng, sp.quatBodyToEcef);
        sp.massKg = 0.04;
        sp.areaM2 = 0.008;
        sp.halfExtentsM[0] = 0.34 * sparkScale; sp.halfExtentsM[1] = 0.055 * sparkScale; sp.halfExtentsM[2] = 0.055 * sparkScale;
        sp.burning = true;
        sp.temperatureK = 2400.0;
        sp.smokeIntensity = 0.0;
        sp.maxAgeS = 0.55 + 0.85 * rng.uniform();
    }
    // 2) Continuous overlapping soil/rock dust rooster-tail staggered along the skid path
    //    (NEVER emit dirt/rock dust on a steel carrier flight deck!).
    if (!in.isSteelDeck) {
        const double stepSpanM = std::clamp(speed * 0.055, 1.5 * sScale, 10.0 * sScale);
        for (int i = 0; i < 3; ++i) {
            auto& d = allocate(ipc::DebrisArchetypeV1::SplashPlume);
            d.ownerVehicleId = in.ownerVehicleId;
            d.partTag = ipc::DebrisPartTagV1::DustPlume;
            const double frac = (static_cast<double>(i) + rng.uniform() * 0.65) / 3.0;
            const double sideOff = (rng.uniform() - 0.5) * 2.8 * sScale;
            store(d.positionEcef, pos - fwd * (1.2 * sScale + frac * stepSpanM) + sideDir * sideOff + normal * ((0.4 + 0.6 * rng.uniform()) * sScale));
            store(d.velocityEcef, vel * 0.14 + normal * ((2.0 + 3.2 * rng.uniform()) * std::clamp(sScale, 0.4, 2.0)) +
                                      sideDir * ((rng.uniform() - 0.5) * 4.2 * std::clamp(sScale, 0.4, 2.0)));
            randomUnitQuat(rng, d.quatBodyToEcef);
            d.massKg = 20.0;
            d.areaM2 = 4.5;
            const double r = std::clamp((3.2 + 2.2 * rng.uniform()) * std::clamp(sScale, 0.35, 2.6), 0.55, 13.5);
            d.halfExtentsM[0] = r; d.halfExtentsM[1] = r; d.halfExtentsM[2] = r;
            d.temperatureK = rock ? 345.0 : 300.0;
            d.smokeIntensity = 0.68;
            d.maxAgeS = 3.2 + 2.0 * rng.uniform();
        }
    }
    // 3) Skid furrow aligned strictly to terrain/slope/deck normal behind the fuselage (welded to moving carrier deck when on a carrier!).
    if (in.burning || speed >= (in.isSteelDeck ? 10.0 : 22.0)) {
        auto& sc = allocate(ipc::DebrisArchetypeV1::SplashPlume);
        sc.ownerVehicleId = in.ownerVehicleId;
        sc.partTag = ipc::DebrisPartTagV1::ScorchMark;
        const V3 scPos = pos - fwd * (2.5 * sScale) - normal * (0.65 * std::min(sScale, 2.2));
        store(sc.positionEcef, scPos);
        store(sc.velocityEcef, in.carrier ? carrierBaseVel : (fwd * 1.0));
        surfaceFrameQuat(fwd, normal, sc.quatBodyToEcef);
        sc.massKg = 100.0;
        sc.areaM2 = 8.0;
        const double scScale = std::clamp(sScale, 0.35, 2.8);
        sc.halfExtentsM[0] = 4.2 * scScale; sc.halfExtentsM[1] = 2.2 * scScale; sc.halfExtentsM[2] = 0.25;
        sc.grounded = true;
        sc.temperatureK = 320.0;
        sc.smokeIntensity = in.burning ? 0.82 : 0.42;
        sc.maxAgeS = in.isSteelDeck ? 50.0 : 25.0;
        if (in.isSteelDeck && in.carrier != nullptr) {
            attachBodyToCarrierDeck(sc, *in.carrier, scPos, carrierBaseVel, sc.quatBodyToEcef, true, 0.14);
        }
    }
}

void DebrisField::spawnWaterPlungeSplash(std::uint32_t ownerVehicleId, const double posEcef[3],
                                         const double velEcef[3], double massKg, double sizeScale, Rng& rng) {
    const V3 pos = v3(posEcef);
    const V3 vel = v3(velEcef);
    double lat = 0.0, lon = 0.0, alt = 0.0;
    ms::damage::geodetic(pos, lat, lon, alt);
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    const V3 up{cl * co, cl * so, sl};
    V3 t1, t2;
    orthonormalBasis(up, t1, t2);
    const V3 horiz = vel - up * dot(vel, up);
    const V3 fwdHoriz = length(horiz) > 0.5 ? normalized(horiz) : t1;
    const V3 sideHoriz = normalized(cross(up, fwdHoriz));

    const double spd = std::max(length(vel), 12.0);
    const double impactKE = std::max(massKg, 50.0) * spd * spd;
    constexpr double kRefFighterKE = 12000.0 * 120.0 * 120.0;
    const double splashScale = std::clamp(std::cbrt(impactKE / kRefFighterKE) * std::clamp(sizeScale, 0.45, 2.2), 0.28, 1.85);

    const int spireCount = 14;
    for (int i = 0; i < spireCount; ++i) {
        auto& p = allocate(ipc::DebrisArchetypeV1::SplashPlume);
        p.ownerVehicleId = ownerVehicleId;
        p.partTag = ipc::DebrisPartTagV1::Generic;
        const double ang = (static_cast<double>(i) / static_cast<double>(spireCount)) * 2.0 * kPi + (rng.uniform() - 0.5) * 0.35;
        const bool outer = (i >= 8);
        const double rad = (outer ? (3.5 + 3.8 * rng.uniform()) : (1.0 + 2.8 * rng.uniform())) * splashScale;
        const V3 radial = fwdHoriz * std::cos(ang) + sideHoriz * std::sin(ang);
        store(p.positionEcef, pos + radial * rad + up * (0.4 * splashScale));
        const double outDrift = (outer ? (3.5 + 4.5 * rng.uniform()) : (1.2 + 2.4 * rng.uniform())) * splashScale;
        store(p.velocityEcef, radial * outDrift + horiz * 0.15);
        randomUnitQuat(rng, p.quatBodyToEcef);
        p.massKg = 45.0 * splashScale;
        p.areaM2 = 5.0 * splashScale * splashScale;
        p.halfExtentsM[0] = std::clamp((3.0 + 1.8 * rng.uniform()) * splashScale, 0.8, 14.0);
        p.halfExtentsM[1] = std::clamp((outer ? (9.0 + 6.0 * rng.uniform()) : (16.0 + 11.0 * rng.uniform())) * splashScale, 3.0, 42.0);
        p.halfExtentsM[2] = std::max(0.5, 1.4 * splashScale);
        p.inWater = true;
        p.grounded = true;
        p.temperatureK = 288.0;
        p.smokeIntensity = 0.85;
        p.maxAgeS = (2.2 + 1.0 * rng.uniform()) * std::clamp(std::sqrt(splashScale), 0.55, 1.4);
    }
    for (int i = 0; i < 6; ++i) {
        auto& fw = allocate(ipc::DebrisArchetypeV1::SplashPlume);
        fw.ownerVehicleId = ownerVehicleId;
        fw.partTag = ipc::DebrisPartTagV1::FoamWake;
        const double ang = (static_cast<double>(i) / 6.0) * 2.0 * kPi + (rng.uniform() - 0.5) * 0.4;
        const V3 radial = fwdHoriz * std::cos(ang) + sideHoriz * std::sin(ang);
        store(fw.positionEcef, pos + radial * ((1.2 + 2.5 * rng.uniform()) * splashScale) + up * 0.35);
        store(fw.velocityEcef, radial * ((3.5 + 4.5 * rng.uniform()) * splashScale));
        randomUnitQuat(rng, fw.quatBodyToEcef);
        fw.massKg = 80.0;
        fw.areaM2 = 10.0;
        const double r = std::clamp((3.6 + 2.0 * rng.uniform()) * splashScale, 1.0, 16.0);
        fw.halfExtentsM[0] = r; fw.halfExtentsM[1] = r; fw.halfExtentsM[2] = 0.5;
        fw.inWater = true;
        fw.grounded = true;
        fw.temperatureK = 288.0;
        fw.smokeIntensity = 0.48;
        fw.maxAgeS = 8.0 + 3.5 * rng.uniform();
    }
}

void DebrisField::spawnScrapeSparks(const ScrapeSparkSpawn& in, Rng& rng) {
    if (in.wetSurface) return;
    const V3 pos = v3(in.positionEcef);
    const V3 vel = v3(in.velocityEcef);
    const V3 normal = length(v3(in.normalEcef)) > 0.5 ? normalized(v3(in.normalEcef)) : V3{0.0, 0.0, 1.0};
    const double speed = std::max(in.tangentSpeedMs, length(vel));
    if (!(in.frictionPowerW > 500.0) && !(speed > 5.0)) return;

    V3 t1, t2;
    orthonormalBasis(normal, t1, t2);
    V3 tang = vel - normal * dot(vel, normal);
    const V3 fwd = length(tang) > 1e-4 ? normalized(tang) : t1;
    const V3 sideDir = normalized(cross(normal, fwd));
    const double sScale = std::clamp(in.sizeScale, 0.15, 3.0);
    const double sparkScale = std::clamp(sScale, 0.25, 1.6);

    // Scale emitted spark streak count logarithmically with metallic frictional power (W).
    const double powerKw = std::max(in.frictionPowerW * 1e-3, 1.0);
    const int nSparks = std::clamp(static_cast<int>(2.0 + 2.2 * std::log10(powerKw + 1.0)), 2, 10);
    for (int i = 0; i < nSparks; ++i) {
        auto& sp = allocate(ipc::DebrisArchetypeV1::SparkEmber);
        sp.ownerVehicleId = in.ownerVehicleId;
        const double jitterSide = (rng.uniform() - 0.5) * 0.24 * sScale;
        const double trailBack = (0.04 + 0.24 * rng.uniform()) * sScale;
        store(sp.positionEcef, pos - fwd * trailBack + sideDir * jitterSide + normal * (0.04 + 0.08 * rng.uniform()));
        // Sparks trail strictly aft along the scraped surface with upward bounce and narrow lateral fanout (zero forward overshoot).
        const double ret = 0.14 + 0.36 * rng.uniform();
        const double upKick = 1.2 + (0.05 + 0.09 * rng.uniform()) * std::clamp(speed, 8.0, 180.0);
        const double sideKick = (rng.uniform() - 0.5) * (2.6 + 0.09 * std::clamp(speed, 8.0, 180.0));
        store(sp.velocityEcef, tang * ret + normal * upKick + sideDir * sideKick);
        randomUnitQuat(rng, sp.quatBodyToEcef);
        sp.massKg = 0.025;
        sp.areaM2 = 0.006;
        sp.halfExtentsM[0] = 0.26 * sparkScale;
        sp.halfExtentsM[1] = 0.045 * sparkScale;
        sp.halfExtentsM[2] = 0.045 * sparkScale;
        sp.burning = true;
        sp.temperatureK = 2200.0 + 350.0 * rng.uniform();
        sp.smokeIntensity = 0.0;
        sp.maxAgeS = 0.40 + 0.70 * rng.uniform();
    }

    if (in.spawnMetalFlakes) {
        const int nFlakes = std::clamp(static_cast<int>(1.0 + std::log10(powerKw + 1.0)), 1, 3);
        for (int i = 0; i < nFlakes; ++i) {
            auto& sh = allocate(ipc::DebrisArchetypeV1::PanelShard);
            sh.ownerVehicleId = in.ownerVehicleId;
            sh.partTag = static_cast<ipc::DebrisPartTagV1>(
                static_cast<std::uint8_t>(ipc::DebrisPartTagV1::VoronoiShard0) + (i % 6));
            store(sh.positionEcef, pos + normal * 0.15 + sideDir * ((rng.uniform() - 0.5) * 0.6 * sScale));
            store(sh.velocityEcef, vel * (0.45 + 0.30 * rng.uniform()) +
                                       normal * (3.0 + 8.0 * rng.uniform()) +
                                       sideDir * ((rng.uniform() - 0.5) * 14.0));
            randomUnitQuat(rng, sh.quatBodyToEcef);
            sh.omegaBodyRadS[0] = (rng.uniform() - 0.5) * 14.0;
            sh.omegaBodyRadS[1] = (rng.uniform() - 0.5) * 14.0;
            sh.omegaBodyRadS[2] = (rng.uniform() - 0.5) * 14.0;
            sh.massKg = std::clamp(0.4 + 1.6 * rng.uniform(), 0.2, 4.0) * sScale;
            sh.halfExtentsM[0] = std::clamp((0.12 + 0.14 * rng.uniform()) * sScale, 0.04, 0.45);
            sh.halfExtentsM[1] = std::clamp(sh.halfExtentsM[0] * 0.6, 0.03, 0.30);
            sh.halfExtentsM[2] = 0.025;
            sh.areaM2 = 2.0 * sh.halfExtentsM[0] * sh.halfExtentsM[1];
            sh.burning = false;
            sh.temperatureK = 650.0;
            sh.smokeIntensity = 0.05;
            sh.maxAgeS = 8.0 + 4.0 * rng.uniform();
            if (jolt_ && jolt_->initialized) registerJoltBody(sh);
        }
    }
}

void DebrisField::spawnHitBurst(const HitBurstSpawn& in, Rng& rng) {
    if (in.fragmentsStriking <= 0) return;
    const V3 pos = v3(in.positionEcef);
    const V3 vel = v3(in.velocityEcef);
    V3 exitDir = normalized(v3(in.exitDirEcef));
    if (length(exitDir) < 0.5) exitDir = {0.0, 0.0, 1.0};
    const double sScale = std::clamp(in.sizeScale, 0.04, 3.8);
    const double sparkScale = std::clamp(sScale, 0.15, 2.2);
    const double flakeScale = std::clamp(sScale, 0.12, 2.5);

    // Strict grade- and source-aware debris scaling:
    // - 20/30 mm gun bullets already emit crisp GPU ricochet sparks & HEI puffs via BulletAirframeHit;
    //   never flood the air with half-meter 3-D metal chunks on every bullet perforation!
    //   Only emit at most 1 tiny torn skin fleck when an actual panel rips under severe cannon fire.
    // - Missile warhead fragments scale cleanly from Grade 1 (subtle sparks + at most 1 tiny fleck)
    //   to Grade 2 (1-2 small flecks) to Grade 3 (2-4 ragged fragments).
    int sparkCount = 0;
    int flakeCount = 0;
    double flakeMinM = 0.07;
    double flakeSpanM = 0.05;
    double flakeLifeS = 5.5;
    bool allowHotFlake = false;

    if (in.isGunHit) {
        sparkCount = 0;
        if (in.panelsTorn > 0 && in.grade >= ms::damage::DamageGrade::FireAndStall) {
            flakeCount = 1;
            flakeMinM = 0.07;
            flakeSpanM = 0.05;
            flakeLifeS = 4.5;
        }
    } else if (in.grade <= ms::damage::DamageGrade::LightPerforation) {
        sparkCount = std::clamp(3 + in.fragmentsStriking / 24, 3, 5);
        flakeCount = (in.panelsTorn > 0 || in.fragmentsStriking >= 12) ? 1 : 0;
        flakeMinM = 0.07;
        flakeSpanM = 0.05;
        flakeLifeS = 5.5;
    } else if (in.grade == ms::damage::DamageGrade::FireAndStall) {
        sparkCount = std::clamp(4 + in.fragmentsStriking / 20, 4, 8);
        flakeCount = std::clamp((in.panelsTorn > 0 ? 1 : 0) + in.fragmentsStriking / 40, 1, 2);
        flakeMinM = 0.09;
        flakeSpanM = 0.07;
        flakeLifeS = 7.5;
        allowHotFlake = in.fiery && in.panelsTorn > 0;
    } else {
        sparkCount = std::clamp(6 + in.fragmentsStriking / 18, 6, 10);
        flakeCount = std::clamp(2 + in.fragmentsStriking / 35, 2, 4);
        flakeMinM = 0.12;
        flakeSpanM = 0.10;
        flakeLifeS = 11.0;
        allowHotFlake = in.fiery;
    }

    for (int i = 0; i < sparkCount; ++i) {
        auto& sp = allocate(ipc::DebrisArchetypeV1::SparkEmber);
        sp.ownerVehicleId = in.ownerVehicleId;
        const V3 randDir = normalized(exitDir * 0.55 + randomUnitSphere(rng) * 0.75);
        store(sp.positionEcef, pos + randomUnitSphere(rng) * ((0.25 + 0.60 * rng.uniform()) * sScale));
        store(sp.velocityEcef, vel * (0.82 + 0.14 * rng.uniform()) + randDir * (12.0 + 30.0 * rng.uniform()));
        randomUnitQuat(rng, sp.quatBodyToEcef);
        sp.massKg = 0.03;
        sp.areaM2 = 0.006;
        sp.halfExtentsM[0] = 0.18 * sparkScale; sp.halfExtentsM[1] = 0.040 * sparkScale; sp.halfExtentsM[2] = 0.040 * sparkScale;
        sp.burning = true;
        sp.temperatureK = in.fiery ? 2350.0 : 2100.0;
        sp.smokeIntensity = 0.0;
        sp.maxAgeS = 0.40 + 0.55 * rng.uniform();
    }
    for (int i = 0; i < flakeCount; ++i) {
        const bool hot = allowHotFlake && (i == 0);
        auto& fl = allocate(hot ? ipc::DebrisArchetypeV1::BurningChunk : ipc::DebrisArchetypeV1::PanelShard);
        fl.ownerVehicleId = in.ownerVehicleId;
        fl.partTag = static_cast<ipc::DebrisPartTagV1>(static_cast<std::uint8_t>(ipc::DebrisPartTagV1::VoronoiShard0) + (i % 6));
        const V3 randDir = normalized(exitDir * 0.60 + randomUnitSphere(rng) * 0.65);
        store(fl.positionEcef, pos + randomUnitSphere(rng) * ((0.3 + 0.6 * rng.uniform()) * sScale));
        store(fl.velocityEcef, vel * (0.86 + 0.10 * rng.uniform()) + randDir * (7.0 + 18.0 * rng.uniform()));
        randomUnitQuat(rng, fl.quatBodyToEcef);
        fl.omegaBodyRadS[0] = (rng.uniform() - 0.5) * 18.0;
        fl.omegaBodyRadS[1] = (rng.uniform() - 0.5) * 18.0;
        fl.omegaBodyRadS[2] = (rng.uniform() - 0.5) * 18.0;
        fl.massKg = std::max(0.01, (0.4 + 1.0 * rng.uniform()) * flakeScale * flakeScale);
        fl.halfExtentsM[0] = std::max(0.025, (flakeMinM + flakeSpanM * rng.uniform()) * flakeScale);
        fl.halfExtentsM[1] = std::max(0.02, fl.halfExtentsM[0] * (0.55 + 0.35 * rng.uniform()));
        fl.halfExtentsM[2] = std::max(0.015, 0.02 * flakeScale);
        fl.areaM2 = 2.0 * fl.halfExtentsM[0] * fl.halfExtentsM[1];
        fl.burning = hot;
        fl.fuelRemainingKg = hot ? 0.6 * flakeScale : 0.0;
        fl.burnRateKgS = hot ? 0.20 : 0.0;
        fl.temperatureK = hot ? 1550.0 : 480.0;
        fl.smokeIntensity = hot ? 0.35 : 0.0;
        fl.maxAgeS = flakeLifeS + 3.0 * rng.uniform();
        if (jolt_ && jolt_->initialized) registerJoltBody(fl);
    }
}

void DebrisField::spawnDamageEmbers(const DamageEmberSpawn& in, Rng& rng) {
    const V3 pos = v3(in.positionEcef);
    const V3 vel = v3(in.velocityEcef);
    const double inten = std::clamp(in.intensity, 0.2, 1.0);
    const double sScale = std::clamp(in.sizeScale, 0.04, 3.8);
    const double sparkScale = std::clamp(sScale, 0.18, 2.2);
    const int count = inten > 0.65 ? 2 : 1;
    for (int i = 0; i < count; ++i) {
        auto& sp = allocate(ipc::DebrisArchetypeV1::SparkEmber);
        sp.ownerVehicleId = in.ownerVehicleId;
        store(sp.positionEcef, pos + randomUnitSphere(rng) * ((0.35 + 0.55 * rng.uniform()) * sScale));
        store(sp.velocityEcef, vel * (0.76 + 0.14 * rng.uniform()) + randomUnitSphere(rng) * (4.0 + 10.0 * inten));
        randomUnitQuat(rng, sp.quatBodyToEcef);
        sp.massKg = 0.025;
        sp.areaM2 = 0.008;
        sp.halfExtentsM[0] = 0.22 * sparkScale; sp.halfExtentsM[1] = 0.055 * sparkScale; sp.halfExtentsM[2] = 0.055 * sparkScale;
        sp.burning = true;
        sp.temperatureK = 2100.0 + 350.0 * rng.uniform();
        sp.smokeIntensity = 0.0;
        sp.maxAgeS = 0.65 + 0.90 * rng.uniform();
    }
}

std::uint32_t DebrisField::spawnGroundWreck(const GroundWreckSpawn& in, const sim::GroundProvider* ground, Rng& rng) {
    ensureJolt(in.positionEcef, ground);
    auto& bi = jolt_->physics.GetBodyInterfaceNoLock();

    const float hx = static_cast<float>(std::clamp(in.halfExtentsM[0], 0.04, 28.0));
    const float hy = static_cast<float>(std::clamp(in.halfExtentsM[1], 0.04, 14.0));
    const float hz = static_cast<float>(std::clamp(in.halfExtentsM[2], 0.03, 7.5));
    const float minHalf = std::min({hx, hy, hz});
    const float convR = std::min(0.15f, 0.30f * minHalf);
    // Place fuselage cleanly ON TOP OF the actual terrain heightfield along the local slope normal!
    double lat = 0.0, lon = 0.0, h = 0.0;
    ms::damage::geodetic(v3(in.positionEcef), lat, lon, h);
    const double groundH = ground ? ground->pointHeightAboveEllipsoidM(lat, lon) : 0.0;
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    const V3 up{cl * co, cl * so, sl};
    V3 n = v3(in.normalEcef);
    if (length(n) > 0.5) n = normalized(n);
    else n = up;
    if (dot(n, up) < 0.05) n = up;

    const double clearAlongN = static_cast<double>(hz) + std::clamp(0.22 * static_cast<double>(hz), 0.03, 0.45);
    V3 startPos = v3(in.positionEcef);
    const V3 groundP = startPos + up * (groundH - h);
    if (dot(startPos - groundP, n) < clearAlongN) {
        startPos = groundP + n * clearAlongN;
    }

    // Give the fuselage a natural bank & slight yaw skid on impact so it looks violently battered rather than laser-level!
    double qBodyToEcef[4];
    mat3ToQuat(in.rotationBodyToEcef, qBodyToEcef);
    const double bankRad = units::degreesToRadians(in.bankKickDeg * (rng.uniform() < 0.5 ? 1.0 : -1.0));
    const double pitchRad = units::degreesToRadians(3.5); // nose slightly up on belly impact
    const double yawKickRad = units::degreesToRadians((rng.uniform() - 0.5) * 14.0);
    // Small body-axis perturbation quaternion (roll X, pitch Y, yaw Z in FRD body frame).
    const double cr = std::cos(0.5 * bankRad), sr = std::sin(0.5 * bankRad);
    const double cp = std::cos(0.5 * pitchRad), sp = std::sin(0.5 * pitchRad);
    const double cy = std::cos(0.5 * yawKickRad), sy = std::sin(0.5 * yawKickRad);
    const double qKick[4] = {
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    };
    double qInit[4];
    quatMul(qBodyToEcef, qKick, qInit);

    auto shape = new JPH::BoxShape(JPH::Vec3(hx, hy, hz), convR);
    JPH::BodyCreationSettings bcs(shape, jolt_->posToEun(startPos), jolt_->quatBodyToEun(qInit), JPH::EMotionType::Dynamic,
                                  jolt_layers::kDebris);
    bcs.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
    bcs.mMassPropertiesOverride.mMass = static_cast<float>(std::clamp(in.massKg, 0.02, 300000.0));
    bcs.mFriction = in.surface == ms::damage::SurfaceKind::Rock ? 0.72f : 0.58f;
    bcs.mRestitution = 0.08f;
    bcs.mLinearDamping = 0.04f;
    bcs.mAngularDamping = 0.65f;
    bcs.mMaxLinearVelocity = 500.0f;
    bcs.mMaxAngularVelocity = 12.0f;
    // Strip velocity component into the mountain/ground surface normal into a tangential skid + slight normal bounce!
    V3 vel = v3(in.velocityEcef);
    const double vn = dot(vel, n);
    if (vn < 0.0) vel = vel - n * vn;
    vel += n * std::clamp(0.45 + 0.60 * static_cast<double>(hz), 0.15, 2.0);
    bcs.mLinearVelocity = jolt_->vecToEun(vel);
    // Gentle crash yaw/roll skid rate so fuselage visibly twists & leans while skidding!
    const V3 omegaEcef = quatRotate(qInit, V3{(bankRad > 0.0 ? 0.35 : -0.35), 0.12, (yawKickRad >= 0.0 ? 0.28 : -0.28)});
    bcs.mAngularVelocity = jolt_->vecToEun(omegaEcef);

    const JPH::BodyID bid = bi.CreateAndAddBody(bcs, JPH::EActivation::Activate);
    if (bid.IsInvalid()) return 0;
    const std::uint32_t handle = jolt_->nextWreckHandle++;
    JoltWorld::WreckMeta meta;
    meta.bodyId = bid;
    meta.surface = in.surface;
    meta.halfExtentsM[0] = hx; meta.halfExtentsM[1] = hy; meta.halfExtentsM[2] = hz;
    meta.dragAreaM2 = std::clamp(2.2 * static_cast<double>(hy) * static_cast<double>(hz), 0.005, 48.0);
    meta.alive = true;
    jolt_->wrecks[handle] = meta;
    return handle;
}

bool DebrisField::queryGroundWreck(std::uint32_t handle, double posEcef[3], double velEcef[3], double rotBodyToEcef[9],
                                   double eulerRad[3]) const noexcept {
    if (!jolt_ || !jolt_->initialized) return false;
    const auto it = jolt_->wrecks.find(handle);
    if (it == jolt_->wrecks.end() || !it->second.alive) return false;
    const auto& bi = jolt_->physics.GetBodyInterfaceNoLock();
    const JPH::BodyID bid = it->second.bodyId;
    const JPH::RVec3 pEun = bi.GetCenterOfMassPosition(bid);
    const JPH::Vec3 vEun = bi.GetLinearVelocity(bid);
    const JPH::Quat qEun = bi.GetRotation(bid);

    const V3 p = jolt_->posToEcef(JPH::Vec3(pEun));
    const V3 v = jolt_->vecToEcef(vEun);
    double qBodyToEcef[4];
    jolt_->quatEunToBodyEcef(qEun, qBodyToEcef);
    quatToMat3(qBodyToEcef, rotBodyToEcef);
    store(posEcef, p);
    store(velEcef, v);

    // Derive NED roll, pitch, yaw from rotBodyToEcef for HUD/telemetry readouts.
    double lat = 0.0, lon = 0.0, h = 0.0;
    ms::damage::geodetic(p, lat, lon, h);
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    const V3 north{-sl * co, -sl * so, cl};
    const V3 east{-so, co, 0.0};
    const V3 down{-cl * co, -cl * so, -sl};
    const V3 bx{rotBodyToEcef[0], rotBodyToEcef[3], rotBodyToEcef[6]};
    const V3 by{rotBodyToEcef[1], rotBodyToEcef[4], rotBodyToEcef[7]};
    const V3 bz{rotBodyToEcef[2], rotBodyToEcef[5], rotBodyToEcef[8]};
    const double bxN = dot(bx, north), bxE = dot(bx, east), bxD = dot(bx, down);
    const double byD = dot(by, down), bzD = dot(bz, down);
    eulerRad[0] = std::atan2(byD, bzD);
    eulerRad[1] = std::asin(std::clamp(-bxD, -1.0, 1.0));
    eulerRad[2] = std::atan2(bxE, bxN);
    return true;
}

void DebrisField::step(double dt, const sim::GroundProvider* ground, const sim::EnvironmentState& env, double simTime,
                       const effects::ICarrierQuery* carriers) {
    (void)simTime;
    const bool hasWrecks = jolt_ && !jolt_->wrecks.empty();
    if ((activeCount_ == 0 && !hasWrecks) || !(dt > 0.0)) return;
    const bool hasCarriers = (carriers != nullptr && carriers->carrierCount() > 0);
    const double deckMu = (env.precipitation > 0.25) ? 0.32 : 0.48;

    // Ensure Jolt world is initialized around the first active solid body!
    if (!jolt_ || !jolt_->initialized) {
        for (const auto& b : bodies_) {
            if (b.alive && isSolidRigidBody(b.archetype)) {
                ensureJolt(b.positionEcef, ground);
                break;
            }
        }
    }
    if (jolt_ && jolt_->initialized) {
        // Register any solid debris bodies spawned prior to first step (when ground_ wasn't available yet).
        for (auto& b : bodies_) {
            if (b.alive && usesJoltRigidBody(b) && b.joltBodyId == 0xFFFFFFFFu) registerJoltBody(b);
        }
        // Keep terrain heightfield centered near active low-altitude wreckage if it slides > 450 m.
        for (const auto& [h, w] : jolt_->wrecks) {
            (void)h;
            if (!w.alive) continue;
            const JPH::RVec3 pw = jolt_->physics.GetBodyInterfaceNoLock().GetCenterOfMassPosition(w.bodyId);
            const double dx = static_cast<double>(pw.GetX()) - jolt_->terrainCenterX;
            const double dz = static_cast<double>(pw.GetZ()) - jolt_->terrainCenterZ;
            if (dx * dx + dz * dz > 450.0 * 450.0) {
                jolt_->rebuildTerrain(static_cast<double>(pw.GetX()), static_cast<double>(pw.GetZ()), ground);
                break;
            }
        }
    }

    const double windDirRad = units::degreesToRadians(std::isfinite(env.windDirectionDeg) ? env.windDirectionDeg : 0.0);
    const double windSpd = std::isfinite(env.windSpeedMs) ? std::max(env.windSpeedMs, 0.0) : 0.0;
    const double windNorth = -windSpd * std::cos(windDirRad);
    const double windEast = -windSpd * std::sin(windDirRad);

    // Full 5-layer U.S. Standard Atmosphere 1976 / ICAO Doc 7488 anchored to live env sea-level T/P:
    //   0-11 km troposphere (-6.5 K/km), 11-20 km lower stratosphere (isothermal),
    //   20-32 km mid-stratosphere (+1.0 K/km), 32-47 km upper stratosphere (+2.8 K/km).
    const double tSl = (std::isfinite(env.temperatureSeaLevelK) && env.temperatureSeaLevelK > 180.0 && env.temperatureSeaLevelK < 340.0)
                           ? env.temperatureSeaLevelK
                           : 288.15;
    const double pSl = (std::isfinite(env.pressureSeaLevelPa) && env.pressureSeaLevelPa > 50000.0 && env.pressureSeaLevelPa < 120000.0)
                           ? env.pressureSeaLevelPa
                           : 101325.0;
    const double dtSlOff = tSl - 288.15;
    auto atmoAt = [tSl, pSl, dtSlOff](double altM, double& rhoOut, double& pressRatioOut, double& ambKOut) noexcept {
        constexpr double kR = 287.05287;
        const double hClamped = std::isfinite(altM) ? std::clamp(altM, -500.0, 47000.0) : 0.0;
        auto evalLayer = [](double h0, double h1, double t0, double p0, double lapse, double& tEnd, double& pEnd) noexcept {
            const double dh = std::max(0.0, h1 - h0);
            if (std::abs(lapse) < 1e-9) {
                tEnd = t0;
                pEnd = p0 * std::exp(-kG * dh / (kR * std::max(t0, 150.0)));
            } else {
                tEnd = std::max(150.0, t0 + lapse * dh);
                pEnd = p0 * std::pow(tEnd / std::max(t0, 150.0), -kG / (lapse * kR));
            }
        };
        double tCur = std::max(180.0, tSl);
        double pCur = pSl;
        if (hClamped <= 11000.0) {
            evalLayer(0.0, hClamped, tCur, pCur, -0.0065, tCur, pCur);
        } else {
            evalLayer(0.0, 11000.0, tCur, pCur, -0.0065, tCur, pCur);
            if (hClamped <= 20000.0) {
                evalLayer(11000.0, hClamped, tCur, pCur, 0.0, tCur, pCur);
            } else {
                evalLayer(11000.0, 20000.0, tCur, pCur, 0.0, tCur, pCur);
                const double t20 = std::max(180.0, 216.65 + dtSlOff * 0.25);
                if (hClamped <= 32000.0) {
                    evalLayer(20000.0, hClamped, t20, pCur, +0.0010, tCur, pCur);
                } else {
                    evalLayer(20000.0, 32000.0, t20, pCur, +0.0010, tCur, pCur);
                    evalLayer(32000.0, hClamped, tCur, pCur, +0.0028, tCur, pCur);
                }
            }
        }
        ambKOut = tCur;
        pCur = std::max(pCur, 10.0);
        pressRatioOut = pCur / 101325.0;
        rhoOut = std::max(1e-4, pCur / (kR * std::max(tCur, 150.0)));
    };

    // 1. Apply aerodynamic drag, pitch-tumbling torques & water-surface drag to Jolt rigid bodies BEFORE Jolt step.
    if (jolt_ && jolt_->initialized) {
        auto& bi = jolt_->physics.GetBodyInterfaceNoLock();
        for (auto& b : bodies_) {
            if (!b.alive || !usesJoltRigidBody(b) || b.joltBodyId == 0xFFFFFFFFu) continue;
            const JPH::BodyID bid(b.joltBodyId);
            const JPH::RVec3 pEun = bi.GetCenterOfMassPosition(bid);
            const JPH::Vec3 vEun = bi.GetLinearVelocity(bid);
            const V3 pos = jolt_->posToEcef(JPH::Vec3(pEun));
            const V3 vel = jolt_->vecToEcef(vEun);

            double lat = 0.0, lon = 0.0, h = 0.0;
            ms::damage::geodetic(pos, lat, lon, h);
            const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
            const V3 north{-sl * co, -sl * so, cl};
            const V3 east{-so, co, 0.0};
            const V3 windEcef = north * windNorth + east * windEast;
            const V3 vRel = vel - windEcef;
            const double speed = length(vRel);
            double rho = 1.225, prTmp = 1.0, ambTmp = 288.15;
            atmoAt(h, rho, prTmp, ambTmp);
            if (speed > 0.2 && b.massKg > 0.1) {
                const V3 vHat = vRel * (1.0 / speed);
                const V3 plateNormal = quatRotate(b.quatBodyToEcef, {0.0, 0.0, 1.0});
                const double cosInc = std::abs(dot(vHat, plateNormal));
                const double cd = 0.38 + 0.92 * cosInc;
                const double qDyn = 0.5 * rho * speed * speed;
                const double dragF = std::min(qDyn * cd * b.areaM2, b.massKg * speed / std::max(dt, 1e-3) * 0.75);
                bi.AddForce(bid, jolt_->vecToEun(vHat * (-dragF)));
                const V3 torqueEcef = cross(plateNormal, vHat) * (0.14 * qDyn * b.areaM2);
                bi.AddTorque(bid, jolt_->vecToEun(torqueEcef));
            }
            // Hydrodynamic drag & splash damping when water-impact wreckage skips/sinks on ocean surface.
            if (b.inWater && pEun.GetY() <= 0.6f) {
                bi.AddForce(bid, -vEun * static_cast<float>(b.massKg * 1.45));
                if (b.burning) b.fuelRemainingKg = std::max(0.0, b.fuelRemainingKg - 3.0 * dt);
            }
        }
        // Keep ground-wreck fuselage skidding smoothly with size-scaled aerodynamic drag.
        for (const auto& [h, w] : jolt_->wrecks) {
            (void)h;
            if (!w.alive) continue;
            const JPH::Vec3 v = bi.GetLinearVelocity(w.bodyId);
            const float spd = v.Length();
            if (spd > 1.0f) {
                // Aerodynamic drag on sliding fuselage using live altitude & non-standard air density
                const JPH::RVec3 pw = bi.GetCenterOfMassPosition(w.bodyId);
                double wLat = 0.0, wLon = 0.0, wAlt = 0.0;
                ms::damage::geodetic(jolt_->posToEcef(JPH::Vec3(pw)), wLat, wLon, wAlt);
                double wRho = 1.225, wPr = 1.0, wAmb = 288.15;
                atmoAt(wAlt, wRho, wPr, wAmb);
                const float aeroF = 0.5f * static_cast<float>(wRho) * static_cast<float>(w.dragAreaM2) * spd * spd;
                bi.AddForce(w.bodyId, -v * (aeroF / spd));
            }
        }
        // Deterministic single-threaded Jolt Physics step!
        jolt_->physics.Update(static_cast<float>(dt), 1, &jolt_->tempAlloc, &jolt_->jobSystem);
    }

    // 2. Sync Jolt rigid bodies back to ECEF + advance lightweight particle plumes (sparks, geysers, dust, foam, scorch).
    struct WaveWakeEvent {
        V3 pos;
        V3 vel;
        double speed = 0.0;
        double sizeScale = 1.0;
        std::uint32_t ownerVehicleId = 0;
        std::uint32_t seed = 0;
        bool isMajor = false;
        bool isSlap = false;
    };
    std::vector<WaveWakeEvent> waveSkipSplashes;
    std::vector<WaveWakeEvent> waveFoamWakes;
    for (auto& b : bodies_) {
        if (!b.alive) continue;
        b.ageS += dt;
        if (b.ageS >= b.maxAgeS) {
            retire(b);
            continue;
        }
        double bodyAltM = 0.0;

        if (b.onCarrierDeck) {
            effects::CarrierState cs{};
            if (hasCarriers && carriers->carrierState(b.attachedCarrierId, cs)) {
                if (b.partTag == ipc::DebrisPartTagV1::ScorchMark) {
                    // Deck-welded scorch mark / skid furrow moves rigidly with the steaming, pitching 6-DOF ship!
                    double outPos[3] = {};
                    effects::carrier_math::shipLocalToEcef(cs, b.shipLocalPosM, outPos);
                    double qShip[4] = {0.0, 0.0, 0.0, 1.0};
                    mat3ToQuat(cs.rotationShipToEcef, qShip);
                    store(b.positionEcef, v3(outPos));
                    store(b.velocityEcef, v3(cs.velocityEcefMs));
                    quatMul(qShip, b.shipLocalQuat, b.quatBodyToEcef);
                    continue;
                }
                // Solid debris chunk or burning JP-5 wreckage core sliding across the moving steel flight deck!
                double vx = b.shipLocalVelMs[0];
                double vy = b.shipLocalVelMs[1];
                const double spd0 = std::hypot(vx, vy);
                const double decel = deckMu * kG * dt;
                if (spd0 > decel + 1e-6) {
                    const double sc = (spd0 - decel) / spd0;
                    vx *= sc;
                    vy *= sc;
                } else {
                    vx = 0.0;
                    vy = 0.0;
                }
                b.shipLocalPosM[0] += vx * dt;
                b.shipLocalPosM[1] += vy * dt;

                // Deflect sliding deck wreckage cleanly off the starboard island superstructure boxes.
                std::array<effects::CarrierGeometry::CollisionBox, 4> islBoxes{};
                const std::size_t nIsl = cs.geometry.islandCollisionBoxes(islBoxes);
                const double zTest = -cs.geometry.deckSurfaceHeightLocalM(b.shipLocalPosM[0], b.shipLocalPosM[1]) - 0.4;
                const double pad = std::clamp(std::max(b.halfExtentsM[0], b.halfExtentsM[1]), 0.3, 2.4);
                for (std::size_t bi = 0; bi < nIsl; ++bi) {
                    const auto& ib = islBoxes[bi];
                    if (zTest < ib.zMin || zTest > ib.zMax) continue;
                    if (b.shipLocalPosM[0] >= ib.xMin - pad && b.shipLocalPosM[0] <= ib.xMax + pad &&
                        b.shipLocalPosM[1] >= ib.yMin - pad && b.shipLocalPosM[1] <= ib.yMax + pad) {
                        const double dXLo = b.shipLocalPosM[0] - (ib.xMin - pad);
                        const double dXHi = (ib.xMax + pad) - b.shipLocalPosM[0];
                        const double dYLo = b.shipLocalPosM[1] - (ib.yMin - pad);
                        const double dYHi = (ib.yMax + pad) - b.shipLocalPosM[1];
                        const double mD = std::min({dXLo, dXHi, dYLo, dYHi});
                        if (mD == dYLo) { b.shipLocalPosM[1] = ib.yMin - pad; vy = std::min(vy, 0.0) * -0.22; }
                        else if (mD == dYHi) { b.shipLocalPosM[1] = ib.yMax + pad; vy = std::max(vy, 0.0) * -0.22; }
                        else if (mD == dXLo) { b.shipLocalPosM[0] = ib.xMin - pad; vx = std::min(vx, 0.0) * -0.22; }
                        else { b.shipLocalPosM[0] = ib.xMax + pad; vx = std::max(vx, 0.0) * -0.22; }
                    }
                }
                b.shipLocalVelMs[0] = vx;
                b.shipLocalVelMs[1] = vy;
                b.shipLocalVelMs[2] = 0.0;
                const double xL = b.shipLocalPosM[0];
                const double yL = b.shipLocalPosM[1];
                const bool stillOnDeck = cs.geometry.isPointOnDeck(xL, yL);
                const double deckZ = -cs.geometry.deckSurfaceHeightLocalM(xL, yL);
                b.shipLocalPosM[2] = deckZ - std::max(b.halfExtentsM[2], 0.14);

                double outPos[3] = {};
                effects::carrier_math::shipLocalToEcef(cs, b.shipLocalPosM, outPos);
                double rotVelShip[3] = {};
                effects::carrier_math::cross3(cs.angularRateShipRadS, b.shipLocalPosM, rotVelShip);
                const double totVelShip[3] = {rotVelShip[0] + vx, rotVelShip[1] + vy, rotVelShip[2]};
                double velOffEcef[3] = {};
                effects::carrier_math::mulMat3Vec(cs.rotationShipToEcef, totVelShip, velOffEcef);
                const V3 worldVel{
                    cs.velocityEcefMs[0] + velOffEcef[0],
                    cs.velocityEcefMs[1] + velOffEcef[1],
                    cs.velocityEcefMs[2] + velOffEcef[2]
                };
                double qShip[4] = {0.0, 0.0, 0.0, 1.0};
                mat3ToQuat(cs.rotationShipToEcef, qShip);
                store(b.positionEcef, v3(outPos));
                store(b.velocityEcef, worldVel);
                quatMul(qShip, b.shipLocalQuat, b.quatBodyToEcef);
                double latD = 0.0, lonD = 0.0;
                ms::damage::geodetic(v3(outPos), latD, lonD, bodyAltM);
                b.grounded = stillOnDeck;
                if (!stillOnDeck) {
                    // Chunk slid off the carrier deck edge: detach and hand off cleanly to Jolt 6-DOF plunge into sea!
                    b.onCarrierDeck = false;
                    b.attachedCarrierId = effects::kNoCarrier;
                    if (!jolt_ || !jolt_->initialized) ensureJolt(b.positionEcef, ground);
                    if (jolt_ && jolt_->initialized) registerJoltBody(b);
                }
            } else {
                b.onCarrierDeck = false;
                b.attachedCarrierId = effects::kNoCarrier;
                if (b.partTag == ipc::DebrisPartTagV1::ScorchMark) {
                    retire(b);
                    continue;
                }
                if (isSolidRigidBody(b.archetype)) {
                    if (!jolt_ || !jolt_->initialized) ensureJolt(b.positionEcef, ground);
                    if (jolt_ && jolt_->initialized) registerJoltBody(b);
                }
            }
        } else if (usesJoltRigidBody(b) && jolt_ && b.joltBodyId != 0xFFFFFFFFu) {
            auto& bi = jolt_->physics.GetBodyInterfaceNoLock();
            const JPH::BodyID bid(b.joltBodyId);
            const JPH::RVec3 pEun = bi.GetCenterOfMassPosition(bid);
            const JPH::Vec3 vEun = bi.GetLinearVelocity(bid);
            const JPH::Quat qEun = bi.GetRotation(bid);
            const JPH::Vec3 wEun = bi.GetAngularVelocity(bid);

            V3 pos = jolt_->posToEcef(JPH::Vec3(pEun));
            V3 vel = jolt_->vecToEcef(vEun);
            double qEcef[4];
            jolt_->quatEunToBodyEcef(qEun, qEcef);
            const V3 wBody = quatRotateInverse(qEcef, jolt_->vecToEcef(wEun));

            double lat = 0.0, lon = 0.0, h = 0.0;
            ms::damage::geodetic(pos, lat, lon, h);
            const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
            const V3 up{cl * co, cl * so, sl};
            const bool isMajor = (b.archetype == ipc::DebrisArchetypeV1::AirframeHull ||
                                  b.archetype == ipc::DebrisArchetypeV1::WingFragment);
            const double chunkScale = std::clamp(b.halfExtentsM[0] / 2.2, 0.12, 2.8);

            // Dynamic live-carrier deck & island bounce/landing for airborne Jolt wreckage chunks!
            bool handledOnCarrier = false;
            if (hasCarriers && h < 95.0 && h > 2.0) {
                const double posArr[3] = {pos.x, pos.y, pos.z};
                effects::DeckContactSample dcs{};
                if (carriers->sampleDeckContactEcef(posArr, lat, lon, h, dcs)) {
                    effects::CarrierState cs{};
                    if (carriers->carrierState(dcs.carrierId, cs)) {
                        double penM = 0.0;
                        double nLoc[3] = {};
                        std::uint8_t pk = 0u;
                        const bool hitSolid = cs.geometry.testSolidPoint(
                            dcs.shipLocalPosM[0], dcs.shipLocalPosM[1], dcs.shipLocalPosM[2], penM, nLoc, pk);
                        const double minDeckClear = std::max(b.halfExtentsM[2], 0.14);
                        if (hitSolid && (pk == 1u || pk == 2u)) {
                            // Bounced off carrier island superstructure wall!
                            double nEcefArr[3] = {};
                            effects::carrier_math::mulMat3Vec(cs.rotationShipToEcef, nLoc, nEcefArr);
                            const V3 nWall = normalized(v3(nEcefArr));
                            const V3 vShip = v3(dcs.deckVelocityEcefMs);
                            const V3 vRel = vel - vShip;
                            const double vn = dot(vRel, nWall);
                            pos += nWall * (penM + minDeckClear);
                            if (vn < 0.0) {
                                const V3 vTang = vRel - nWall * vn;
                                vel = vShip + vTang * 0.65 - nWall * (vn * 0.22);
                            }
                            bi.SetPositionAndRotationWhenChanged(bid, jolt_->posToEun(pos), qEun, JPH::EActivation::Activate);
                            bi.SetLinearVelocity(bid, jolt_->vecToEun(vel));
                        } else if (dcs.onDeckFootprint && dcs.heightAboveDeckM <= minDeckClear + 0.18 &&
                                   dcs.heightAboveDeckM >= -3.8) {
                            const V3 nDeck = normalized(v3(dcs.deckNormalEcef));
                            const V3 vDeck = v3(dcs.deckVelocityEcefMs);
                            const V3 vRel = vel - vDeck;
                            const double vn = dot(vRel, nDeck);
                            if (vn <= 1.2) {
                                pos += nDeck * (minDeckClear - dcs.heightAboveDeckM);
                                if (vn < -5.5) {
                                    // High-speed bounce off steel non-skid flight deck!
                                    const V3 vTang = vRel - nDeck * vn;
                                    vel = vDeck + vTang * 0.62 - nDeck * (vn * 0.20);
                                    bi.SetPositionAndRotationWhenChanged(bid, jolt_->posToEun(pos), qEun, JPH::EActivation::Activate);
                                    bi.SetLinearVelocity(bid, jolt_->vecToEun(vel));
                                    bi.SetAngularVelocity(bid, wEun * 0.7f);
                                } else {
                                    // Settled onto moving 6-DOF flight deck: switch to ship-coupled deck sliding!
                                    unregisterJoltBody(b);
                                    attachBodyToCarrierDeck(b, cs, pos, vel, qEcef, true, minDeckClear);
                                    bodyAltM = h;
                                    handledOnCarrier = true;
                                }
                            }
                        }
                    }
                }
            }
            if (!handledOnCarrier) {
                const double gh = ground ? ground->pointHeightAboveEllipsoidM(lat, lon) : 0.0;
                const double agl = h - gh;
                const bool wasGrounded = b.grounded;
                const double groundThresh = std::max(b.halfExtentsM[2] + std::min(0.55, b.halfExtentsM[2] + 0.15), 0.18);
                b.grounded = agl <= groundThresh;

                // Universal ocean water entry detection: ANY airborne/carrier chunk falling into open sea
                // immediately quenches fire, erupts a hydrodynamic ocean splash & foam ring, and sinks cleanly!
                // Flat non-terrain ground (resolutionM() == +inf) without carriers represents dry land Soil, not ocean.
                const bool hasOceanSurface = hasCarriers || (ground && std::isfinite(ground->resolutionM()));
                const bool overOpenSea = hasOceanSurface && (gh <= 0.25);
                if (!b.inWater && overOpenSea && agl <= std::max(b.halfExtentsM[2] + 0.80, 0.70)) {
                    b.inWater = true;
                    b.burning = false;
                    b.fuelRemainingKg = 0.0;
                    b.burnRateKgS = 0.0;
                    b.temperatureK = std::min(b.temperatureK, 365.0);
                    b.smokeIntensity *= 0.12;
                    b.maxAgeS = std::min(b.maxAgeS, b.ageS + 8.0);
                    const double entrySpd = length(vel);
                    const std::uint32_t detSeed = b.id * 2654435761u ^ static_cast<std::uint32_t>(b.ageS * 120.0);
                    if (entrySpd > 4.5) {
                        const V3 horizVel = vel - up * dot(vel, up);
                        if (waveSkipSplashes.size() < 8)
                            waveSkipSplashes.push_back({pos, horizVel, entrySpd, chunkScale, b.ownerVehicleId, detSeed, isMajor, true});
                        if (waveFoamWakes.size() < 6)
                            waveFoamWakes.push_back({pos, horizVel, std::max(length(horizVel), 8.0), chunkScale, b.ownerVehicleId, detSeed ^ 0x9e3779b9u, isMajor, true});
                    }
                }

                if (b.inWater && agl <= std::max(b.halfExtentsM[2] + std::min(0.9, b.halfExtentsM[2] + 0.25), 0.25)) {
                    // Realistic heavy hydrodynamic ocean deceleration: incompressible water rapidly arrests wreckage within ~20-45 m.
                    const float damp = static_cast<float>(std::exp(-5.4 * dt));
                    bi.SetLinearVelocity(bid, JPH::Vec3(vEun.GetX() * damp, vEun.GetY() * 0.62f, vEun.GetZ() * damp));
                    bi.SetAngularVelocity(bid, wEun * damp);
                }
                if (b.inWater) {
                    const V3 horizVel = vel - up * dot(vel, up);
                    const double hSpd = length(horizVel);
                    const std::uint32_t detSeed = b.id * 2654435761u ^ static_cast<std::uint32_t>(b.ageS * 120.0);
                    if (b.grounded && !wasGrounded && length(vel) > 8.0) {
                        if (waveSkipSplashes.size() < 6)
                            waveSkipSplashes.push_back({pos, horizVel, length(vel), chunkScale, b.ownerVehicleId, detSeed, isMajor, true});
                        if (waveFoamWakes.size() < 4)
                            waveFoamWakes.push_back({pos, horizVel, std::max(hSpd, 10.0), chunkScale, b.ownerVehicleId, detSeed ^ 0x9e3779b9u, isMajor, true});
                    } else if (isMajor && b.ageS < 0.55 && agl <= std::max(b.halfExtentsM[2] + 1.8, 0.8) && hSpd > 14.0) {
                        b.waveWakeTimerS += dt;
                        if (b.waveWakeTimerS >= 0.22 && waveFoamWakes.size() < 3) {
                            b.waveWakeTimerS = 0.0;
                            waveFoamWakes.push_back({pos, horizVel, hSpd, chunkScale, b.ownerVehicleId, detSeed, isMajor, false});
                        }
                    }
                }
                store(b.positionEcef, pos);
                store(b.velocityEcef, vel);
                for (int k = 0; k < 4; ++k) b.quatBodyToEcef[k] = qEcef[k];
                store(b.omegaBodyRadS, wBody);
                bodyAltM = h;
            }
        } else {
            // Lightweight ballistic/buoyant VFX particles (SparkEmber, SplashPlume, DustPlume, FoamWake, ScorchMark).
            V3 pos = v3(b.positionEcef);
            V3 vel = v3(b.velocityEcef);
            double lat = 0.0, lon = 0.0, h = 0.0;
            ms::damage::geodetic(pos, lat, lon, h);
            const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
            const V3 up{cl * co, cl * so, sl};
            const V3 north{-sl * co, -sl * so, cl};
            const V3 east{-so, co, 0.0};
            const V3 windEcef = north * windNorth + east * windEast;
            const double gh = ground ? ground->pointHeightAboveEllipsoidM(lat, lon) : 0.0;

            if (isEjectionArchetype(b.archetype)) {
                constexpr double kRocketBurnS = 0.32;
                constexpr double kMode2EasMs = 128.611; // 250 KEAS (MIL-S-9479 / ACES II)
                constexpr double kMode3AltM = 4572.0;   // 15,000 ft MSL barostatic aneroid
                const V3 thrustRaw = v3(b.ejectThrustDirEcef);
                const V3 thrustDir = (length(thrustRaw) > 0.5) ? normalized(thrustRaw) : up;

                if (b.archetype == ipc::DebrisArchetypeV1::EjectionParachute) {
                    // Authentic MIL-S-9479 / ACES II Mode 1/2/3 recovery sequencing:
                    //   Rocket boost (0..0.32 s along eject rail) -> Mode 1 immediate main canopy,
                    //   Mode 2 hemisflo drogue deceleration -> main canopy,
                    //   Mode 3 high-altitude drogue stabilization until barostatic aneroid < 4,572 m MSL -> main canopy.
                    if (b.grounded) {
                        pos += up * (gh + 1.05 - h);
                        store(b.positionEcef, pos);
                        store(b.velocityEcef, {0.0, 0.0, 0.0});
                        continue;
                    }
                    double pRho = 1.225, pPr = 1.0, pAmb = 288.15;
                    atmoAt(h, pRho, pPr, pAmb);
                    const double vVert = dot(vel, up);
                    V3 vHoriz = vel - up * vVert;
                    const V3 vRel = vel - windEcef;
                    const double spdRel = length(vRel);
                    const double eas = spdRel * std::sqrt(pRho / 1.225);

                    if (b.ageS < kRocketBurnS) {
                        // Catapult / STAPAC rocket boost along actual seat rail vector (~14.5 g).
                        V3 acc = thrustDir * 145.0 - up * kG;
                        if (spdRel > 1.0) acc += vRel * (-0.5 * pRho * 0.90 * spdRel / std::max(b.massKg, 20.0));
                        vel += acc * dt;
                        b.halfExtentsM[0] = 0.45;
                        b.halfExtentsM[1] = 0.45;
                        b.halfExtentsM[2] = 0.85;
                    } else {
                        // Evaluate ACES II Mode 1/2/3 main recovery canopy deployment trigger
                        if (b.mainDeployAgeS < 0.0) {
                            const bool triggerMain =
                                (b.ejectionMode <= 1u) ||
                                (b.ejectionMode == 2u && b.ageS >= 1.10 && (eas < kMode2EasMs || b.ageS >= 1.45)) ||
                                (b.ejectionMode >= 3u && h < kMode3AltM && b.ageS >= 1.10);
                            if (triggerMain) {
                                b.mainDeployAgeS = 0.0;
                            }
                        }

                        if (b.mainDeployAgeS < 0.0) {
                            // Mode 2 / Mode 3 hemisflo drogue stabilization & deceleration (C_D*S = 1.45 m^2 -> ~34-55 m/s EAS free-fall)
                            constexpr double kDrogueCdsM2 = 1.45;
                            V3 acc = up * (-kG);
                            if (spdRel > 0.5) {
                                acc += vRel * (-0.5 * pRho * kDrogueCdsM2 * spdRel / std::max(b.massKg, 20.0));
                            }
                            vel += acc * dt;
                            b.halfExtentsM[0] = 0.75;
                            b.halfExtentsM[1] = 0.75;
                            b.halfExtentsM[2] = 1.35;
                        } else {
                            // Main recovery canopy inflation (0.85 s) -> steady altitude-scaled equilibrium descent
                            b.mainDeployAgeS += dt;
                            const double f = std::clamp(b.mainDeployAgeS / 0.85, 0.0, 1.0);
                            vHoriz = windEcef + (vHoriz - windEcef) * std::exp(-(2.4 + 0.6 * f) * dt);
                            const double targetVert = std::clamp(-5.5 * std::sqrt(1.225 / std::max(pRho, 0.08)), -18.0, -4.5);
                            const double rateGain = (f < 1.0) ? (2.0 + 3.2 * f) : 4.5;
                            const double newVert = vVert + (targetVert - vVert) * std::min(1.0, rateGain * dt);
                            vel = vHoriz + up * newVert;
                            b.halfExtentsM[0] = 0.75 + 2.35 * f;
                            b.halfExtentsM[1] = 0.75 + 2.35 * f;
                            b.halfExtentsM[2] = 1.35 + 2.85 * f;
                        }
                    }
                    pos += vel * dt;
                    const double swayPhase = 1.65 * b.ageS + static_cast<double>(b.id) * 0.7;
                    const double swayAmp = (b.mainDeployAgeS >= 0.85) ? (0.12 * std::exp(-0.025 * (b.mainDeployAgeS - 0.85))) : 0.04;
                    const V3 swayUp = normalized(up + east * (swayAmp * std::sin(swayPhase)) +
                                                 north * (0.55 * swayAmp * std::cos(swayPhase * 0.83)));
                    const V3 fwdRef = length(vHoriz) > 0.5 ? normalized(vHoriz) : north;
                    surfaceFrameQuat(fwdRef, swayUp, b.quatBodyToEcef);
                    ms::damage::geodetic(pos, lat, lon, h);
                    const double gh2 = ground ? ground->pointHeightAboveEllipsoidM(lat, lon) : 0.0;
                    if (h <= gh2 + 1.15) {
                        pos += up * (gh2 + 1.05 - h);
                        vel = {0.0, 0.0, 0.0};
                        b.grounded = true;
                        b.halfExtentsM[2] = 1.25;
                    }
                    store(b.positionEcef, pos);
                    store(b.velocityEcef, vel);
                    continue;
                }
                if (b.archetype == ipc::DebrisArchetypeV1::EjectionSeat) {
                    // Rocket ejection seat: 0.32 s CKU-5/A + STAPAC rocket burn along actual seat rail vector, then ballistic descent.
                    if (b.grounded) {
                        pos += up * (gh + 0.45 - h);
                        b.burning = false;
                        b.smokeIntensity *= std::exp(-1.2 * dt);
                        store(b.positionEcef, pos);
                        store(b.velocityEcef, {0.0, 0.0, 0.0});
                        continue;
                    }
                    V3 acc = up * (-kG);
                    if (b.ageS < kRocketBurnS && b.burning) {
                        acc += thrustDir * 140.0;
                        b.smokeIntensity = 0.95;
                        b.temperatureK = 2250.0;
                    } else {
                        b.burning = false;
                        b.fuelRemainingKg = 0.0;
                        b.burnRateKgS = 0.0;
                        b.smokeIntensity *= std::exp(-2.2 * dt);
                        b.temperatureK = 288.0 + (b.temperatureK - 288.0) * std::exp(-1.5 * dt);
                    }
                    double rho = 1.225, prSeat = 1.0, ambSeat = 288.15;
                    atmoAt(h, rho, prSeat, ambSeat);
                    const V3 vRel = vel - windEcef;
                    const double spd = length(vRel);
                    if (spd > 0.2) {
                        const double dragAcc = std::min(0.5 * rho * spd * spd * 1.15 * b.areaM2 / b.massKg, spd / std::max(dt, 1e-3) * 0.8);
                        acc += vRel * (-dragAcc / spd);
                    }
                    vel += acc * dt;
                    pos += vel * dt;
                    integrateQuat(b.quatBodyToEcef, v3(b.omegaBodyRadS), dt);
                    ms::damage::geodetic(pos, lat, lon, h);
                    const double gh2 = ground ? ground->pointHeightAboveEllipsoidM(lat, lon) : 0.0;
                    if (h <= gh2 + 0.50) {
                        pos += up * (gh2 + 0.45 - h);
                        vel = {0.0, 0.0, 0.0};
                        b.grounded = true;
                        b.burning = false;
                    }
                    store(b.positionEcef, pos);
                    store(b.velocityEcef, vel);
                    continue;
                }
                // Jettisoned cockpit canopy (PanelShard): tumbling aerodynamic flutter to terrain.
                if (b.grounded) {
                    pos += up * (gh + 0.30 - h);
                    store(b.positionEcef, pos);
                    store(b.velocityEcef, {0.0, 0.0, 0.0});
                    continue;
                }
                double rho = 1.225, prCan = 1.0, ambCan = 288.15;
                atmoAt(h, rho, prCan, ambCan);
                const V3 vRel = vel - windEcef;
                const double spd = length(vRel);
                V3 acc = up * (-kG);
                if (spd > 0.2) {
                    const double dragAcc = std::min(0.5 * rho * spd * spd * 1.25 * b.areaM2 / b.massKg, spd / std::max(dt, 1e-3) * 0.8);
                    acc += vRel * (-dragAcc / spd);
                }
                vel += acc * dt;
                pos += vel * dt;
                integrateQuat(b.quatBodyToEcef, v3(b.omegaBodyRadS), dt);
                ms::damage::geodetic(pos, lat, lon, h);
                const double gh2 = ground ? ground->pointHeightAboveEllipsoidM(lat, lon) : 0.0;
                if (h <= gh2 + 0.35) {
                    pos += up * (gh2 + 0.30 - h);
                    vel = {0.0, 0.0, 0.0};
                    b.grounded = true;
                }
                store(b.positionEcef, pos);
                store(b.velocityEcef, vel);
                continue;
            }
            if (b.partTag == ipc::DebrisPartTagV1::ScorchMark) {
                // Static dark scorched crater/furrow resting cleanly at fixed normal offset above flat or sloped terrain!
                const V3 slopeN = quatRotate(b.quatBodyToEcef, {0.0, 0.0, 1.0});
                const double cosSlope = std::clamp(dot(slopeN, up), 0.25, 1.0);
                const double clearZ = std::clamp(0.14 / cosSlope, 0.12, 0.48);
                pos += up * (gh + clearZ - h);
                store(b.positionEcef, pos);
                continue;
            }
            if (b.partTag == ipc::DebrisPartTagV1::FoamWake) {
                // Spreading white foam patch drifting & damping cleanly above ocean wave troughs.
                vel = vel * std::exp(-1.1 * dt);
                pos += vel * dt;
                ms::damage::geodetic(pos, lat, lon, h);
                const double gh2 = ground ? ground->pointHeightAboveEllipsoidM(lat, lon) : 0.0;
                const double foamLift = std::clamp(0.15 + 0.14 * b.halfExtentsM[0], 0.12, 0.90);
                pos += up * (gh2 + foamLift - h);
                store(b.positionEcef, pos);
                store(b.velocityEcef, vel);
                continue;
            }
            if (b.partTag == ipc::DebrisPartTagV1::DustPlume) {
                // Warm soil/rock dust cloud: rapid air drag, slight upward thermal/turbulent billow, stays above ground.
                const V3 vRel = vel - windEcef;
                vel = vel - vRel * std::min(0.95, 1.35 * dt);
                vel += up * (0.45 * dt);
                pos += vel * dt;
                ms::damage::geodetic(pos, lat, lon, h);
                const double gh2 = ground ? ground->pointHeightAboveEllipsoidM(lat, lon) : 0.0;
                const double dustMinClear = std::clamp(0.35 * b.halfExtentsM[0], 0.08, 0.8);
                if (h < gh2 + dustMinClear) pos += up * (gh2 + dustMinClear - h);
                store(b.positionEcef, pos);
                store(b.velocityEcef, vel);
                continue;
            }

            if (b.archetype == ipc::DebrisArchetypeV1::SplashPlume && b.partTag == ipc::DebrisPartTagV1::Generic) {
                // Grounded hydrodynamic water curtain: anchored at sea level, rises sharply to peakH in first 28%
                // of lifetime, then collapses smoothly straight downward under gravity into the waves!
                vel = vel * std::exp(-1.4 * dt);
                pos += vel * dt;
                ms::damage::geodetic(pos, lat, lon, h);
                const double gh2 = ground ? ground->pointHeightAboveEllipsoidM(lat, lon) : 0.0;
                const double u = std::clamp(b.ageS / std::max(b.maxAgeS, 0.5), 0.0, 1.0);
                // Asymmetric ballistic fountain profile: fast sharp shoot-up, smooth gravity rain-down collapse!
                const double rise = u < 0.28 ? std::sin((u / 0.28) * (0.5 * kPi))
                                             : std::cos(((u - 0.28) / 0.72) * (0.5 * kPi));
                const double peakH = std::max(b.halfExtentsM[1], 0.55);
                const double curH = std::max(0.25, peakH * std::pow(std::max(rise, 0.0), 0.78));
                b.halfExtentsM[2] = 0.5 * curH;
                // Center of vertical curtain sits at seaLevel + 0.45 * curH so base stays rooted below wave crests!
                pos += up * (gh2 + 0.45 * curH - h);
                store(b.positionEcef, pos);
                store(b.velocityEcef, vel);
                continue;
            }

            // SparkEmber ballistic arc.
            double rho = 1.225, prEmb = 1.0, ambEmb = 288.15;
            atmoAt(h, rho, prEmb, ambEmb);
            const V3 vRel = vel - windEcef;
            const double speed = length(vRel);
            V3 acc = up * (-kG);
            if (speed > 1e-4 && b.massKg > 1e-4) {
                const V3 vHat = vRel * (1.0 / speed);
                const double cd = b.archetype == ipc::DebrisArchetypeV1::SplashPlume ? 0.62 : 0.85;
                const double dragAcc = std::min(0.5 * rho * speed * speed * cd * b.areaM2 / b.massKg, speed / dt * 0.85);
                acc += vHat * (-dragAcc);
            }
            vel += acc * dt;
            pos += vel * dt;
            integrateQuat(b.quatBodyToEcef, v3(b.omegaBodyRadS), dt);
            ms::damage::geodetic(pos, lat, lon, h);
            const double gh2 = ground ? ground->pointHeightAboveEllipsoidM(lat, lon) : 0.0;
            if (h <= gh2 + 0.15) {
                retire(b);
                continue;
            }
            store(b.positionEcef, pos);
            store(b.velocityEcef, vel);
            bodyAltM = h;
        }

        // Fuel burn-down (scaled by atmospheric oxygen pressure ratio) and physical cooling on solid chunks
        // reusing cached bodyAltM (eliminates redundant Bowring WGS-84 geodetic() call per particle/tick).
        double burnRho = 1.225, burnPressRatio = 1.0, ambientK = 288.15;
        atmoAt(bodyAltM, burnRho, burnPressRatio, ambientK);
        if (b.burning && b.fuelRemainingKg > 0.0 && b.burnRateKgS > 0.0) {
            const double oxyScale = std::sqrt(std::clamp(burnPressRatio, 0.15, 1.25));
            b.fuelRemainingKg = std::max(0.0, b.fuelRemainingKg - b.burnRateKgS * oxyScale * dt);
            if (b.fuelRemainingKg <= 0.0) {
                b.burning = false;
                b.burnRateKgS = 0.0;
            }
        }
        if (b.burning) {
            const double targetK = b.archetype == ipc::DebrisArchetypeV1::SparkEmber ? 2100.0 : 1600.0;
            b.temperatureK += (targetK - b.temperatureK) * std::min(1.0, 0.5 * dt);
        } else {
            const double coolRate = b.archetype == ipc::DebrisArchetypeV1::SparkEmber ? 2.2 : (b.inWater && b.grounded ? 3.0 : 0.18);
            b.temperatureK = ambientK + (b.temperatureK - ambientK) * std::exp(-coolRate * dt);
            b.smokeIntensity *= std::exp(-0.10 * dt);
        }
    }

    // Deterministic hash [0, 1) for causal wave-skip splashes & trailing seafoam wake (preserves bit-exact determinism!).
    const auto detHash01 = [](std::uint32_t x) noexcept -> double {
        x ^= x >> 16;
        x *= 0x7feb352du;
        x ^= x >> 15;
        x *= 0x846ca68bu;
        x ^= x >> 16;
        return static_cast<double>(x & 0x00FFFFFFu) / 16777216.0;
    };

    // Spawn secondary vertical ocean splash curtains where skipping aircraft wreckage slaps the waves!
    for (const WaveWakeEvent& ev : waveSkipSplashes) {
        double lat = 0.0, lon = 0.0, h = 0.0;
        ms::damage::geodetic(ev.pos, lat, lon, h);
        const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
        const V3 up{cl * co, cl * so, sl};
        const double u = detHash01(ev.seed);
        const double cs = std::clamp(ev.sizeScale, 0.12, 2.8);
        auto& p = allocate(ipc::DebrisArchetypeV1::SplashPlume);
        p.ownerVehicleId = ev.ownerVehicleId;
        p.partTag = ipc::DebrisPartTagV1::Generic;
        store(p.positionEcef, ev.pos + up * (0.25 + 0.75 * std::min(cs, 1.5)));
        store(p.velocityEcef, ev.vel * 0.14);
        p.massKg = 35.0 * cs;
        p.areaM2 = 3.0 * cs * cs;
        p.halfExtentsM[0] = (ev.isMajor ? (2.2 + 1.4 * u) : (1.5 + 0.9 * u)) * cs;
        p.halfExtentsM[1] = std::clamp(ev.speed * (ev.isMajor ? 0.28 : 0.20) * std::sqrt(cs), 0.9 * cs, 34.0);
        p.halfExtentsM[2] = std::max(0.3, 1.2 * cs);
        p.inWater = true;
        p.grounded = true;
        p.temperatureK = 288.0;
        p.smokeIntensity = 0.80;
        p.maxAgeS = (1.6 + 0.9 * u) * std::clamp(std::sqrt(cs), 0.55, 1.6);
    }

    // Causally spawn localized blooming ocean foam wakes behind skipping/ploughing wreckage!
    for (const WaveWakeEvent& ev : waveFoamWakes) {
        double lat = 0.0, lon = 0.0, h = 0.0;
        ms::damage::geodetic(ev.pos, lat, lon, h);
        const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
        const V3 up{cl * co, cl * so, sl};
        const double u0 = detHash01(ev.seed ^ 0x517cc1b7u);
        const double u1 = detHash01(ev.seed ^ 0x27220a95u);
        const double cs = std::clamp(ev.sizeScale, 0.15, 2.8);
        const V3 fwd = length(ev.vel) > 0.5 ? normalized(ev.vel) : V3{1.0, 0.0, 0.0};
        const V3 side = normalized(cross(up, fwd));
        auto& fw = allocate(ipc::DebrisArchetypeV1::SplashPlume);
        fw.ownerVehicleId = ev.ownerVehicleId;
        fw.partTag = ipc::DebrisPartTagV1::FoamWake;
        store(fw.positionEcef, ev.pos + side * ((u0 - 0.5) * (ev.isMajor ? 3.5 : 2.0) * cs) + up * 0.35);
        store(fw.velocityEcef, ev.vel * 0.12 + side * ((u0 - 0.5) * 2.4 * cs));
        fw.massKg = 80.0 * cs;
        fw.areaM2 = 10.0 * cs * cs;
        const double r = (ev.isMajor ? (ev.isSlap ? (3.8 + 1.8 * u1) : (3.0 + 1.6 * u1)) : (2.0 + 1.2 * u1)) * cs;
        fw.halfExtentsM[0] = r;
        fw.halfExtentsM[1] = r;
        fw.halfExtentsM[2] = std::max(0.15, 0.6 * cs);
        fw.inWater = true;
        fw.grounded = true;
        fw.temperatureK = 288.0;
        // Subtle, lacy broken ocean foam rings (dark ocean water shines clearly through gaps; never solid white paint!).
        fw.smokeIntensity = ev.isSlap ? (ev.isMajor ? (0.42 + 0.14 * u0) : (0.28 + 0.10 * u0))
                                      : (0.26 + 0.14 * u0);
        fw.maxAgeS = 6.5 + 3.5 * u1;
    }
}

void DebrisField::fillWire(std::vector<ipc::DebrisBodyWireV1>& out) const {
    out.clear();
    if (activeCount_ == 0) return;
    out.reserve(activeCount_);
    for (const auto& b : bodies_) {
        if (!b.alive) continue;
        ipc::DebrisBodyWireV1 w;
        for (int k = 0; k < 3; ++k) {
            w.positionEcef[k] = b.positionEcef[k];
            w.velocityEcef[k] = b.velocityEcef[k];
            w.halfExtentsM[k] = static_cast<float>(b.halfExtentsM[k]);
        }
        w.id = b.id;
        w.ownerVehicleId = b.ownerVehicleId;
        w.temperatureK = static_cast<float>(b.temperatureK);
        w.smokeIntensity = static_cast<float>(std::clamp(b.smokeIntensity, 0.0, 1.0));
        w.ageS = static_cast<float>(b.ageS);
        w.maxAgeS = static_cast<float>(b.maxAgeS);
        for (int k = 0; k < 4; ++k) w.quatBodyToEcef[k] = static_cast<float>(b.quatBodyToEcef[k]);
        w.archetype = static_cast<std::uint8_t>(b.archetype);
        std::uint8_t flags = ipc::packDebrisPartTagV1(b.partTag);
        if (b.burning) flags |= ipc::kDebrisFlagBurning;
        if (b.grounded) flags |= ipc::kDebrisFlagGrounded;
        if (b.inWater) flags |= ipc::kDebrisFlagWater;
        if (b.smokeIntensity > 0.05) flags |= ipc::kDebrisFlagSmoking;
        w.flags = flags;
        out.push_back(w);
    }
}

double DebrisField::totalMassKg(std::uint32_t ownerVehicleId) const noexcept {
    double sum = 0.0;
    for (const auto& b : bodies_) {
        if (!b.alive) continue;
        if (ownerVehicleId && b.ownerVehicleId != ownerVehicleId) continue;
        if (!usesJoltRigidBody(b)) continue;
        sum += b.massKg;
    }
    return sum;
}

DebrisSecondaryDetonationResult DebrisField::applySecondaryDetonation(const DebrisSecondaryDetonationInput& in, Rng& rng) {
    DebrisSecondaryDetonationResult out{};
    const double tntKg = std::isfinite(in.tntKg) && in.tntKg > 0.0
                             ? in.tntKg
                             : (std::isfinite(in.explosiveKg) && in.explosiveKg > 0.0 ? in.explosiveKg : 0.0);
    const bool hasFrags = in.fragmentCount > 0 && std::isfinite(in.fragmentMassKg) && in.fragmentMassKg > 0.0 &&
                          std::isfinite(in.fragmentSpeedMs) && in.fragmentSpeedMs > 0.0;
    if (!(tntKg > 0.0) && !hasFrags) return out;
    const V3 burstPos = v3(in.positionEcef);
    if (!std::isfinite(burstPos.x) || !std::isfinite(burstPos.y) || !std::isfinite(burstPos.z)) return out;
    const double ambientPa = std::isfinite(in.ambientPa) && in.ambientPa > 100.0 ? in.ambientPa : 101325.0;
    const double ambientK = std::isfinite(in.ambientK) && in.ambientK > 100.0 ? in.ambientK : 288.15;
    const double airDensity = ambientPa / (287.05 * ambientK);
    const double fragAreaM2 = (std::isfinite(in.fragmentAreaM2) && in.fragmentAreaM2 > 0.0)
                                  ? in.fragmentAreaM2
                                  : (hasFrags ? 0.5 * std::pow(in.fragmentMassKg / 7850.0, 2.0 / 3.0) : 0.0);

    // Freeze live solid structural body indices before any secondary shatter allocates new shards,
    // guaranteeing each detonation evaluates pre-existing detached bodies once in deterministic order.
    std::vector<std::size_t> targets;
    targets.reserve(activeCount_);
    for (std::size_t i = 0; i < bodies_.size(); ++i) {
        const auto& b = bodies_[i];
        if (!b.alive || !isSolidRigidBody(b.archetype)) continue;
        if (in.maxBodyId != 0 && b.id > in.maxBodyId) continue;
        targets.push_back(i);
    }

    struct ShatterSpec {
        std::uint32_t ownerVehicleId = 0;
        V3 pos{};
        V3 vel{};
        double massKg = 0.0;
        double fuelKg = 0.0;
        double burnRateKgS = 0.0;
        double halfExtentsM[3] = {};
        double temperatureK = 350.0;
        double smokeIntensity = 0.0;
        double maxAgeS = 50.0;
        double burstKickMs = 12.0;
        bool burning = false;
        bool inWater = false;
    };
    std::vector<ShatterSpec> toShatter;

    for (const std::size_t idx : targets) {
        DebrisBody& b = bodies_[idx];
        if (!b.alive) continue;
        const V3 pos = v3(b.positionEcef);
        const V3 delta = pos - burstPos;
        const double rawDist = length(delta);
        if (!std::isfinite(rawDist) || rawDist > 250.0) continue;
        const double distM = std::max(0.5, rawDist);
        const V3 rad = rawDist > 1e-4 ? delta * (1.0 / rawDist) : V3{0.0, 0.0, 1.0};
        const double projArea = std::clamp(b.areaM2, 0.05, 120.0);

        double blastReflectedPa = 0.0;
        double blastImpulseNs = 0.0;
        if (tntKg > 0.0) {
            const auto blast = ms::damage::blastAt(tntKg, distM, ambientPa, ambientK);
            if (std::isfinite(blast.overpressurePa) && blast.overpressurePa > 0.0) {
                blastReflectedPa = ms::damage::reflected(blast.overpressurePa, ambientPa);
            }
            if (std::isfinite(blast.impulsePas) && blast.impulsePas > 0.0) {
                blastImpulseNs = blast.impulsePas * projArea;
            }
        }

        std::uint32_t hits = 0;
        double fragImpulseNs = 0.0;
        double fragEnergyJ = 0.0;
        if (hasFrags) {
            const double solidFrac = std::clamp(projArea / (4.0 * kPi * distM * distM), 0.0, 0.45);
            const double expectedHits = static_cast<double>(in.fragmentCount) * solidFrac;
            if (expectedHits > 0.05) {
                const double dragDecay = std::exp(-0.5 * airDensity * 1.3 * fragAreaM2 / std::max(in.fragmentMassKg, 1e-6) * distM);
                const double vImpact = in.fragmentSpeedMs * dragDecay;
                if (vImpact > 25.0) {
                    const double draw = rng.uniform();
                    hits = static_cast<std::uint32_t>(std::floor(expectedHits + draw));
                    if (hits > 0) {
                        // Representative 3 mm 2024-T3 airframe skin perforation energy & momentum deposition via Project THOR.
                        const double vRes = ms::damage::thorResidual(0.003, fragAreaM2, in.fragmentMassKg, vImpact, 0.35);
                        const double dv = std::max(0.0, vImpact - vRes);
                        fragImpulseNs = static_cast<double>(hits) * in.fragmentMassKg * dv;
                        fragEnergyJ = static_cast<double>(hits) * 0.5 * in.fragmentMassKg * (vImpact * vImpact - vRes * vRes);
                    }
                }
            }
        }

        if (blastReflectedPa < 500.0 && hits == 0) continue;

        const double massKg = std::max(b.massKg, 0.05);
        const double totalImpulseMag = blastImpulseNs + fragImpulseNs;
        const V3 deltaV = rad * (totalImpulseMag / massKg);
        const V3 newVel = v3(b.velocityEcef) + deltaV;
        store(b.velocityEcef, newVel);

        // Deterministic asymmetric blast/fragment torque impulse about the chunk's centre of mass.
        const double charLen = std::max({b.halfExtentsM[0], b.halfExtentsM[1], b.halfExtentsM[2], 0.1});
        const double inertiaProxy = std::max(0.15 * massKg * charLen * charLen, 0.05);
        const double torqueScale = std::clamp(totalImpulseMag * 0.28 * charLen / inertiaProxy, 0.0, 18.0);
        const V3 spinAxis = randomUnitSphere(rng);
        b.omegaBodyRadS[0] = std::clamp(b.omegaBodyRadS[0] + spinAxis.x * torqueScale, -35.0, 35.0);
        b.omegaBodyRadS[1] = std::clamp(b.omegaBodyRadS[1] + spinAxis.y * torqueScale, -35.0, 35.0);
        b.omegaBodyRadS[2] = std::clamp(b.omegaBodyRadS[2] + spinAxis.z * torqueScale, -35.0, 35.0);

        if (jolt_ && jolt_->initialized && b.joltBodyId != 0xFFFFFFFFu) {
            auto& bi = jolt_->physics.GetBodyInterfaceNoLock();
            const JPH::BodyID bid(b.joltBodyId);
            if (bi.IsAdded(bid)) {
                bi.SetLinearVelocity(bid, jolt_->vecToEun(newVel));
                const V3 omegaEcef = quatRotate(b.quatBodyToEcef, v3(b.omegaBodyRadS));
                bi.SetAngularVelocity(bid, jolt_->vecToEun(omegaEcef));
                bi.ActivateBody(bid);
            }
        }

        const double blastEnergyJ = 0.5 * blastImpulseNs * blastImpulseNs / massKg;
        const double depositedJ = fragEnergyJ + blastEnergyJ;
        b.secondaryDamageEnergyJ += depositedJ;
        b.secondaryHits += hits;

        ++out.bodiesAffected;
        out.totalFragmentHits += hits;
        out.totalImpulseNs += totalImpulseMag;
        out.totalEnergyDepositedJ += depositedJ;

        // Secondary fuel ignition on surviving fuel-bearing chunks outside water.
        if (!b.burning && !b.inWater && b.fuelRemainingKg > 0.1 && (blastReflectedPa >= 35000.0 || fragEnergyJ >= 1500.0)) {
            b.burning = true;
            b.burnRateKgS = std::max(b.burnRateKgS, 0.85);
            b.temperatureK = std::max(b.temperatureK, 1650.0);
            b.smokeIntensity = std::max(b.smokeIntensity, 0.90);
            ++out.bodiesIgnited;
        }

        const double damageFrac = blastReflectedPa / 180000.0 + fragEnergyJ / (14000.0 * std::cbrt(std::max(massKg, 1.0)));
        b.structuralIntegrity = std::max(0.0, b.structuralIntegrity - damageFrac);

        // Major structural chunk secondary shatter (exact mass, momentum, and fuel conservation).
        if (b.structuralIntegrity <= 0.0 && !b.shattered &&
            (b.archetype == ipc::DebrisArchetypeV1::AirframeHull || b.archetype == ipc::DebrisArchetypeV1::WingFragment) &&
            b.massKg >= 15.0) {
            ShatterSpec spec;
            spec.ownerVehicleId = b.ownerVehicleId;
            spec.pos = pos;
            spec.vel = newVel;
            spec.massKg = b.massKg;
            spec.fuelKg = b.fuelRemainingKg;
            spec.burnRateKgS = b.burnRateKgS;
            for (int k = 0; k < 3; ++k) spec.halfExtentsM[k] = b.halfExtentsM[k];
            spec.temperatureK = std::max(b.temperatureK, 680.0);
            spec.smokeIntensity = b.smokeIntensity;
            spec.maxAgeS = std::max(12.0, b.maxAgeS - b.ageS);
            spec.burstKickMs = std::clamp(8.0 + 0.35 * length(deltaV), 8.0, 45.0);
            spec.burning = b.burning;
            spec.inWater = b.inWater;
            b.shattered = true;
            retire(b);
            toShatter.push_back(spec);
            ++out.bodiesShattered;
        }
    }

    // Emit mass-, momentum-, and fuel-conserving secondary shards for shattered structural sections.
    for (const auto& s : toShatter) {
        constexpr int kShards = 4;
        std::array<double, kShards> weights{};
        double weightSum = 0.0;
        std::array<V3, kShards> dv{};
        V3 pSum{};
        for (int i = 0; i < kShards; ++i) {
            weights[static_cast<std::size_t>(i)] = 0.65 + 0.70 * rng.uniform();
            weightSum += weights[static_cast<std::size_t>(i)];
        }
        std::array<double, kShards> masses{};
        for (int i = 0; i < kShards; ++i) {
            const double frac = weights[static_cast<std::size_t>(i)] / weightSum;
            masses[static_cast<std::size_t>(i)] = s.massKg * frac;
            dv[static_cast<std::size_t>(i)] = randomUnitSphere(rng) * (s.burstKickMs * (0.5 + 0.8 * rng.uniform()));
            pSum += dv[static_cast<std::size_t>(i)] * masses[static_cast<std::size_t>(i)];
        }
        const V3 dvBias = pSum * (1.0 / std::max(s.massKg, 1e-6));
        for (int i = 0; i < kShards; ++i) {
            const double frac = weights[static_cast<std::size_t>(i)] / weightSum;
            const bool isBurn = s.burning && !s.inWater && (i < 2);
            auto& child = allocate(isBurn ? ipc::DebrisArchetypeV1::BurningChunk : ipc::DebrisArchetypeV1::PanelShard);
            child.ownerVehicleId = s.ownerVehicleId;
            child.partTag = static_cast<ipc::DebrisPartTagV1>(static_cast<std::uint8_t>(ipc::DebrisPartTagV1::VoronoiShard0) + (i % 6));
            const V3 offsetDir = randomUnitSphere(rng);
            const double spread = std::clamp(0.45 * std::max({s.halfExtentsM[0], s.halfExtentsM[1], 0.5}), 0.25, 2.5);
            store(child.positionEcef, s.pos + offsetDir * spread);
            store(child.velocityEcef, s.vel + dv[static_cast<std::size_t>(i)] - dvBias);
            randomUnitQuat(rng, child.quatBodyToEcef);
            child.omegaBodyRadS[0] = (rng.uniform() - 0.5) * 14.0;
            child.omegaBodyRadS[1] = (rng.uniform() - 0.5) * 14.0;
            child.omegaBodyRadS[2] = (rng.uniform() - 0.5) * 14.0;
            child.massKg = masses[static_cast<std::size_t>(i)];
            child.halfExtentsM[0] = std::max(0.06, s.halfExtentsM[0] * 0.48);
            child.halfExtentsM[1] = std::max(0.05, s.halfExtentsM[1] * 0.48);
            child.halfExtentsM[2] = std::max(0.02, s.halfExtentsM[2] * 0.55);
            child.areaM2 = 2.4 * child.halfExtentsM[0] * child.halfExtentsM[1];
            child.fuelRemainingKg = s.fuelKg * frac;
            child.burning = isBurn;
            child.burnRateKgS = isBurn ? std::max(0.25, s.burnRateKgS * frac) : 0.0;
            child.temperatureK = isBurn ? 1650.0 : s.temperatureK;
            child.smokeIntensity = isBurn ? 0.88 : (s.smokeIntensity * 0.4);
            child.inWater = s.inWater;
            child.maxAgeS = s.maxAgeS;
            child.structuralIntegrity = 0.5;
            child.shattered = true;
            if (jolt_ && jolt_->initialized) registerJoltBody(child);
        }
    }

    return out;
}

ms::damage::V3 DebrisField::totalMomentumEcef(std::uint32_t ownerVehicleId) const noexcept {
    V3 sum{};
    for (const auto& b : bodies_) {
        if (!b.alive) continue;
        if (ownerVehicleId && b.ownerVehicleId != ownerVehicleId) continue;
        if (!usesJoltRigidBody(b)) continue;
        sum += v3(b.velocityEcef) * b.massKg;
    }
    return sum;
}

} // namespace fsim::session
