#pragma once

// The engagement's fire and smoke simulated as a fluid (MS-7h, after the owner rejected fireballs pieced from spheres,
// 2026-10-09): NVIDIA Flow 2 (BSD-3; NVIDIA-Omniverse/PhysX's flow/), a real-time sparse-voxel combustion solver, run
// on its own Vulkan device on the same GPU (world::FlowSolver), its sources the damage chain's events held to what is
// observed of fires (world/FlowFires.h: CCPS's fireballs, the photographed detonations, API RP 521's jet flames).
//
// Each of the solver's steps its smoke and temperature come back as NanoVDB leaves (8^3 voxels; read back to the CPU -
// GPU interop later drops the copy), are packed as bricks into a 3D texture (each with its neighbours' next voxels, so
// the hardware's trilinear filter is the field's), found by a hash of their place, and drawn page by page (8^3 leaves,
// 32 m: each a box, back to front) - ray-marched as radiative transfer through soot with the world's own sun, sky and
// aerial perspective: soot absorbing and scattering little (its albedo), and emitting Planck's light for its
// temperature where it is hot, against the sun's disk (5,778 K) in the atmosphere's units.
//
// The solver has a thread of its own. The frame's thread gives it each of the solver's steps as it falls due - at the
// solver's own rate, each with its sources where they are at that step's time, as the calibration steps it - and
// takes the newest fields it has packed; it never waits for the solver, whose recording, readback and packing (some
// milliseconds for a large fireball) are then no part of a frame. A frame that must show the fire as it is at its own
// time, the same every run (a screenshot on a replay's clock), asks for that: setSynchronous().
//
// The solver works in the air's frame (east, north, up; metres) round the first event's point, drifting with the
// wind: single precision would not hold an ECEF point, and the wind carries the smoke without the solver's help.
// Without Flow's DLLs at run time available() is false.

#include "foundation/core/Span.h"
#include "contracts/world_stream/DebrisLayoutV1.h"
#include "contracts/world_stream/WorldLayout.h"
#include "foundation/transport/DebrisSegmentV1.h"
#include "fsim/Carrier.h"
#include "fsim/VehicleState.h"
#include "visualization/scene/Blackbody.h"
#include "visualization/scene/Clouds.h"
#include "visualization/vfx/flow/FlowFires.h"
#include "visualization/vfx/flow/FlowSolver.h"
#include "visualization/scene/VehicleVisuals.h"

#include <vsg/all.h>

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace fsim::world {

class FlowVolumes {
public:
    /// `coarseShading`: the device can shade a draw at a coarser rate than its pixels (render::Viewer::coarseShading).
    /// `externalMemory` / `deviceUuid`: enable B-61 zero-copy Vulkan external-memory GPU interop on matching Win32 GPU.
    FlowVolumes(vsg::ref_ptr<const vsg::Options> options, const std::filesystem::path& shaders, const AtmosphereTables& tables,
                bool coarseShading = false, bool externalMemory = false, const std::uint8_t* deviceUuid = nullptr);
    ~FlowVolumes();
    FlowVolumes(const FlowVolumes&) = delete;
    FlowVolumes& operator=(const FlowVolumes&) = delete;

    /// The solver runs and its draw built.
    bool available() const noexcept { return running_ && static_cast<bool>(draw_); }
    /// Precomputed 3D sun & sky transmittance compute pass (record in Viewer::setScene's `beforePass`).
    vsg::ref_ptr<vsg::Node> lightCompute() const { return lightRoot_; }
    /// Build the half-res offscreen front-to-back compute raymarch + full-res depth-aware bilateral composite (VIS-M12).
    /// Call before Viewer::setScene(), passing Viewer::sceneDepth(); wire marchCompute() into `betweenPass` and
    /// compositeNode() into `overScene`, then call compiled() after Viewer::setScene().
    bool buildOffscreen(vsg::ref_ptr<vsg::ImageInfo> sceneDepth, std::uint32_t width, std::uint32_t height);
    /// Half-res front-to-back Flow raymarch compute pass (record in Viewer::setScene's `betweenPass`).
    vsg::ref_ptr<vsg::Node> marchCompute() const { return marchRoot_; }
    /// Full-res depth-aware bilateral composite draw (record in Viewer::setScene's `overScene`, before WingVapour/ImGui).
    vsg::ref_ptr<vsg::Node> compositeNode() const { return compositeRoot_; }
    /// Call once after Viewer::setScene() has compiled the pipelines.
    void compiled();
    /// True when the offscreen volumetric pass has active fire/smoke to draw this frame (gates Viewer::setSceneDepthCopied).
    bool active() const noexcept { return active_; }
    /// Half-resolution metric front-surface depth of the active Flow volume (for 3-D interleaving with DebrisVisuals).
    vsg::ref_ptr<vsg::ImageInfo> halfFrontImage() const { return halfFrontInfo_; }
    /// Exact live ECEF centroid of the active Flow volume (valid when active() is true).
    bool activeCenterEcef(vsg::dvec3& outCenter, vsg::vec4& outLaid, float& outScale) const noexcept {
        if (!active_ || !hasActiveCenter_) return false;
        outCenter = activeCenterEcef_;
        outLaid = activeLaid_;
        outScale = activeScale_;
        return true;
    }
    /// Each update waits for the solver to finish the steps it gave it, each read back as it ends, and draws those
    /// fields: the fire at the frame's own time, the same every run (a screenshot on a replay's clock). Off (the
    /// default): the newest fields the solver has ready, a step or so behind, and no frame waits.
    void setSynchronous(bool on);
    vsg::ref_ptr<vsg::Node> node() const { return root_; }
    void setVisible(bool on);
    /// The window's size (px): a pixel's angle, and whether to shade coarser.
    void setScreen(std::uint32_t width, std::uint32_t height);
    /// The air the fires burn in (its sea level's, the wind that carries the smoke).
    void setAir(const flowfires::Air& air) noexcept { air_ = air; }
    /// A slot's aircraft: its span and mass (m, kg; its wake's vortex pair, laid while it burns).
    void setAircraft(std::size_t slot, double wingspanM, double massKg);

    /// An engagement's event: a detonation (its charge), a fire (the fuel its holed tank spills at once, and what leaks
    /// and burns on from its component, as it changes). Other kinds are not this one's.
    /// Pass live `carriers` so carrier-deck fires bind rigidly to the steaming 6-DOF flight deck!
    void add(const ipc::EngagementEvent& event, const vsg::EllipsoidModel& ellipsoid,
             Span<const effects::CarrierState> carriers = {});
    /// Everything forgotten (a replay's seek, its loop): the grid cleared.
    void clear();
    /// Per frame, after VehicleVisuals::update(): the world's time (s), the vehicles as drawn (their burning
    /// components' places), the camera (projection, the eye ECEF, optional view matrix for offscreen compute),
    /// the ellipsoid and the sun (ECEF). The solver is given its steps up to `now`; the newest fields it has packed are drawn.
    void update(double now, Span<const sim::VehicleState> states, const std::vector<unsigned char>& alive, const VehicleVisuals& visuals,
                const vsg::dmat4& projection, const vsg::dvec3& eye, const vsg::EllipsoidModel& ellipsoid, const vsg::dvec3& sunEcef,
                const vsg::dmat4* view = nullptr, const ipc::DebrisFrameV1* debris = nullptr,
                Span<const effects::CarrierState> carriers = {});

    /// What the fire costs: the solver's GPU time a step (ms, its own queue's, its profiler's), the frame's thread's
    /// time in the last update (ms), the solver's thread's for the fields drawn (ms: its step's recording and
    /// readback, and of that the leaves' packing), the leaves drawn (of those read back), the pages, the steps waiting.
    struct Cost {
        double solverGpuMs = 0.0, cpuMs = 0.0, workerMs = 0.0, packMs = 0.0;
        std::uint64_t leaves = 0, leavesRead = 0, pages = 0, readbackBytes = 0, waiting = 0;
        bool gpuInterop = false;
    };
    const Cost& cost() const noexcept { return cost_; }
    /// True when B-61 zero-copy Vulkan external-memory GPU interop is active (0 B PCIe readback).
    bool gpuInteropActive() const noexcept { return interopEnabled_; }

    static constexpr double kCellM = 0.5;               ///< the solver's voxel (its calibration's: world/FlowFires.h)
    static constexpr std::uint32_t kBricks = 16;        ///< the atlas's bricks a side: 4,096 leaves drawn at most
    static constexpr std::uint32_t kBrick = 9;          ///< a brick's texels a side: its leaf's 8 and the next voxel
    static constexpr std::uint32_t kLightBrick = 5;     ///< precomputed light-grid texels per brick side (0,2,4,6,8)
    static constexpr std::uint32_t kHash = 32768;       ///< the leaves' hash table's entries (an eighth full at most: a leaf found at its first look)
    static constexpr std::uint32_t kPages = 1024;       ///< pages drawn at most
    static constexpr double kSootAlbedo = 0.2;          ///< fresh soot's single-scattering albedo
    /// The flame's temperature fluctuating below the solver's cells: Blackbody's kFlicker (0.2 rms, measured in large
    /// hydrocarbon fires), its mean lowered so its mean emissive power is CCPS's; its pattern the clouds' noise, eddies
    /// a few metres across (the noise's tile kFlickerM: an estimate), carried by the air and evolving as the flame rises.
    static constexpr double kFlickerM = 12.0;
    /// The solver is left to rest once nothing has burnt and nothing has been left of it for this long (s).
    static constexpr double kRestAfterS = 2.0;
    /// The rate its smoke thins at (1/s, an e-fold: FlowFires' kSmokeDilution) - where the far trail (world::Airflow's
    /// fire trail, setFireHandOver) takes it over.
    static double nearFieldThinning();

private:
    struct Burst {
        bool detonation = false;
        double time = 0.0, amountKg = 0.0, pressurePa = 101325.0;
        double at[3] = {0.0, 0.0, 0.0};    ///< where (the air's frame, at its time)
        double motion[3] = {0.0, 0.0, 0.0}; ///< a detonation's products' drift, a spill's hole's path (the air's frame)
        std::uint64_t luid = 0;
    };
    struct Leak {
        std::size_t slot = 0;
        std::string component;
        double rateKgS = 0.0, since = 0.0;
        std::uint64_t luid = 0;
    };
    struct PoolFire {
        double spilledKg = 0.0, rateKgS = 0.0, since = 0.0, pressurePa = 101325.0;
        double at[3] = {0.0, 0.0, 0.0}; ///< surface impact point in solver local frame (static terrain)
        std::uint64_t luid = 0;
        std::size_t ownerSlot = static_cast<std::size_t>(-1); ///< vehicle slot if attached to a wreck/spill
        effects::CarrierId carrierId = effects::kNoCarrier;   ///< nonzero when pool fire rides a moving 6-DOF carrier deck!
        double shipLocalPos[3] = {0.0, 0.0, 0.0};             ///< fixed deck coordinates in ship body frame
    };
    /// ECEF to the air's frame at time t (m), and a velocity (ECEF, m/s) to the air's frame (m/s)
    vsg::dvec3 toAir(const vsg::dvec3& ecef, double t) const;
    vsg::dvec3 velocityToAir(const vsg::dvec3& ecef) const;
    vsg::dvec3 windLocal() const;
    void origin(const vsg::dvec3& at, double t, const vsg::EllipsoidModel& ellipsoid);

    /// One of the solver's steps, as the frame's thread gives it: its sources at that step's time.
    struct Job {
        double dt = 0.0;
        std::vector<FlowSolver::Sphere> sources;
        FlowSolver::GroundPlane ground;
        bool clear = false;
        std::uint64_t epoch = 0;
        double eye[3] = {0.0, 0.0, 0.0}; ///< the eye then (the air's frame): the nearest leaves kept when there are too many
    };
    struct Page {
        int lo[3], hi[3]; ///< the leaves it holds (leaf indices), a box round them
    };
    /// The solver's fields as they are drawn: the bricks, the hash that finds them, the pages.
    struct Packed {
        std::vector<vsg::usvec2> atlas; ///< kAtlas^3: smoke, temperature (CPU path only; empty when interopEnabled_)
        std::vector<vsg::uivec4> hash;  ///< (x, y, z, brick + 1) of each leaf drawn; 0 in w: none
        std::vector<vsg::ivec4> brickCoords; ///< (Lx, Ly, Lz, 0) per active brick for flow_light.comp
        std::vector<vsg::ivec4> brickMeta;   ///< (Lx, Ly, Lz, (blockIdx << 1) | xHalf) per active brick (B-61 interop)
        std::vector<Page> pages;
        double voxel = 0.0, zero[3] = {0.0, 0.0, 0.0};
        std::uint64_t leaves = 0, leavesRead = 0, bytes = 0, epoch = 0;
        std::uint32_t interopSlot = 0;
        double solverGpuMs = 0.0, workerMs = 0.0, packMs = 0.0;
    };
    class Pool;
    class InteropUnpack;
    void work(std::shared_ptr<void> started, FlowSolver::Settings settings); ///< the solver's thread
    void pack(const FlowSolver::Fields& fields, const vsg::dvec3& eyeLocal, Packed& out);
    void packInterop(const FlowSolver::InteropFrame& frame, const vsg::dvec3& eyeLocal, Packed& out);

    FlowSolver::Settings settings_;
    std::thread worker_;
    std::unique_ptr<Pool> pool_; ///< the packing's hands (the solver's thread's)
    std::mutex mutex_;
    std::condition_variable wake_, idle_;
    std::deque<Job> jobs_;         ///< (under mutex_, as the five below)
    bool quit_ = false, busy_ = false, fresh_ = false, synchronous_ = false, started_ = false;
    Packed* ready_ = nullptr;      ///< the newest packed, not yet taken (fresh_)
    Packed* front_ = nullptr;      ///< the frame's thread's: what the texture holds
    Packed* back_ = nullptr;       ///< the solver's thread's: what it packs into
    Packed buffers_[3];
    bool running_ = false;
    std::uint64_t epoch_ = 1;      ///< what was asked before the last clear() is not drawn
    std::int64_t stepIndex_ = -1;  ///< the solver's steps given so far: the last one's time over the step
    double quietSince_ = -1.0;     ///< since when nothing burns and nothing is left of it (s; < 0: something is)
    flowfires::Air air_;
    std::vector<Burst> bursts_;
    std::vector<Leak> leaks_;
    std::vector<PoolFire> pools_;
    std::vector<vsg::dvec3> craterPoolCenters_; ///< Deduplication centres (ECEF) for presentation-side crater PoolFires
    FlowSolver::GroundPlane groundPlane_;
    effects::CarrierId groundCarrierId_ = effects::kNoCarrier; ///< nonzero when groundPlane_ tracks a live carrier flight deck
    std::vector<vsg::dvec2> aircraft_; ///< by slot: span (m), mass (kg)
    std::vector<FlowSolver::Sphere> sources_;
    bool haveOrigin_ = false, cleared_ = true;
    vsg::dvec3 origin_;            ///< the frame's origin (ECEF), at originTime_
    vsg::dvec3 east_, north_, up_; ///< its axes (ECEF)
    double originTime_ = 0.0, lastTime_ = -1.0;
    std::uint64_t nextLuid_ = 1;
    Cost cost_;

    std::filesystem::path shaderDir_;
    AtmosphereTables tables_;
    vsg::ref_ptr<vsg::ImageInfo> noiseShape_;

    vsg::ref_ptr<vsg::Group> root_;
    vsg::ref_ptr<vsg::Switch> switch_;
    vsg::ref_ptr<vsg::MatrixTransform> at_;
    vsg::ref_ptr<vsg::Draw> draw_;
    vsg::ref_ptr<vsg::vec4Array> rows_, frame_;
    vsg::ref_ptr<vsg::uivec4Array> hash_;       ///< front_'s hash
    vsg::ref_ptr<vsg::ivec4Array> brickCoords_; ///< front_'s active brick coords for flow_light.comp
    vsg::ref_ptr<vsg::ivec4Array> brickMeta_;   ///< front_'s active brick -> Flow block metadata (B-61 interop)
    vsg::ref_ptr<vsg::uivec4Array> unpackParams_;///< (dimX, dimY, strideX, strideY), (blocksX, blocksY, strideZ, leafCount)
    vsg::ref_ptr<vsg::usvec2Array3D> atlas_;    ///< front_'s bricks (CPU readback path only)
    vsg::ref_ptr<vsg::Image> atlasImage_;       ///< pure GPU 3-D RG16F atlas (B-61 interop path)
    vsg::ref_ptr<vsg::ImageInfo> atlasSampleInfo_;
    vsg::ref_ptr<vsg::Sampler> atlasSampler_;
    vsg::ref_ptr<vsg::Command> shadingRate_;
    vsg::ref_ptr<InteropUnpack> interopUnpack_;
    FlowSolver::InteropInfo interopInfo_{};
    bool interopEnabled_ = false;

    // Precomputed 3D sun & sky transmittance light grid (flow_light.comp)
    vsg::ref_ptr<vsg::Group> lightRoot_;
    vsg::ref_ptr<vsg::Switch> lightSwitch_;
    vsg::ref_ptr<vsg::Dispatch> lightDispatch_;
    vsg::ref_ptr<vsg::ImageInfo> lightSampleInfo_;
    vsg::dvec3 lastLightSun_{0.0, 0.0, 0.0};
    bool lightValid_ = false;
    bool warmupPending_ = true;

    // Offscreen half-res front-to-back compute raymarch + full-res depth-aware bilateral composite (VIS-M12)
    bool offscreen_ = false;
    bool active_ = false;
    bool hasActiveCenter_ = false;
    vsg::dvec3 activeCenterEcef_{0.0, 0.0, 0.0};
    vsg::vec4 activeLaid_{0.0f, 0.0f, -1.0f, -1.0f};
    float activeScale_ = 2.0f;
    std::uint32_t allocHalfW_ = 0, allocHalfH_ = 0;
    vsg::ref_ptr<vsg::ImageInfo> halfFrontInfo_;
    vsg::ref_ptr<vsg::Group> marchRoot_, compositeRoot_;
    vsg::ref_ptr<vsg::Switch> marchSwitch_, compositeSwitch_;
    vsg::ref_ptr<vsg::Dispatch> marchDispatch_;
    vsg::ref_ptr<vsg::vec4Array> marchParams_, compositeParams_;

    SunlitBlackbody blackbody_;
    bool visible_ = true;
    std::uint32_t screenWidth_ = 1920, screenHeight_ = 1080, coarse_ = 1;
};

} // namespace fsim::world
