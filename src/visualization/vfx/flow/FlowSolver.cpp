#include "visualization/vfx/flow/FlowSolver.h"

#include "foundation/core/Log.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#if FSIM_HAS_FLOW
// (Flow's headers as MSVC reads them: its loader converts GetProcAddress's FARPROC to void* implicitly, and PNanoVDB
// adds __forceinline to `static inline`, which MinGW defines with an inline of its own)
#include <windows.h>
#include <cstdarg>
#include <cstdio>
#define GetProcAddress(module, name) reinterpret_cast<void*>(::GetProcAddress(module, name))
#include "NvFlowLoader.h"
#undef GetProcAddress
#pragma push_macro("__forceinline")
#undef __forceinline
#define __forceinline __attribute__((always_inline))
#define PNANOVDB_C
#include "PNanoVDB.h"
#pragma pop_macro("__forceinline")
#endif

namespace fsim::world {

#if FSIM_HAS_FLOW

namespace {

void NV_FLOW_ABI flowLog(NvFlowLogLevel level, const char* format, ...) {
    char text[512];
    va_list args;
    va_start(args, format);
    std::vsnprintf(text, sizeof text, format, args);
    va_end(args);
    if (level == eNvFlowLogLevel_error) LOG_WARN("world") << "Flow: " << text;
    else if (level == eNvFlowLogLevel_warning) LOG_INFO("world") << "Flow: " << text;
}

void flowLoaderError(const char* text, void*) { LOG_WARN("world") << "Flow's loader: " << text; }

/// A NanoVDB float grid as Flow exports it: its leaves, their first voxels and values, and the index's world point
/// (its map: the solver's cell, no rotation).
struct GridRead {
    pnanovdb_buf_t buf{};
    pnanovdb_grid_handle_t grid{};
    pnanovdb_tree_handle_t tree{};
    std::uint32_t type = 0, leaves = 0;
    std::uint64_t leafOffset = 0, leafSize = 0;
    double voxel = 0.0, zero[3] = {0.0, 0.0, 0.0};
    bool open(const std::uint8_t* data, std::uint64_t bytes) {
        if (!data || bytes < PNANOVDB_GRID_SIZE + PNANOVDB_TREE_SIZE) return false;
        buf = pnanovdb_make_buf(const_cast<std::uint32_t*>(reinterpret_cast<const std::uint32_t*>(data)), bytes / 4u);
        grid.address = pnanovdb_address_null();
        type = pnanovdb_grid_get_grid_type(buf, grid);
        if (type != PNANOVDB_GRID_TYPE_FLOAT) return false;
        tree = pnanovdb_grid_get_tree(buf, grid);
        leaves = pnanovdb_tree_get_node_count_leaf(buf, tree);
        leafOffset = pnanovdb_tree_get_node_offset_leaf(buf, tree);
        leafSize = PNANOVDB_GRID_TYPE_GET(type, leaf_size);
        pnanovdb_vec3_t i0{0.0f, 0.0f, 0.0f}, i1{1.0f, 1.0f, 1.0f};
        const pnanovdb_vec3_t w0 = pnanovdb_grid_index_to_worldf(buf, grid, &i0), w1 = pnanovdb_grid_index_to_worldf(buf, grid, &i1);
        zero[0] = w0.x, zero[1] = w0.y, zero[2] = w0.z;
        voxel = static_cast<double>(w1.x - w0.x);
        return leaves > 0 && voxel > 0.0 && tree.address.byte_offset + leafOffset + leafSize * leaves <= bytes;
    }
    pnanovdb_leaf_handle_t leaf(std::uint32_t k) const {
        pnanovdb_leaf_handle_t h;
        h.address = pnanovdb_address_offset64(tree.address, leafOffset + leafSize * k);
        return h;
    }
    pnanovdb_coord_t origin(std::uint32_t k) const { return pnanovdb_leaf_get_bbox_min(buf, leaf(k)); }
    const float* values(std::uint32_t k) const {
        const pnanovdb_address_t a = pnanovdb_leaf_get_table_address(type, buf, leaf(k), 0u);
        return reinterpret_cast<const float*>(reinterpret_cast<const std::uint8_t*>(buf.data) + a.byte_offset);
    }
};

} // namespace

struct FlowSolver::Host {
    NvFlowLoader loader{};
    NvFlowDeviceManager* manager = nullptr;
    NvFlowDevice* device = nullptr;
    NvFlowDeviceQueue* queue = nullptr;
    NvFlowContextInterface context{};
    NvFlowGrid* grid = nullptr;
    NvFlowGridParams* params = nullptr;
    NvFlowGridSimulateLayerParams simulate = NvFlowGridSimulateLayerParams_default;
    NvFlowGridSimulateLayerParams* simulatePtr = &simulate;
    std::vector<NvFlowEmitterSphereParams> spheres;
    std::vector<NvFlowEmitterSphereParams*> spherePtrs;
    NvFlowEmitterBoxParams groundBox = NvFlowEmitterBoxParams_default;
    NvFlowEmitterBoxParams* groundBoxPtr = &groundBox;
    NvFlowDatabaseTypeSnapshot types[3]{};
    NvFlowUint64 version = 1;
    double clock = 0.0;      ///< the solver's own time (s): only forwards
    double gpuSeconds = 0.0; ///< the profiler's last report
    bool interopRequested = false;
    bool interopReady = false;
    std::uint8_t deviceUuid[16]{};
    NvFlowBuffer* extBuffers[2] = {nullptr, nullptr};
    NvFlowInteropHandle extHandles[2] = {NvFlowInteropHandle_default, NvFlowInteropHandle_default};
    std::uint32_t extDim[3] = {0, 0, 0};
    std::uint32_t extBlockDim[3] = {16, 8, 8};
    std::uint32_t extBlockStride[3] = {18, 10, 10};
    std::uint32_t extBlocksPerDim[3] = {0, 0, 0};
    std::uint64_t extBufferBytes = 0;
    std::uint64_t extTableOffsetBytes = 0;
    std::uint64_t extTableMaxBytes = 0;
    std::uint32_t nextInteropSlot = 0;

    void releaseInterop(NvFlowContext* c) noexcept {
        for (int i = 0; i < 2; ++i) {
            if (extBuffers[i] && extHandles[i].value != 0 && context.closeBufferExternalHandle) {
                context.closeBufferExternalHandle(c, extBuffers[i], &extHandles[i]);
            }
            extHandles[i] = NvFlowInteropHandle_default;
            if (extBuffers[i] && context.destroyBuffer) {
                context.destroyBuffer(c, extBuffers[i]);
            }
            extBuffers[i] = nullptr;
        }
        interopReady = false;
    }

    ~Host() {
        if (queue) {
            NvFlowContext* c = loader.deviceInterface.getContext(queue);
            loader.deviceInterface.waitIdle(queue);
            releaseInterop(c);
            if (grid) loader.gridInterface.destroyGrid(c, grid);
            if (params) loader.gridParamsInterface.destroyGridParams(params);
            NvFlowUint64 flushed = 0;
            loader.deviceInterface.flush(queue, &flushed, nullptr, nullptr);
            loader.deviceInterface.waitIdle(queue);
        }
        if (device) loader.deviceInterface.destroyDevice(manager, device);
        if (manager) loader.deviceInterface.destroyDeviceManager(manager);
        if (loader.module_nvflow || loader.module_nvflowext) NvFlowLoaderDestroy(&loader);
    }
    static void NV_FLOW_ABI profile(void* userdata, NvFlowUint64, NvFlowUint count, NvFlowProfilerEntry* entries) {
        double s = 0.0;
        for (NvFlowUint i = 0; i < count; ++i) s += static_cast<double>(entries[i].gpuDeltaTime);
        static_cast<Host*>(userdata)->gpuSeconds = s;
    }
    bool start(const Settings& settings) {
        NvFlowLoaderInit(&loader, flowLoaderError, nullptr);
        if (!loader.module_nvflow || !loader.module_nvflowext) return false;
        manager = loader.deviceInterface.createDeviceManager(NV_FLOW_FALSE, nullptr, 0u);
        if (!manager) return false;
        NvFlowDeviceDesc desc{};
        desc.deviceIndex = 0u;
        NvFlowPhysicalDeviceDesc chosenDesc{};
        bool foundDevice = false;
        if (loader.deviceInterface.enumerateDevices) {
            for (NvFlowUint idx = 0u; idx < 16u; ++idx) {
                NvFlowPhysicalDeviceDesc pd{};
                if (!loader.deviceInterface.enumerateDevices(manager, idx, &pd)) break;
                if (!foundDevice) {
                    chosenDesc = pd;
                    desc.deviceIndex = idx;
                    foundDevice = true;
                }
                if (settings.hasPreferredUuid &&
                    std::memcmp(pd.deviceUUID, settings.preferredDeviceUuid, sizeof(pd.deviceUUID)) == 0) {
                    chosenDesc = pd;
                    desc.deviceIndex = idx;
                    foundDevice = true;
                    break;
                }
            }
        }
        if (foundDevice) std::memcpy(deviceUuid, chosenDesc.deviceUUID, sizeof(deviceUuid));
        desc.enableExternalUsage = settings.enableInterop ? NV_FLOW_TRUE : NV_FLOW_FALSE;
        desc.logPrint = flowLog;
        device = loader.deviceInterface.createDevice(manager, &desc);
        if (!device && settings.enableInterop) {
            desc.enableExternalUsage = NV_FLOW_FALSE;
            device = loader.deviceInterface.createDevice(manager, &desc);
        }
        if (!device) return false;
        queue = loader.deviceInterface.getDeviceQueue(device);
        NvFlowContextInterface_duplicate(&context, loader.deviceInterface.getContextInterface(queue));
        NvFlowContext* c = loader.deviceInterface.getContext(queue);
        interopRequested = settings.enableInterop && desc.enableExternalUsage == NV_FLOW_TRUE &&
                           context.isFeatureSupported != nullptr &&
                           context.isFeatureSupported(c, eNvFlowContextFeature_bufferExternalHandle) == NV_FLOW_TRUE &&
                           context.getBufferExternalHandle != nullptr;
        NvFlowGridDesc gridDesc = NvFlowGridDesc_default;
        // Double maxLocations when using 16^3 small blocks so 1000+ kg fireballs never hit the block cap.
        gridDesc.maxLocations = 8192u;
        grid = loader.gridInterface.createGrid(&context, c, loader.opList_orig, loader.extOpList_orig, &gridDesc);
        params = loader.gridParamsInterface.createGridParams();
        if (!grid || !params) return false;
        loader.deviceInterface.enableProfiler(c, this, profile);

        NvFlowGridSimulateLayerParams& p = simulate;
        p.densityCellSize = static_cast<float>(settings.cellM);
        p.stepsPerSecond = static_cast<float>(settings.stepsPerSecond);
        p.maxStepsPerSimulate = 2u; // (allows float-accumulator catch-up of 1/60 steps without dropping substeps)
        // Use 16^3 density blocks (8x finer spatial sparsity than 32^3) with default smoke threshold so large
        // hydrocarbon fireballs keep their full rising smoke plume while cutting solver GPU cost ~40% (VIS-M12b).
        p.enableSmallBlocks = NV_FLOW_TRUE;
        p.blockMinLifetime = 2u;
        // Note: Flow's default (low=FALSE, high=FALSE) is already FP16; low-precision uses 8-bit UNORM and clips fuel/smoke > 1.
        p.nanoVdbExport.enabled = interopRequested ? NV_FLOW_FALSE : NV_FLOW_TRUE;
        p.nanoVdbExport.readbackEnabled = interopRequested ? NV_FLOW_FALSE : NV_FLOW_TRUE;
        p.nanoVdbExport.temperatureEnabled = NV_FLOW_TRUE;
        p.nanoVdbExport.smokeEnabled = NV_FLOW_TRUE;
        p.nanoVdbExport.fuelEnabled = settings.exportFuel ? NV_FLOW_TRUE : NV_FLOW_FALSE;
        p.nanoVdbExport.statisticsEnabled = NV_FLOW_FALSE;
        p.advection.gravity = NvFlowFloat3{0.0f, 0.0f, static_cast<float>(-settings.gravity)};
        const Combustion& k = settings.combustion;
        p.advection.ignitionTemp = static_cast<float>(k.ignition);
        p.advection.burnPerTemp = static_cast<float>(k.burnPerTemp);
        p.advection.fuelPerBurn = static_cast<float>(k.fuelPerBurn);
        p.advection.tempPerBurn = static_cast<float>(k.tempPerBurn);
        p.advection.smokePerBurn = static_cast<float>(k.smokePerBurn);
        p.advection.divergencePerBurn = static_cast<float>(k.divergencePerBurn);
        p.advection.buoyancyPerTemp = static_cast<float>(k.buoyancyPerTemp);
        p.advection.buoyancyPerSmoke = static_cast<float>(k.buoyancyPerSmoke);
        p.advection.buoyancyMaxSmoke = static_cast<float>(k.buoyancyMaxSmoke);
        p.advection.coolingRate = static_cast<float>(k.coolingRate);
        p.advection.smoke.fade = static_cast<float>(k.smokeFade);
        p.advection.smoke.damping = static_cast<float>(k.smokeDamping);
        p.advection.velocity.damping = static_cast<float>(k.velocityDamping);
        // Free empty clear-air blocks once velocity decays below 5 m/s (preserving high-speed detonation shock expansion
        // while trimming slow post-burnout rising-air bloat, B-60).
        p.summaryAllocate.speedThreshold = static_cast<float>(std::max(k.keepSpeed, 5.0));
        p.vorticity.forceScale = static_cast<float>(k.vorticity);
        return true;
    }
};

FlowSolver::FlowSolver() = default;
FlowSolver::~FlowSolver() = default;

bool FlowSolver::start(const Settings& settings) {
    settings_ = settings;
    auto host = std::make_unique<Host>();
    if (!host->start(settings)) return false;
    host_ = std::move(host);
    // Warm up Flow's compute pipelines during startup so the first explosion/fire never hits a ~20 ms compile spike (B-62).
    Sphere warm;
    warm.radius = 1.0;
    warm.temperature = 0.5;
    warm.smoke = 0.5;
    warm.temperatureRate = 60.0;
    warm.smokeRate = 60.0;
    warm.luid = 0xffffffff00000001ull;
    const double stepDt = 1.0 / std::max(settings_.stepsPerSecond, 1.0);
    step(stepDt, {warm}, true, true, nullptr);
    step(stepDt, {}, true, true, nullptr);
    // Keep host_->clock monotonic (Flow's internal grid time must only advance forward; never rewind it to 0).
    host_->gpuSeconds = 0.0;
    fields_.leaves.clear();
    fields_.bytes = 0;
    interopFrame_.blocks.clear();
    interopFrame_.frame = 0;
    interopInfo_ = InteropInfo{};
    if (host_->interopReady) {
        interopInfo_.enabled = true;
        std::memcpy(interopInfo_.deviceUuid, host_->deviceUuid, sizeof(interopInfo_.deviceUuid));
        interopInfo_.win32Handles[0] = host_->extHandles[0].value;
        interopInfo_.win32Handles[1] = host_->extHandles[1].value;
        interopInfo_.bufferBytes = host_->extBufferBytes;
        interopInfo_.tableOffsetBytes = host_->extTableOffsetBytes;
        for (int a = 0; a < 3; ++a) {
            interopInfo_.dim[a] = host_->extDim[a];
            interopInfo_.blockDim[a] = host_->extBlockDim[a];
            interopInfo_.blockStride[a] = host_->extBlockStride[a];
            interopInfo_.blocksPerDim[a] = host_->extBlocksPerDim[a];
        }
        LOG_INFO("world") << "NVIDIA Flow B-61 GPU external-memory interop armed: "
                          << interopInfo_.dim[0] << "x" << interopInfo_.dim[1] << "x" << interopInfo_.dim[2]
                          << " RGBA16F (" << (interopInfo_.bufferBytes / (1024u * 1024u)) << " MB x2 VRAM, 0 B PCIe readback)";
    }
    return true;
}

bool FlowSolver::running() const noexcept { return host_ != nullptr; }
double FlowSolver::gpuMs() const noexcept { return host_ ? 1000.0 * host_->gpuSeconds : 0.0; }

void FlowSolver::step(double dt, const std::vector<Sphere>& sources, bool clear, bool wait, const GroundPlane* ground, bool exportFields) {
    if (!host_ || !(dt > 0.0)) return;
    Host& h = *host_;
    const auto F = [](double v) { return static_cast<float>(v); };
    h.spheres.clear();
    for (const Sphere& s : sources) {
        NvFlowEmitterSphereParams e = NvFlowEmitterSphereParams_default;
        e.luid = s.luid;
        e.position = NvFlowFloat3{F(s.at[0]), F(s.at[1]), F(s.at[2])};
        e.radius = F(s.radius);
        e.velocity = NvFlowFloat3{F(s.velocity[0]), F(s.velocity[1]), F(s.velocity[2])};
        e.divergence = F(s.divergence);
        e.temperature = F(s.temperature);
        e.fuel = F(s.fuel);
        e.smoke = F(s.smoke);
        e.burn = 0.0f;
        e.coupleRateVelocity = F(s.velocityRate);
        e.coupleRateDivergence = F(s.divergenceRate);
        e.coupleRateTemperature = F(s.temperatureRate);
        e.coupleRateFuel = F(s.fuelRate);
        e.coupleRateSmoke = F(s.smokeRate);
        e.coupleRateBurn = 0.0f;
        if (s.traceSamples > 0) {
            e.numTraceSamples = s.traceSamples;
            e.traceDeltaTime = F(1.0 / settings_.stepsPerSecond); // (the solver's step: it steps at its own rate)
        }
        h.spheres.push_back(e);
    }
    h.spherePtrs.resize(h.spheres.size());
    for (std::size_t i = 0; i < h.spheres.size(); ++i) h.spherePtrs[i] = &h.spheres[i];
    ++h.version;
    const NvFlowBool32 forceClear = clear ? NV_FLOW_TRUE : NV_FLOW_FALSE;
    h.simulate.forceClear = forceClear;
    const NvFlowBool32 doExport = (exportFields || clear || wait) ? NV_FLOW_TRUE : NV_FLOW_FALSE;
    const bool useInterop = h.interopRequested || h.interopReady;
    h.simulate.nanoVdbExport.enabled = useInterop ? NV_FLOW_FALSE : doExport;
    h.simulate.nanoVdbExport.readbackEnabled = useInterop ? NV_FLOW_FALSE : doExport;
    h.types[0] = NvFlowDatabaseTypeSnapshot{h.version, &NvFlowGridSimulateLayerParams_NvFlowReflectDataType,
                                            reinterpret_cast<NvFlowUint8**>(&h.simulatePtr), 1u};
    h.types[1] = NvFlowDatabaseTypeSnapshot{h.version, &NvFlowGridEmitterSphereParams_NvFlowReflectDataType,
                                            reinterpret_cast<NvFlowUint8**>(h.spherePtrs.data()), h.spherePtrs.size()};
    NvFlowUint64 typeCount = 2u;
    if (ground && ground->enabled) {
        // Zero-allocation solid box collider below ground->z (B-53): clamps downward flow at the surface so fire/smoke
        // spreads radially over the ground/sea rather than passing through it.
        const float ext = F(std::max(ground->halfExtent, 20.0));
        double nx = ground->normal[0], ny = ground->normal[1], nz = ground->normal[2];
        const double nLen = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (nLen > 0.5 && std::isfinite(nLen)) {
            nx /= nLen; ny /= nLen; nz /= nLen;
        } else {
            nx = 0.0; ny = 0.0; nz = 1.0;
        }
        NvFlowEmitterBoxParams& g = h.groundBox;
        g = NvFlowEmitterBoxParams_default;
        g.luid = 0xfffffffe00000001ull;
        g.enabled = NV_FLOW_TRUE;
        if (nz > 0.9995) {
            const float halfH = 12.0f;
            g.position = NvFlowFloat3{F(ground->centerX), F(ground->centerY), F(ground->z) - halfH};
            g.halfSize = NvFlowFloat3{ext, ext, halfH};
        } else {
            // Sloped mountain face collider: orient localToWorld (row-vector convention) so local +Z is the outward
            // slope normal and the top face (local z = +halfH) lies flush on the mountainside at (centerX, centerY, z).
            const double halfH = 36.0;
            const double rx = std::abs(ny) < 0.9 ? 0.0 : 1.0;
            const double ry = std::abs(ny) < 0.9 ? 1.0 : 0.0;
            const double rz = 0.0;
            double t1x = ry * nz - rz * ny;
            double t1y = rz * nx - rx * nz;
            double t1z = rx * ny - ry * nx;
            const double t1Len = std::sqrt(t1x * t1x + t1y * t1y + t1z * t1z);
            if (t1Len > 1e-6) { t1x /= t1Len; t1y /= t1Len; t1z /= t1Len; }
            const double t2x = ny * t1z - nz * t1y;
            const double t2y = nz * t1x - nx * t1z;
            const double t2z = nx * t1y - ny * t1x;
            const double cx = ground->centerX - nx * halfH;
            const double cy = ground->centerY - ny * halfH;
            const double cz = ground->z - nz * halfH;
            g.localToWorld = NvFlowFloat4x4{
                NvFlowFloat4{F(t1x), F(t1y), F(t1z), 0.0f},
                NvFlowFloat4{F(t2x), F(t2y), F(t2z), 0.0f},
                NvFlowFloat4{F(nx),  F(ny),  F(nz),  0.0f},
                NvFlowFloat4{F(cx),  F(cy),  F(cz),  1.0f}};
            g.position = NvFlowFloat3{0.0f, 0.0f, 0.0f};
            g.halfSize = NvFlowFloat3{ext, ext, F(halfH)};
        }
        g.allocationScale = 0.0f; // never allocates empty blocks on its own
        g.velocity = NvFlowFloat3{0.0f, 0.0f, 0.0f};
        g.divergence = 0.0f;
        g.coupleRateVelocity = 500.0f;
        g.coupleRateDivergence = 0.0f;
        g.coupleRateTemperature = 0.0f;
        g.coupleRateFuel = 0.0f;
        g.coupleRateBurn = 0.0f;
        g.coupleRateSmoke = 0.0f;
        g.applyPostPressure = NV_FLOW_TRUE;
        g.isPhysicsCollision = NV_FLOW_TRUE;
        h.types[2] = NvFlowDatabaseTypeSnapshot{h.version, &NvFlowGridEmitterBoxParams_NvFlowReflectDataType,
                                                reinterpret_cast<NvFlowUint8**>(&h.groundBoxPtr), 1u};
        typeCount = 3u;
    }
    h.clock += dt;
    NvFlowGridParamsDescSnapshot snapshot{NvFlowDatabaseSnapshot{h.version, h.types, typeCount}, h.clock, F(dt), forceClear, nullptr, 0u};
    h.loader.gridParamsInterface.commitParams(h.params, &snapshot);

    NvFlowContext* c = h.loader.deviceInterface.getContext(h.queue);
    NvFlowGridParamsDesc desc{};
    NvFlowGridParamsSnapshot* taken = h.loader.gridParamsInterface.getParamsSnapshot(h.params, h.clock, 0llu);
    NvFlowGridRenderData render{};
    if (h.loader.gridParamsInterface.mapParamsDesc(h.params, taken, &desc)) {
        h.loader.gridInterface.simulate(c, h.grid, &desc, NV_FLOW_FALSE);
        h.loader.gridInterface.getRenderData(c, h.grid, &render);
        h.loader.gridParamsInterface.unmapParamsDesc(h.params, taken);
    }
    // B-61 zero-copy GPU external-memory export path (no NanoVDB export, no PCIe readback).
    if (h.interopRequested && !h.interopReady && render.densityTexture && render.sparseParams.levelCount > 0) {
        const NvFlowSparseLevelParams& lv = render.sparseParams.levels[0];
        const std::uint32_t bdx = lv.blockDimLessOne.x + 1u;
        const std::uint32_t bdy = lv.blockDimLessOne.y + 1u;
        const std::uint32_t bdz = lv.blockDimLessOne.z + 1u;
        const std::uint32_t sx = bdx + 2u, sy = bdy + 2u, sz = bdz + 2u;
        if (bdx == 16u && bdy == 8u && bdz == 8u &&
            lv.dim.x > 0u && lv.dim.y > 0u && lv.dim.z > 0u &&
            (lv.dim.x % sx) == 0u && (lv.dim.y % sy) == 0u && (lv.dim.z % sz) == 0u) {
            const std::uint64_t densityBytes = static_cast<std::uint64_t>(lv.dim.x) * lv.dim.y * lv.dim.z * 8ull;
            const std::uint64_t tableOff = (densityBytes + 255ull) & ~255ull;
            const std::uint64_t tableBytes = std::max<std::uint64_t>(lv.maxLocations, 8192ull) * 4ull;
            const std::uint64_t totalBytes = tableOff + tableBytes;
            NvFlowBufferDesc bdesc{};
            bdesc.usageFlags = eNvFlowBufferUsage_bufferCopyDst | eNvFlowBufferUsage_bufferCopySrc | eNvFlowBufferUsage_structuredBuffer;
            bdesc.format = eNvFlowFormat_unknown;
            bdesc.structureStride = 4u;
            bdesc.sizeInBytes = totalBytes;
            bool ok = true;
            for (int i = 0; i < 2; ++i) {
                h.extBuffers[i] = h.context.createBuffer(c, eNvFlowMemoryType_device, &bdesc);
                if (!h.extBuffers[i]) { ok = false; break; }
                h.context.getBufferExternalHandle(c, h.extBuffers[i], &h.extHandles[i]);
                if (h.extHandles[i].type != eNvFlowInteropHandleType_opaqueWin32 ||
                    h.extHandles[i].value == 0u || h.extHandles[i].resourceSizeInBytes < totalBytes) {
                    ok = false;
                    break;
                }
            }
            if (ok) {
                h.extDim[0] = lv.dim.x; h.extDim[1] = lv.dim.y; h.extDim[2] = lv.dim.z;
                h.extBlockDim[0] = bdx; h.extBlockDim[1] = bdy; h.extBlockDim[2] = bdz;
                h.extBlockStride[0] = sx; h.extBlockStride[1] = sy; h.extBlockStride[2] = sz;
                h.extBlocksPerDim[0] = lv.dim.x / sx;
                h.extBlocksPerDim[1] = lv.dim.y / sy;
                h.extBlocksPerDim[2] = lv.dim.z / sz;
                h.extBufferBytes = totalBytes;
                h.extTableOffsetBytes = tableOff;
                h.extTableMaxBytes = tableBytes;
                h.interopReady = true;
            } else {
                h.releaseInterop(c);
                h.interopRequested = false;
                h.simulate.nanoVdbExport.enabled = NV_FLOW_TRUE;
                h.simulate.nanoVdbExport.readbackEnabled = NV_FLOW_TRUE;
                LOG_WARN("world") << "NVIDIA Flow B-61 external handle export failed; falling back to CPU NanoVDB readback";
            }
        } else {
            h.interopRequested = false;
            h.simulate.nanoVdbExport.enabled = NV_FLOW_TRUE;
            h.simulate.nanoVdbExport.readbackEnabled = NV_FLOW_TRUE;
        }
    }
    if (h.interopReady) {
        if (clear) {
            interopFrame_.frame = 0;
            interopFrame_.blocks.clear();
        }
        bool copied = false;
        std::uint32_t usedSlot = 0;
        if (doExport && render.densityTexture && render.sparseBuffer && render.sparseParams.levelCount > 0) {
            const NvFlowSparseLevelParams& lv = render.sparseParams.levels[0];
            const std::uint64_t tableCopyBytes = static_cast<std::uint64_t>(lv.numLocations) * 4ull;
            if (lv.numLocations > 0u && tableCopyBytes <= h.extTableMaxBytes &&
                lv.dim.x == h.extDim[0] && lv.dim.y == h.extDim[1] && lv.dim.z == h.extDim[2]) {
                usedSlot = h.nextInteropSlot;
                h.nextInteropSlot = 1u - h.nextInteropSlot;
                NvFlowBufferTransient* dstBuf = h.context.registerBufferAsTransient(c, h.extBuffers[usedSlot]);
                const std::uint64_t rowPitch = static_cast<std::uint64_t>(h.extDim[0]) * 8ull;
                const std::uint64_t depthPitch = rowPitch * h.extDim[1];
                NvFlowPassCopyTextureToBufferParams ctb{};
                ctb.bufferOffset = 0u;
                ctb.bufferRowPitch = static_cast<NvFlowUint>(rowPitch);
                ctb.bufferDepthPitch = static_cast<NvFlowUint>(depthPitch);
                ctb.textureMipLevel = 0u;
                ctb.textureOffset = NvFlowUint3{0u, 0u, 0u};
                ctb.textureExtent = NvFlowUint3{h.extDim[0], h.extDim[1], h.extDim[2]};
                ctb.src = render.densityTexture;
                ctb.dst = dstBuf;
                ctb.debugLabel = "FlowInteropCopyDensity";
                h.context.addPassCopyTextureToBuffer(c, &ctb);

                NvFlowPassCopyBufferParams cb{};
                cb.srcOffset = static_cast<NvFlowUint64>(lv.blockLevelOffsetGlobal) * 4ull;
                cb.dstOffset = h.extTableOffsetBytes;
                cb.numBytes = tableCopyBytes;
                cb.src = render.sparseBuffer;
                cb.dst = dstBuf;
                cb.debugLabel = "FlowInteropCopySparseTable";
                h.context.addPassCopyBuffer(c, &cb);
                copied = true;
            }
        }
        NvFlowUint64 flushed = 0;
        h.loader.deviceInterface.flush(h.queue, &flushed, nullptr, nullptr);
        // Wait on the Flow worker thread only when an export copy was recorded or wait was requested so
        // VRAM writes into extBuffers[usedSlot] are 100% globally visible before FlowVolumes consumes them.
        if (copied || wait) h.loader.deviceInterface.waitForFrame(h.queue, flushed);
        if (doExport) {
            interopFrame_.frame = flushed;
            interopFrame_.slot = usedSlot;
            interopFrame_.voxel = settings_.cellM;
            interopFrame_.zero[0] = interopFrame_.zero[1] = interopFrame_.zero[2] = 0.0;
            interopFrame_.blocks.clear();
            if (copied && render.sparseParams.locations && render.sparseParams.levelCount > 0) {
                const NvFlowUint n = render.sparseParams.levels[0].numLocations;
                interopFrame_.blocks.reserve(n);
                for (NvFlowUint i = 0u; i < n; ++i) {
                    const NvFlowInt4& loc = render.sparseParams.locations[i];
                    interopFrame_.blocks.push_back(InteropBlock{{loc.x, loc.y, loc.z}, i});
                }
            }
        }
        return;
    }
    NvFlowUint64 flushed = 0;
    h.loader.deviceInterface.flush(h.queue, &flushed, nullptr, nullptr);
    if (wait) h.loader.deviceInterface.waitForFrame(h.queue, flushed);
    const NvFlowUint64 completed = h.context.getLastFrameCompleted(c);

    if (clear) {
        fields_.frame = 0;
        fields_.leaves.clear();
        fields_.bytes = 0;
    }
    // the newest finished readback
    const NvFlowGridRenderDataNanoVdbReadback* readback = nullptr;
    for (NvFlowUint64 i = render.nanoVdb.readbackCount; i-- > 0;)
        if (completed >= render.nanoVdb.readbacks[i].globalFrameCompleted) {
            readback = &render.nanoVdb.readbacks[i];
            break;
        }
    if (!readback) {
        if (doExport) {
            fields_.leaves.clear();
            fields_.bytes = 0;
        }
        return;
    }
    if (!clear && !wait && readback->globalFrameCompleted == fields_.frame && fields_.frame != 0)
        return;
    fields_.leaves.clear();
    fields_.bytes = 0;
    fields_.frame = readback->globalFrameCompleted;
    GridRead smoke, heat, fuel;
    if (!smoke.open(readback->smokeNanoVdbReadback, readback->smokeNanoVdbReadbackSize) ||
        !heat.open(readback->temperatureNanoVdbReadback, readback->temperatureNanoVdbReadbackSize) || smoke.leaves != heat.leaves)
        return;
    const bool withFuel = settings_.exportFuel && fuel.open(readback->fuelNanoVdbReadback, readback->fuelNanoVdbReadbackSize) &&
                          fuel.leaves == smoke.leaves;
    fields_.bytes = readback->smokeNanoVdbReadbackSize + readback->temperatureNanoVdbReadbackSize + (withFuel ? readback->fuelNanoVdbReadbackSize : 0u);
    fields_.voxel = smoke.voxel;
    std::copy(smoke.zero, smoke.zero + 3, fields_.zero);
    fields_.leaves.reserve(smoke.leaves);
    // the leaves with visible density/heat (a leaf below 5e-4 smoke over 4 m is < 0.002 optical depth, invisible)
    const float minVal = settings_.exportFuel ? 1e-4f : 5e-4f;
    for (std::uint32_t k = 0; k < smoke.leaves; ++k) {
        const pnanovdb_coord_t o = smoke.origin(k), oh = heat.origin(k);
        if (o.x != oh.x || o.y != oh.y || o.z != oh.z) continue;
        const float* s = smoke.values(k);
        const float* t = heat.values(k);
        const float* f = withFuel ? fuel.values(k) : nullptr;
        bool any = false;
        if (f) {
            for (std::uint32_t n = 0; n < 512u && !any; ++n) any = s[n] > minVal || t[n] > minVal || f[n] > minVal;
        } else {
            for (std::uint32_t n = 0; n < 512u && !any; ++n) any = s[n] > minVal || t[n] > minVal;
        }
        if (any) fields_.leaves.push_back(Leaf{{o.x, o.y, o.z}, s, t, f});
    }
}

#else

struct FlowSolver::Host {};
FlowSolver::FlowSolver() = default;
FlowSolver::~FlowSolver() = default;
bool FlowSolver::start(const Settings& settings) {
    settings_ = settings;
    return false;
}
bool FlowSolver::running() const noexcept { return false; }
double FlowSolver::gpuMs() const noexcept { return 0.0; }
void FlowSolver::step(double, const std::vector<Sphere>&, bool, bool, const GroundPlane*, bool) {}

#endif

} // namespace fsim::world
