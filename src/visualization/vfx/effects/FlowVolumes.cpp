#include "visualization/vfx/effects/FlowVolumes.h"

#include "foundation/core/Log.h"
#include "foundation/platform/Threads.h"
#include "visualization/vfx/flow/FlowFires.h"
#include "visualization/scene/Frames.h"
#include "visualization/scene/ShadingRate.h"
#include "visualization/scene/Sky.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <functional>
#include <future>
#include <thread>
#ifdef _WIN32
#    ifndef NOMINMAX
#        define NOMINMAX
#    endif
#    include <windows.h>
#    include <vulkan/vulkan_win32.h>
#    undef MemoryBarrier
#endif

namespace fsim::world {

namespace ff = flowfires;

namespace {

constexpr double kBottomRadius = 6360000.0; // (the clouds' atmosphere)
constexpr double kExposure = 10.0;
constexpr std::uint32_t kRows = 8;          // the frame's rows before the black body's table (assets/clouds/shaders/flow.glsl)
constexpr std::uint32_t kPagesAt = kRows + SunlitBlackbody::kRows;
constexpr std::uint32_t kAtlas = FlowVolumes::kBricks * FlowVolumes::kBrick;            // density/temp texels a side
constexpr std::uint32_t kLightAtlas = FlowVolumes::kBricks * FlowVolumes::kLightBrick;  // precomputed light-grid texels a side
constexpr std::uint32_t kMaxBricks = FlowVolumes::kBricks * FlowVolumes::kBricks * FlowVolumes::kBricks;

/// IEEE half from a non-negative float (fast-paths zero/sub-threshold smoke/heat voxels).
inline std::uint16_t toHalf(float f) {
    if (f <= 6.1035156e-5f) return 0u;
    std::uint32_t x;
    std::memcpy(&x, &f, 4);
    const int exponent = static_cast<int>((x >> 23) & 0xffu) - 127 + 15;
    if (exponent <= 0) return 0u;
    if (exponent >= 31) return 0x7bffu;
    std::uint32_t mantissa = (x & 0x7fffffu) + 0x1000u;
    if (mantissa & 0x800000u) return static_cast<std::uint16_t>(static_cast<std::uint32_t>(exponent + 1) << 10);
    return static_cast<std::uint16_t>((static_cast<std::uint32_t>(exponent) << 10) | (mantissa >> 13));
}

/// a leaf's place as a key (21 bits an axis: +-1M leaves, 500 km at 0.5 m)
std::uint64_t leafKey(int x, int y, int z) {
    const auto u = [](int v) { return static_cast<std::uint64_t>(static_cast<std::uint32_t>(v + (1 << 20)) & 0x1fffffu); };
    return u(x) | (u(y) << 21) | (u(z) << 42);
}
/// the shader's hash of a leaf's place (flow.glsl's flowHash)
std::uint32_t leafHash(int x, int y, int z) {
    return (static_cast<std::uint32_t>(x) * 73856093u) ^ (static_cast<std::uint32_t>(y) * 19349663u) ^ (static_cast<std::uint32_t>(z) * 83492791u);
}

double msSince(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

} // namespace

/// The packing's hands: a few threads that stay, each given a share of a range (and the caller one), all waited for.
class FlowVolumes::Pool {
public:
    explicit Pool(unsigned threads) {
        for (unsigned t = 0; t < threads; ++t) threads_.emplace_back([this, t] { run(t); });
    }
    ~Pool() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            quit_ = true;
        }
        start_.notify_all();
        for (auto& t : threads_) t.join();
    }
    /// fn(first, last) over [0, count), in as many shares as there are hands and the caller.
    void each(std::uint32_t count, const std::function<void(std::uint32_t, std::uint32_t)>& fn) {
        const auto shares = static_cast<std::uint32_t>(threads_.size()) + 1u;
        if (count < 256 || shares == 1) {
            fn(0, count);
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            fn_ = &fn, count_ = count, left_ = static_cast<unsigned>(threads_.size());
            ++round_;
        }
        start_.notify_all();
        fn(0, count / shares);
        std::unique_lock<std::mutex> lock(mutex_);
        done_.wait(lock, [this] { return left_ == 0; });
    }

private:
    void run(unsigned t) {
        std::uint64_t seen = 0;
        std::unique_lock<std::mutex> lock(mutex_);
        for (;;) {
            start_.wait(lock, [&] { return quit_ || round_ != seen; });
            if (quit_) return;
            seen = round_;
            const auto shares = static_cast<std::uint32_t>(threads_.size()) + 1u;
            const std::uint32_t first = count_ * (t + 1) / shares, last = count_ * (t + 2) / shares;
            const auto* fn = fn_;
            lock.unlock();
            (*fn)(first, last);
            lock.lock();
            if (--left_ == 0) done_.notify_one();
        }
    }
    std::vector<std::thread> threads_;
    std::mutex mutex_;
    std::condition_variable start_, done_;
    const std::function<void(std::uint32_t, std::uint32_t)>* fn_ = nullptr;
    std::uint32_t count_ = 0;
    unsigned left_ = 0;
    std::uint64_t round_ = 0;
    bool quit_ = false;
};

/// B-61 zero-copy Vulkan external-memory unpack command: imports Flow's double-buffered Win32
/// GPU density buffers directly on VSG's VkDevice and dispatches flow_interop_unpack.comp into
/// FlowVolumes' 3-D RG16F flowAtlas image right before flow_light.comp.
class FlowVolumes::InteropUnpack : public vsg::Inherit<vsg::Command, FlowVolumes::InteropUnpack> {
public:
    InteropUnpack(FlowSolver::InteropInfo info,
                  vsg::ref_ptr<vsg::ShaderStage> shader,
                  vsg::ref_ptr<vsg::DescriptorBuffer> brickMetaDesc,
                  vsg::ref_ptr<vsg::DescriptorBuffer> hashDesc,
                  vsg::ref_ptr<vsg::DescriptorBuffer> paramsDesc,
                  vsg::ref_ptr<vsg::Image> atlasImage,
                  vsg::ref_ptr<vsg::ImageView> atlasView)
        : info_(info),
          shader_(std::move(shader)),
          brickMetaDesc_(std::move(brickMetaDesc)),
          hashDesc_(std::move(hashDesc)),
          paramsDesc_(std::move(paramsDesc)),
          atlasImage_(std::move(atlasImage)),
          atlasView_(std::move(atlasView)) {}

    ~InteropUnpack() override {
        if (!device_) return;
        const VkDevice vkDev = *device_;
        if (pipeline_) vkDestroyPipeline(vkDev, pipeline_, nullptr);
        if (pipelineLayout_) vkDestroyPipelineLayout(vkDev, pipelineLayout_, nullptr);
        if (descPool_) vkDestroyDescriptorPool(vkDev, descPool_, nullptr);
        if (descLayout_) vkDestroyDescriptorSetLayout(vkDev, descLayout_, nullptr);
        if (shaderModule_) vkDestroyShaderModule(vkDev, shaderModule_, nullptr);
        for (int i = 0; i < 2; ++i) {
            if (extBuf_[i]) vkDestroyBuffer(vkDev, extBuf_[i], nullptr);
            if (extMem_[i]) vkFreeMemory(vkDev, extMem_[i], nullptr);
        }
    }

    void schedule(std::uint32_t slot, std::uint32_t leafCount) noexcept {
        pendingSlot_ = slot & 1u;
        pendingLeaves_ = leafCount;
        pendingDispatch_ = leafCount > 0u;
    }

    bool ready() const noexcept { return ready_; }

    void compile(vsg::Context& context) override {
        if (compiled_) return;
        compiled_ = true;
        device_ = context.device;
        if (brickMetaDesc_) {
            brickMetaDesc_->compile(context);
            if (context.transferTask) context.transferTask->assign(brickMetaDesc_->bufferInfoList);
        }
        if (hashDesc_) hashDesc_->compile(context);
        if (paramsDesc_) {
            paramsDesc_->compile(context);
            if (context.transferTask) context.transferTask->assign(paramsDesc_->bufferInfoList);
        }
        if (atlasView_) atlasView_->compile(context);
#ifdef _WIN32
        if (!device_ || !info_.enabled || info_.bufferBytes == 0 ||
            info_.win32Handles[0] == 0 || info_.win32Handles[1] == 0 ||
            !shader_ || !shader_->module || shader_->module->code.empty() ||
            !brickMetaDesc_ || brickMetaDesc_->bufferInfoList.empty() ||
            !hashDesc_ || hashDesc_->bufferInfoList.empty() ||
            !paramsDesc_ || paramsDesc_->bufferInfoList.empty() || !atlasView_) {
            return;
        }
        auto physical = device_->getPhysicalDevice();
        if (!physical) return;
        VkPhysicalDeviceIDProperties idProps{};
        idProps.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ID_PROPERTIES;
        VkPhysicalDeviceProperties2 props2{};
        props2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
        props2.pNext = &idProps;
        vkGetPhysicalDeviceProperties2(*physical, &props2);
        if (std::memcmp(idProps.deviceUUID, info_.deviceUuid, sizeof(info_.deviceUuid)) != 0) {
            LOG_WARN("world") << "Flow B-61 GPU UUID mismatch between VSG and Flow devices; interop unpack inactive";
            return;
        }
        const VkDevice vkDev = *device_;
        VkPhysicalDeviceMemoryProperties mprops{};
        vkGetPhysicalDeviceMemoryProperties(*physical, &mprops);

        for (int i = 0; i < 2; ++i) {
            VkExternalMemoryBufferCreateInfo embci{};
            embci.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO;
            embci.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_WIN32_BIT;
            VkBufferCreateInfo bci{};
            bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
            bci.pNext = &embci;
            bci.size = info_.bufferBytes;
            bci.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT;
            bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
            if (vkCreateBuffer(vkDev, &bci, nullptr, &extBuf_[i]) != VK_SUCCESS) {
                LOG_WARN("world") << "Flow B-61 vkCreateBuffer failed for slot " << i;
                return;
            }
            VkMemoryRequirements req{};
            vkGetBufferMemoryRequirements(vkDev, extBuf_[i], &req);
            std::uint32_t memIdx = UINT32_MAX;
            for (std::uint32_t m = 0; m < mprops.memoryTypeCount; ++m) {
                if ((req.memoryTypeBits & (1u << m)) &&
                    (mprops.memoryTypes[m].propertyFlags & VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)) {
                    memIdx = m;
                    break;
                }
            }
            if (memIdx == UINT32_MAX) return;
            VkImportMemoryWin32HandleInfoKHR imp{};
            imp.sType = VK_STRUCTURE_TYPE_IMPORT_MEMORY_WIN32_HANDLE_INFO_KHR;
            imp.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_WIN32_BIT;
            imp.handle = reinterpret_cast<HANDLE>(static_cast<std::uintptr_t>(info_.win32Handles[i]));
            VkMemoryDedicatedAllocateInfo ded{};
            ded.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO;
            ded.pNext = &imp;
            ded.buffer = extBuf_[i];
            VkMemoryAllocateInfo mai{};
            mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
            mai.pNext = &ded;
            mai.allocationSize = std::max(info_.bufferBytes, req.size);
            mai.memoryTypeIndex = memIdx;
            VkResult vr = vkAllocateMemory(vkDev, &mai, nullptr, &extMem_[i]);
            if (vr != VK_SUCCESS) {
                mai.pNext = &imp;
                vr = vkAllocateMemory(vkDev, &mai, nullptr, &extMem_[i]);
            }
            if (vr != VK_SUCCESS || vkBindBufferMemory(vkDev, extBuf_[i], extMem_[i], 0) != VK_SUCCESS) {
                LOG_WARN("world") << "Flow B-61 Win32 external memory import failed for slot " << i << " (VkResult=" << vr << ")";
                return;
            }
        }

        VkShaderModuleCreateInfo smci{};
        smci.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
        smci.codeSize = shader_->module->code.size() * sizeof(std::uint32_t);
        smci.pCode = shader_->module->code.data();
        if (vkCreateShaderModule(vkDev, &smci, nullptr, &shaderModule_) != VK_SUCCESS) return;

        const VkDescriptorSetLayoutBinding bindings[5] = {
            {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
            {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
            {2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
            {3, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
            {4, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        };
        VkDescriptorSetLayoutCreateInfo dslci{};
        dslci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        dslci.bindingCount = 5;
        dslci.pBindings = bindings;
        if (vkCreateDescriptorSetLayout(vkDev, &dslci, nullptr, &descLayout_) != VK_SUCCESS) return;

        VkPipelineLayoutCreateInfo plci{};
        plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plci.setLayoutCount = 1;
        plci.pSetLayouts = &descLayout_;
        if (vkCreatePipelineLayout(vkDev, &plci, nullptr, &pipelineLayout_) != VK_SUCCESS) return;

        VkComputePipelineCreateInfo cpci{};
        cpci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
        cpci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        cpci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
        cpci.stage.module = shaderModule_;
        cpci.stage.pName = "main";
        cpci.layout = pipelineLayout_;
        if (vkCreateComputePipelines(vkDev, VK_NULL_HANDLE, 1, &cpci, nullptr, &pipeline_) != VK_SUCCESS) return;

        const VkDescriptorPoolSize poolSizes[3] = {
            {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 6},
            {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 2},
            {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 2},
        };
        VkDescriptorPoolCreateInfo dpci{};
        dpci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        dpci.maxSets = 2;
        dpci.poolSizeCount = 3;
        dpci.pPoolSizes = poolSizes;
        if (vkCreateDescriptorPool(vkDev, &dpci, nullptr, &descPool_) != VK_SUCCESS) return;

        VkDescriptorSetLayout layouts[2] = {descLayout_, descLayout_};
        VkDescriptorSetAllocateInfo dsai{};
        dsai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        dsai.descriptorPool = descPool_;
        dsai.descriptorSetCount = 2;
        dsai.pSetLayouts = layouts;
        if (vkAllocateDescriptorSets(vkDev, &dsai, sets_) != VK_SUCCESS) return;

        const auto& bmInfo = brickMetaDesc_->bufferInfoList[0];
        const auto& hashInfo = hashDesc_->bufferInfoList[0];
        const auto& paramInfo = paramsDesc_->bufferInfoList[0];
        const VkDescriptorBufferInfo bmDb{bmInfo->buffer->vk(context.deviceID), bmInfo->offset, bmInfo->range};
        const VkDescriptorBufferInfo hashDb{hashInfo->buffer->vk(context.deviceID), hashInfo->offset, hashInfo->range};
        const VkDescriptorBufferInfo paramDb{paramInfo->buffer->vk(context.deviceID), paramInfo->offset, paramInfo->range};
        const VkDescriptorImageInfo atlasDi{VK_NULL_HANDLE, atlasView_->vk(context.deviceID), VK_IMAGE_LAYOUT_GENERAL};

        for (int i = 0; i < 2; ++i) {
            const VkDescriptorBufferInfo extDb{extBuf_[i], 0, info_.bufferBytes};
            VkWriteDescriptorSet writes[5]{};
            writes[0] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, sets_[i], 0, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, nullptr, &extDb, nullptr};
            writes[1] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, sets_[i], 1, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, nullptr, &bmDb, nullptr};
            writes[2] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, sets_[i], 2, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, nullptr, &hashDb, nullptr};
            writes[3] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, sets_[i], 3, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, &atlasDi, nullptr, nullptr};
            writes[4] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, sets_[i], 4, 0, 1, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, nullptr, &paramDb, nullptr};
            vkUpdateDescriptorSets(vkDev, 5, writes, 0, nullptr);
        }
        ready_ = true;
        LOG_INFO("world") << "NVIDIA Flow B-61 zero-copy Vulkan external-memory unpack pipeline ready (0 B PCIe readback)";
#endif
    }

    void record(vsg::CommandBuffer& cb) const override {
        if (!atlasImage_) return;
        const VkImage img = atlasImage_->vk(cb.deviceID);
        if (img == VK_NULL_HANDLE) return;
        const VkImageSubresourceRange range{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        if (ready_ && pendingDispatch_ && pendingLeaves_ > 0u) {
            VkImageMemoryBarrier toGen{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER, nullptr,
                                       VK_ACCESS_SHADER_READ_BIT, VK_ACCESS_SHADER_WRITE_BIT,
                                       VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL,
                                       VK_QUEUE_FAMILY_IGNORED, VK_QUEUE_FAMILY_IGNORED, img, range};
            vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                                 VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 0, nullptr, 0, nullptr, 1, &toGen);
            vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_);
            vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_COMPUTE, pipelineLayout_, 0, 1, &sets_[pendingSlot_ & 1u], 0, nullptr);
            vkCmdDispatch(cb, pendingLeaves_, 1u, kBrick);
            VkImageMemoryBarrier toRead{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER, nullptr,
                                        VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT,
                                        VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                                        VK_QUEUE_FAMILY_IGNORED, VK_QUEUE_FAMILY_IGNORED, img, range};
            vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                                 VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                                 0, 0, nullptr, 0, nullptr, 1, &toRead);
            pendingDispatch_ = false;
            clearedOnce_ = true;
        } else if (!clearedOnce_) {
            VkImageMemoryBarrier toDst{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER, nullptr,
                                       0, VK_ACCESS_TRANSFER_WRITE_BIT,
                                       VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                                       VK_QUEUE_FAMILY_IGNORED, VK_QUEUE_FAMILY_IGNORED, img, range};
            vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                                 0, 0, nullptr, 0, nullptr, 1, &toDst);
            const VkClearColorValue zero{{0.0f, 0.0f, 0.0f, 0.0f}};
            vkCmdClearColorImage(cb, img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &zero, 1, &range);
            VkImageMemoryBarrier toRead{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER, nullptr,
                                        VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT,
                                        VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                                        VK_QUEUE_FAMILY_IGNORED, VK_QUEUE_FAMILY_IGNORED, img, range};
            vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_TRANSFER_BIT,
                                 VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                                 0, 0, nullptr, 0, nullptr, 1, &toRead);
            clearedOnce_ = true;
        }
    }

private:
    FlowSolver::InteropInfo info_{};
    vsg::ref_ptr<vsg::ShaderStage> shader_;
    vsg::ref_ptr<vsg::DescriptorBuffer> brickMetaDesc_, hashDesc_, paramsDesc_;
    vsg::ref_ptr<vsg::Image> atlasImage_;
    vsg::ref_ptr<vsg::ImageView> atlasView_;
    vsg::ref_ptr<vsg::Device> device_;
    VkBuffer extBuf_[2]{VK_NULL_HANDLE, VK_NULL_HANDLE};
    VkDeviceMemory extMem_[2]{VK_NULL_HANDLE, VK_NULL_HANDLE};
    VkShaderModule shaderModule_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout descLayout_ = VK_NULL_HANDLE;
    VkPipelineLayout pipelineLayout_ = VK_NULL_HANDLE;
    VkPipeline pipeline_ = VK_NULL_HANDLE;
    VkDescriptorPool descPool_ = VK_NULL_HANDLE;
    VkDescriptorSet sets_[2]{VK_NULL_HANDLE, VK_NULL_HANDLE};
    bool compiled_ = false;
    bool ready_ = false;
    mutable bool clearedOnce_ = false;
    mutable bool pendingDispatch_ = false;
    std::uint32_t pendingSlot_ = 0;
    std::uint32_t pendingLeaves_ = 0;
};

FlowVolumes::~FlowVolumes() {
    if (worker_.joinable()) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            quit_ = true;
        }
        wake_.notify_all();
        worker_.join();
    }
    // (the texture's data was a buffer of ours: the scene may outlive this, and must not be left pointing at it)
    if (atlas_) atlas_->assign(0, 0, 0, nullptr, atlas_->properties);
}

void FlowVolumes::setSynchronous(bool on) {
    std::lock_guard<std::mutex> lock(mutex_);
    synchronous_ = on;
}

void FlowVolumes::work(std::shared_ptr<void> started, FlowSolver::Settings settings) {
    // the solver is this thread's from its making to its end: Flow's device and context are used from here alone
    FlowSolver solver;
    const bool ok = solver.start(settings);
    static_cast<std::promise<std::pair<bool, FlowSolver::InteropInfo>>*>(started.get())->set_value({ok, solver.interopInfo()});
    if (!ok) return;
    const bool useInterop = solver.interopInfo().enabled;
    std::uint64_t stepsSinceExport = 1;
    std::uint64_t lastPackedFrame = 0;
    std::unique_lock<std::mutex> lock(mutex_);
    for (;;) {
        wake_.wait(lock, [this] { return quit_ || !jobs_.empty(); });
        if (quit_) break;
        Job job = std::move(jobs_.front());
        jobs_.pop_front();
        // (a step asked before a clear() is not the grid's any more; of several waiting - a slow frame caught up -
        // only the last one's fields are drawn)
        const bool wanted = job.epoch == epoch_;
        const bool last = jobs_.empty() || jobs_.front().epoch != job.epoch;
        const bool wait = synchronous_;
        busy_ = true;
        lock.unlock();
        bool packed = false;
        if (wanted) {
            if (job.clear) {
                stepsSinceExport = 1;
                lastPackedFrame = 0;
            }
            // Decouple 60 Hz fluid simulation from 30 Hz volume export when running asynchronously;
            // keep synchronous mode exact on every step (VIS-M12b).
            ++stepsSinceExport;
            const bool doExport = wait || job.clear || (last && stepsSinceExport >= 2u);
            if (doExport) stepsSinceExport = 0;
            const auto t0 = std::chrono::steady_clock::now();
            solver.step(job.dt, job.sources, job.clear, wait, job.ground.enabled ? &job.ground : nullptr, doExport);
            const std::uint64_t gotFrame = useInterop ? solver.interopFrame().frame : solver.fields().frame;
            const bool shouldPack = last && (wait || job.clear || (gotFrame != 0 && gotFrame != lastPackedFrame));
            if (shouldPack) {
                const auto p0 = std::chrono::steady_clock::now();
                if (useInterop) {
                    packInterop(solver.interopFrame(), vsg::dvec3(job.eye[0], job.eye[1], job.eye[2]), *back_);
                } else {
                    pack(solver.fields(), vsg::dvec3(job.eye[0], job.eye[1], job.eye[2]), *back_);
                }
                back_->epoch = job.epoch;
                back_->solverGpuMs = solver.gpuMs();
                back_->packMs = msSince(p0);
                back_->workerMs = msSince(t0);
                lastPackedFrame = gotFrame;
                packed = true;
            }
        }
        lock.lock();
        if (packed) {
            std::swap(back_, ready_);
            fresh_ = true;
        }
        busy_ = false;
        if (jobs_.empty()) idle_.notify_all();
    }
}

FlowVolumes::FlowVolumes(vsg::ref_ptr<const vsg::Options> options, const std::filesystem::path& shaders, const AtmosphereTables& tables,
                         bool coarseShading, bool externalMemory, const std::uint8_t* deviceUuid) {
    (void)options;
    root_ = vsg::Group::create();
    switch_ = vsg::Switch::create();
    root_->addChild(switch_);
    lightRoot_ = vsg::Group::create();
    marchRoot_ = vsg::Group::create();
    compositeRoot_ = vsg::Group::create();
    const CloudNoise noise = shaders.empty() ? CloudNoise{} : loadCloudNoise(shaders.parent_path());
    if (shaders.empty() || !tables.valid() || !noise.valid()) {
        LOG_WARN("world") << "no Flow volumes drawn: the clouds' shaders, noises or the atmosphere's tables are missing";
        return;
    }
    shaderDir_ = shaders;
    tables_ = tables;
    noiseShape_ = noise.shape;
    settings_.cellM = kCellM;
    settings_.combustion = ff::combustion();
    settings_.enableInterop = externalMemory;
    if (deviceUuid) {
        settings_.hasPreferredUuid = true;
        std::memcpy(settings_.preferredDeviceUuid, deviceUuid, sizeof(settings_.preferredDeviceUuid));
    }
    {
        // the solver's thread, and Flow made in it; its answer waited for here, once
        auto started = std::make_shared<std::promise<std::pair<bool, FlowSolver::InteropInfo>>>();
        auto answer = started->get_future();
        worker_ = std::thread(&FlowVolumes::work, this, std::static_pointer_cast<void>(started), settings_);
        auto res = answer.get();
        running_ = res.first;
        interopInfo_ = res.second;
    }
    if (!running_) {
        worker_.join();
        LOG_INFO("world") << "NVIDIA Flow not running (nvflow.dll, nvflowext.dll not beside the viewer, or no device for it)";
        return;
    }
    interopEnabled_ = externalMemory && interopInfo_.enabled;
    cost_.gpuInterop = interopEnabled_;
    for (Packed& b : buffers_) {
        if (!interopEnabled_) b.atlas.assign(static_cast<std::size_t>(kAtlas) * kAtlas * kAtlas, vsg::usvec2(0, 0));
        b.hash.assign(kHash, vsg::uivec4(0, 0, 0, 0));
        b.brickCoords.reserve(kMaxBricks);
        b.brickMeta.reserve(kMaxBricks);
    }
    front_ = &buffers_[0], ready_ = &buffers_[1], back_ = &buffers_[2];
    pool_ = std::make_unique<Pool>(std::clamp<unsigned>(std::thread::hardware_concurrency() / 2, 1, 8) - 1);
    const std::string cap = "#define BLACKBODY_AT " + std::to_string(kRows) + "\n#define BLACKBODY_ROWS " + std::to_string(SunlitBlackbody::kRows) +
                            "\n#define PAGES_AT " + std::to_string(kPagesAt) + "\n#define FLOW_BRICKS " + std::to_string(kBricks) +
                            "\n#define FLOW_BRICK " + std::to_string(kBrick) + "\n#define FLOW_LIGHT_BRICK " + std::to_string(kLightBrick) +
                            "\n#define FLOW_HASH " + std::to_string(kHash) + "\n";
    auto vertex = loadCloudShader(shaders, "flow.vert", VK_SHADER_STAGE_VERTEX_BIT, cap);
    auto fragment = loadCloudShader(shaders, "flow.frag", VK_SHADER_STAGE_FRAGMENT_BIT, cap);
    auto lightShader = loadCloudShader(shaders, "flow_light.comp", VK_SHADER_STAGE_COMPUTE_BIT, cap);
    vsg::ShaderStages stages{vertex, fragment};
    vsg::ShaderStages lightStages{lightShader};
    auto compiler = vsg::ShaderCompiler::create();
    if (!vertex || !fragment || !lightShader || !compiler->supported() || !compiler->compile(stages) || !compiler->compile(lightStages)) {
        LOG_WARN("world") << "the Flow volume's shaders did not build; none drawn";
        return;
    }
    vsg::ref_ptr<vsg::ShaderStage> unpackShader;
    if (interopEnabled_) {
        unpackShader = loadCloudShader(shaders, "flow_interop_unpack.comp", VK_SHADER_STAGE_COMPUTE_BIT, cap);
        vsg::ShaderStages unpackStages{unpackShader};
        if (!unpackShader || !compiler->compile(unpackStages)) {
            LOG_WARN("world") << "Flow B-61 interop unpack shader failed to compile; interop unpack disabled";
            interopEnabled_ = false;
            cost_.gpuInterop = false;
            for (Packed& b : buffers_) b.atlas.assign(static_cast<std::size_t>(kAtlas) * kAtlas * kAtlas, vsg::usvec2(0, 0));
        }
    }
    rows_ = vsg::vec4Array::create(kPagesAt + 2 * kPages, vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));
    // Valid orthonormal default axes & voxel for frame-0 pipeline warmup before any fire occurs.
    rows_->set(0, vsg::vec4(0.0f, 0.0f, 0.0f, static_cast<float>(kCellM)));
    rows_->set(1, vsg::vec4(1.0f, 0.0f, 0.0f, 0.0f));
    rows_->set(2, vsg::vec4(0.0f, 1.0f, 0.0f, 0.0f));
    rows_->set(3, vsg::vec4(0.0f, 0.0f, 1.0f, 0.0f));
    rows_->set(5, vsg::vec4(1.0f, static_cast<float>(kSootAlbedo), static_cast<float>(ff::kFlameK - ff::kAmbientK), static_cast<float>(ff::kAmbientK)));
    blackbody_.write(*rows_, kRows);
    frame_ = vsg::vec4Array::create(4, vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));
    frame_->set(2, vsg::vec4(0.0f, 0.0f, 1.0f, 0.0f));
    hash_ = vsg::uivec4Array::create(kHash, vsg::uivec4(0, 0, 0, 0));
    brickCoords_ = vsg::ivec4Array::create(kMaxBricks, vsg::ivec4(0, 0, 0, 0));
    brickMeta_ = vsg::ivec4Array::create(kMaxBricks, vsg::ivec4(0, 0, 0, 0));
    unpackParams_ = vsg::uivec4Array::create(1, vsg::uivec4(0, 0, 0, 0));
    for (vsg::Data* d : {static_cast<vsg::Data*>(rows_.get()), static_cast<vsg::Data*>(frame_.get()),
                         static_cast<vsg::Data*>(hash_.get()), static_cast<vsg::Data*>(brickCoords_.get()),
                         static_cast<vsg::Data*>(brickMeta_.get()), static_cast<vsg::Data*>(unpackParams_.get())})
        d->properties.dataVariance = vsg::DYNAMIC_DATA;
    atlasSampler_ = vsg::Sampler::create();
    atlasSampler_->minFilter = atlasSampler_->magFilter = VK_FILTER_LINEAR;
    atlasSampler_->mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    atlasSampler_->addressModeU = atlasSampler_->addressModeV = atlasSampler_->addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    atlasSampler_->maxLod = 0.0f;

    vsg::ref_ptr<vsg::DescriptorBuffer> sharedHashDesc = vsg::DescriptorBuffer::create(hash_, 5, 0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER);
    if (interopEnabled_) {
        atlasImage_ = vsg::Image::create();
        atlasImage_->imageType = VK_IMAGE_TYPE_3D;
        atlasImage_->format = VK_FORMAT_R16G16_SFLOAT;
        atlasImage_->extent = VkExtent3D{kAtlas, kAtlas, kAtlas};
        atlasImage_->mipLevels = 1;
        atlasImage_->arrayLayers = 1;
        atlasImage_->samples = VK_SAMPLE_COUNT_1_BIT;
        atlasImage_->tiling = VK_IMAGE_TILING_OPTIMAL;
        atlasImage_->usage = VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        auto atlasView = vsg::ImageView::create(atlasImage_, VK_IMAGE_ASPECT_COLOR_BIT);
        atlasView->viewType = VK_IMAGE_VIEW_TYPE_3D;
        atlasSampleInfo_ = vsg::ImageInfo::create(atlasSampler_, atlasView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
        auto brickMetaDesc = vsg::DescriptorBuffer::create(brickMeta_, 1, 0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER);
        auto unpackParamsDesc = vsg::DescriptorBuffer::create(unpackParams_, 4, 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER);
        unpackParams_->set(0, vsg::uivec4(interopInfo_.dim[0], interopInfo_.dim[1],
                                          static_cast<std::uint32_t>(interopInfo_.tableOffsetBytes / 8ull), 0u));
        interopUnpack_ = InteropUnpack::create(interopInfo_, unpackShader, brickMetaDesc, sharedHashDesc, unpackParamsDesc, atlasImage_, atlasView);
        lightRoot_->addChild(interopUnpack_);
    } else {
        // the texture's data is the front buffer's own memory (not a copy: 12 MB a step is then copied once, to the GPU)
        vsg::Data::Properties properties{VK_FORMAT_R16G16_SFLOAT};
        properties.dataVariance = vsg::DYNAMIC_DATA;
        properties.allocatorType = vsg::ALLOCATOR_TYPE_NO_DELETE;
        atlas_ = vsg::usvec2Array3D::create(kAtlas, kAtlas, kAtlas, front_->atlas.data(), properties);
    }
    auto makeAtlasDescriptor = [&](std::uint32_t binding) -> vsg::ref_ptr<vsg::DescriptorImage> {
        if (interopEnabled_) return vsg::DescriptorImage::create(atlasSampleInfo_, binding, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER);
        return vsg::DescriptorImage::create(atlasSampler_, atlas_, binding, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER);
    };

    // Precomputed 3D sun & sky transmittance grid (80^3 RG16F, one 5x5x5 brick per active Flow leaf; VIS-M12).
    {
        auto lightImage = vsg::Image::create();
        lightImage->imageType = VK_IMAGE_TYPE_3D;
        lightImage->format = VK_FORMAT_R16G16_SFLOAT;
        lightImage->extent = VkExtent3D{kLightAtlas, kLightAtlas, kLightAtlas};
        lightImage->mipLevels = 1;
        lightImage->arrayLayers = 1;
        lightImage->samples = VK_SAMPLE_COUNT_1_BIT;
        lightImage->tiling = VK_IMAGE_TILING_OPTIMAL;
        lightImage->usage = VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
        auto lightView = vsg::ImageView::create(lightImage, VK_IMAGE_ASPECT_COLOR_BIT);
        lightView->viewType = VK_IMAGE_VIEW_TYPE_3D;
        auto lightSampler = vsg::Sampler::create();
        lightSampler->minFilter = lightSampler->magFilter = VK_FILTER_LINEAR;
        lightSampler->mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
        lightSampler->addressModeU = lightSampler->addressModeV = lightSampler->addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        lightSampler->maxLod = 0.0f;
        lightSampleInfo_ = vsg::ImageInfo::create(lightSampler, lightView, VK_IMAGE_LAYOUT_GENERAL);
        auto lightStorageInfo = vsg::ImageInfo::create(vsg::ref_ptr<vsg::Sampler>{}, lightView, VK_IMAGE_LAYOUT_GENERAL);

        const VkShaderStageFlags cs = VK_SHADER_STAGE_COMPUTE_BIT;
        auto lightSetLayout = vsg::DescriptorSetLayout::create(vsg::DescriptorSetLayoutBindings{
            {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, cs, nullptr},
            {1, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, cs, nullptr},
            {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, cs, nullptr},
            {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, cs, nullptr},
            {4, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, cs, nullptr},
            {5, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, cs, nullptr},
            {10, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, cs, nullptr}});
        auto lightPipelineLayout = vsg::PipelineLayout::create(vsg::DescriptorSetLayouts{lightSetLayout}, vsg::PushConstantRanges{});
        auto lightSet = vsg::DescriptorSet::create(
            lightSetLayout,
            vsg::Descriptors{vsg::DescriptorBuffer::create(rows_, 0, 0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER),
                             vsg::DescriptorBuffer::create(frame_, 1, 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER),
                             makeAtlasDescriptor(2),
                             vsg::DescriptorImage::create(noiseShape_, 3, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER),
                             vsg::DescriptorBuffer::create(brickCoords_, 4, 0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER),
                             sharedHashDesc,
                             vsg::DescriptorImage::create(lightStorageInfo, 10, 0, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE)});
        auto pass = vsg::Group::create();
        auto begin = vsg::PipelineBarrier::create(VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                                                  VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0);
        begin->imageMemoryBarriers.push_back(vsg::ImageMemoryBarrier::create(
            VK_ACCESS_SHADER_READ_BIT, VK_ACCESS_SHADER_WRITE_BIT, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL,
            VK_QUEUE_FAMILY_IGNORED, VK_QUEUE_FAMILY_IGNORED, lightImage, VkImageSubresourceRange{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1}));
        pass->addChild(begin);
        auto computeGroup = vsg::StateGroup::create();
        computeGroup->add(vsg::BindComputePipeline::create(vsg::ComputePipeline::create(lightPipelineLayout, lightShader)));
        computeGroup->add(vsg::BindDescriptorSet::create(VK_PIPELINE_BIND_POINT_COMPUTE, lightPipelineLayout, 0, lightSet));
        lightDispatch_ = vsg::Dispatch::create(1, 1, 1);
        computeGroup->addChild(lightDispatch_);
        pass->addChild(computeGroup);
        auto done = vsg::PipelineBarrier::create(VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                                                 VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0);
        done->memoryBarriers.push_back(vsg::MemoryBarrier::create(VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT));
        pass->addChild(done);
        lightSwitch_ = vsg::Switch::create();
        lightSwitch_->addChild(true, pass); // kept ON until compiled() so VSG compiles the compute pipeline
        lightRoot_->addChild(lightSwitch_);
    }

    const VkShaderStageFlags both = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
    vsg::DescriptorSetLayoutBindings bindings{{0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, both, nullptr},
                                              {1, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, both, nullptr},
                                              {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
                                              {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
                                              {4, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
                                              {5, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr}};
    for (std::uint32_t b : {6u, 7u, 8u, 20u}) bindings.push_back({b, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, both, nullptr});
    auto setLayout = vsg::DescriptorSetLayout::create(bindings);
    auto layout = vsg::PipelineLayout::create(vsg::DescriptorSetLayouts{setLayout}, vsg::PushConstantRanges{{VK_SHADER_STAGE_VERTEX_BIT, 0, 128}});
    vsg::Descriptors descriptors{vsg::DescriptorBuffer::create(rows_, 0, 0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER),
                                 vsg::DescriptorBuffer::create(frame_, 1, 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER),
                                 makeAtlasDescriptor(2),
                                 vsg::DescriptorImage::create(noiseShape_, 3, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER),
                                 vsg::DescriptorImage::create(lightSampleInfo_, 4, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER),
                                 sharedHashDesc};
    for (const auto& d : tables.descriptors()) descriptors.push_back(d);
    auto set = vsg::DescriptorSet::create(setLayout, descriptors);

    // premultiplied over, depth tested and not written; each page's box by its far faces (as a detonation's), the
    // pages far to near (fallback when buildOffscreen is not used)
    auto raster = vsg::RasterizationState::create();
    raster->cullMode = VK_CULL_MODE_FRONT_BIT;
    auto assembly = vsg::InputAssemblyState::create();
    assembly->topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP;
    auto depth = vsg::DepthStencilState::create();
    depth->depthWriteEnable = VK_FALSE;
    auto blend = vsg::ColorBlendState::create();
    blend->attachments = {VkPipelineColorBlendAttachmentState{
        VK_TRUE, VK_BLEND_FACTOR_ONE, VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA, VK_BLEND_OP_ADD, VK_BLEND_FACTOR_ONE,
        VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA, VK_BLEND_OP_ADD,
        VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT}};
    vsg::GraphicsPipelineStates states{vsg::VertexInputState::create(), assembly, raster, vsg::MultisampleState::create(), blend, depth};
    if (coarseShading) {
        states.push_back(vsg::DynamicState::create(
            VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR, VK_DYNAMIC_STATE_FRAGMENT_SHADING_RATE_KHR));
        shadingRate_ = ShadingRate::create();
    }
    auto group = vsg::StateGroup::create();
    group->add(vsg::BindGraphicsPipeline::create(vsg::GraphicsPipeline::create(layout, stages, states)));
    group->add(vsg::BindDescriptorSet::create(VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, set));
    draw_ = vsg::Draw::create(14, 0, 0, 0);
    if (shadingRate_) group->addChild(shadingRate_);
    group->addChild(draw_);
    at_ = vsg::MatrixTransform::create();
    at_->addChild(group);
    switch_->addChild(true, at_);
    LOG_INFO("world") << "NVIDIA Flow: fire and smoke solved at " << kCellM << " m, up to " << kBricks * kBricks * kBricks << " leaves drawn";
}

bool FlowVolumes::buildOffscreen(vsg::ref_ptr<vsg::ImageInfo> sceneDepth, std::uint32_t width, std::uint32_t height) {
    if (!available() || offscreen_ || !lightSampleInfo_ || !sceneDepth || shaderDir_.empty()) return offscreen_;
    const std::string cap = "#define BLACKBODY_AT " + std::to_string(kRows) + "\n#define BLACKBODY_ROWS " + std::to_string(SunlitBlackbody::kRows) +
                            "\n#define PAGES_AT " + std::to_string(kPagesAt) + "\n#define FLOW_BRICKS " + std::to_string(kBricks) +
                            "\n#define FLOW_BRICK " + std::to_string(kBrick) + "\n#define FLOW_LIGHT_BRICK " + std::to_string(kLightBrick) +
                            "\n#define FLOW_HASH " + std::to_string(kHash) + "\n";
    auto marchShader = loadCloudShader(shaderDir_, "flow_march.comp", VK_SHADER_STAGE_COMPUTE_BIT, cap);
    auto compVert = loadCloudShader(shaderDir_, "flow_composite.vert", VK_SHADER_STAGE_VERTEX_BIT);
    auto compFrag = loadCloudShader(shaderDir_, "flow_composite.frag", VK_SHADER_STAGE_FRAGMENT_BIT);
    auto compiler = vsg::ShaderCompiler::create();
    vsg::ShaderStages marchStages{marchShader};
    vsg::ShaderStages compStages{compVert, compFrag};
    if (!marchShader || !compVert || !compFrag || !compiler->supported() || !compiler->compile(marchStages) || !compiler->compile(compStages)) {
        LOG_WARN("world") << "NVIDIA Flow offscreen half-res shaders did not build; falling back to direct page draw";
        return false;
    }

    unsigned sw = 0, sh = 0;
    platform::screenSize(sw, sh);
    const std::uint32_t maxW = std::max({width, sw, 1u});
    const std::uint32_t maxH = std::max({height, sh, 1u});
    // Genuine half-resolution offscreen raymarch targets (clamped at 2048x1152 for 4K displays),
    // saving ~4x offscreen VRAM & fill-rate on 1080p/1440p 8 GB GPUs.
    allocHalfW_ = std::clamp((maxW + 1u) / 2u, 1u, 2048u);
    allocHalfH_ = std::clamp((maxH + 1u) / 2u, 1u, 1152u);

    const auto makeImage = [&](VkFormat format) {
        auto img = vsg::Image::create();
        img->imageType = VK_IMAGE_TYPE_2D;
        img->format = format;
        img->extent = VkExtent3D{allocHalfW_, allocHalfH_, 1};
        img->mipLevels = 1;
        img->arrayLayers = 1;
        img->samples = VK_SAMPLE_COUNT_1_BIT;
        img->tiling = VK_IMAGE_TILING_OPTIMAL;
        img->usage = VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
        return img;
    };
    auto halfColor = makeImage(VK_FORMAT_R16G16B16A16_SFLOAT);
    auto halfFront = makeImage(VK_FORMAT_R32G32_SFLOAT);
    auto halfColorView = vsg::ImageView::create(halfColor, VK_IMAGE_ASPECT_COLOR_BIT);
    auto halfFrontView = vsg::ImageView::create(halfFront, VK_IMAGE_ASPECT_COLOR_BIT);
    auto nearest = vsg::Sampler::create();
    nearest->minFilter = nearest->magFilter = VK_FILTER_NEAREST;
    nearest->mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    nearest->addressModeU = nearest->addressModeV = nearest->addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    nearest->maxLod = 0.0f;

    marchParams_ = vsg::vec4Array::create(11, vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));
    marchParams_->properties.dataVariance = vsg::DYNAMIC_DATA;
    compositeParams_ = vsg::vec4Array::create(8, vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));
    compositeParams_->properties.dataVariance = vsg::DYNAMIC_DATA;
    compositeParams_->set(6, vsg::vec4(0.0f, 0.0f, -1.0f, -1.0f)); // safe discard until active

    // Half-res front-to-back compute raymarch pass (betweenPass).
    {
        const VkShaderStageFlags cs = VK_SHADER_STAGE_COMPUTE_BIT;
        vsg::DescriptorSetLayoutBindings bindings{
            {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, cs, nullptr},
            {1, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, cs, nullptr},
            {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, cs, nullptr},
            {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, cs, nullptr},
            {4, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, cs, nullptr},
            {5, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, cs, nullptr},
            {11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, cs, nullptr},
            {12, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, cs, nullptr},
            {13, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, cs, nullptr},
            {14, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, cs, nullptr}};
        for (std::uint32_t b : {6u, 7u, 8u, 20u}) bindings.push_back({b, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, cs, nullptr});
        auto marchSetLayout = vsg::DescriptorSetLayout::create(bindings);
        auto marchLayout = vsg::PipelineLayout::create(vsg::DescriptorSetLayouts{marchSetLayout}, vsg::PushConstantRanges{});
        vsg::Descriptors desc{
            vsg::DescriptorBuffer::create(rows_, 0, 0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER),
            vsg::DescriptorBuffer::create(frame_, 1, 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER),
            interopEnabled_ ? vsg::DescriptorImage::create(atlasSampleInfo_, 2, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER)
                            : vsg::DescriptorImage::create(atlasSampler_, atlas_, 2, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER),
            vsg::DescriptorImage::create(noiseShape_, 3, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER),
            vsg::DescriptorImage::create(lightSampleInfo_, 4, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER),
            vsg::DescriptorBuffer::create(hash_, 5, 0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER),
            vsg::DescriptorBuffer::create(marchParams_, 11, 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER),
            vsg::DescriptorImage::create(sceneDepth, 12, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER),
            vsg::DescriptorImage::create(vsg::ImageInfo::create(vsg::ref_ptr<vsg::Sampler>{}, halfColorView, VK_IMAGE_LAYOUT_GENERAL), 13, 0,
                                         VK_DESCRIPTOR_TYPE_STORAGE_IMAGE),
            vsg::DescriptorImage::create(vsg::ImageInfo::create(vsg::ref_ptr<vsg::Sampler>{}, halfFrontView, VK_IMAGE_LAYOUT_GENERAL), 14, 0,
                                         VK_DESCRIPTOR_TYPE_STORAGE_IMAGE)};
        for (const auto& d : tables_.descriptors()) desc.push_back(d);
        auto marchSet = vsg::DescriptorSet::create(marchSetLayout, desc);

        auto pass = vsg::Group::create();
        auto begin = vsg::PipelineBarrier::create(VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT,
                                                  VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0);
        for (const auto& img : {halfColor, halfFront})
            begin->imageMemoryBarriers.push_back(vsg::ImageMemoryBarrier::create(
                VK_ACCESS_SHADER_READ_BIT, VK_ACCESS_SHADER_WRITE_BIT, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL,
                VK_QUEUE_FAMILY_IGNORED, VK_QUEUE_FAMILY_IGNORED, img, VkImageSubresourceRange{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1}));
        pass->addChild(begin);

        auto group = vsg::StateGroup::create();
        group->add(vsg::BindComputePipeline::create(vsg::ComputePipeline::create(marchLayout, marchShader)));
        group->add(vsg::BindDescriptorSet::create(VK_PIPELINE_BIND_POINT_COMPUTE, marchLayout, 0, marchSet));
        marchDispatch_ = vsg::Dispatch::create(1, 1, 1);
        group->addChild(marchDispatch_);
        pass->addChild(group);

        auto done = vsg::PipelineBarrier::create(VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0);
        done->memoryBarriers.push_back(vsg::MemoryBarrier::create(VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT));
        pass->addChild(done);

        marchSwitch_ = vsg::Switch::create();
        marchSwitch_->addChild(true, pass); // kept ON until compiled()
        marchRoot_->addChild(marchSwitch_);
    }

    // Full-resolution depth-aware bilateral composite draw (overScene).
    {
        const VkShaderStageFlags fs = VK_SHADER_STAGE_FRAGMENT_BIT;
        auto compSetLayout = vsg::DescriptorSetLayout::create(vsg::DescriptorSetLayoutBindings{
            {0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, fs, nullptr},
            {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, fs, nullptr},
            {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, fs, nullptr},
            {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, fs, nullptr}});
        auto compLayout = vsg::PipelineLayout::create(vsg::DescriptorSetLayouts{compSetLayout},
                                                      vsg::PushConstantRanges{{VK_SHADER_STAGE_VERTEX_BIT, 0, 128}});
        halfFrontInfo_ = vsg::ImageInfo::create(nearest, halfFrontView, VK_IMAGE_LAYOUT_GENERAL);
        auto compSet = vsg::DescriptorSet::create(
            compSetLayout,
            vsg::Descriptors{vsg::DescriptorBuffer::create(compositeParams_, 0, 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER),
                             vsg::DescriptorImage::create(sceneDepth, 1, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER),
                             vsg::DescriptorImage::create(vsg::ImageInfo::create(nearest, halfColorView, VK_IMAGE_LAYOUT_GENERAL), 2, 0,
                                                          VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER),
                             vsg::DescriptorImage::create(halfFrontInfo_, 3, 0,
                                                          VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER)});
        auto raster = vsg::RasterizationState::create();
        raster->cullMode = VK_CULL_MODE_NONE;
        auto depth = vsg::DepthStencilState::create();
        depth->depthTestEnable = VK_FALSE;
        depth->depthWriteEnable = VK_FALSE;
        auto blend = vsg::ColorBlendState::create();
        blend->attachments = {VkPipelineColorBlendAttachmentState{
            VK_TRUE, VK_BLEND_FACTOR_ONE, VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA, VK_BLEND_OP_ADD, VK_BLEND_FACTOR_ONE,
            VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA, VK_BLEND_OP_ADD,
            VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT}};
        vsg::GraphicsPipelineStates states{vsg::VertexInputState::create(), vsg::InputAssemblyState::create(), raster,
                                           vsg::MultisampleState::create(), blend, depth};
        auto group = vsg::StateGroup::create();
        group->add(vsg::BindGraphicsPipeline::create(vsg::GraphicsPipeline::create(compLayout, compStages, states)));
        group->add(vsg::BindDescriptorSet::create(VK_PIPELINE_BIND_POINT_GRAPHICS, compLayout, 0, compSet));
        group->addChild(vsg::Draw::create(3, 1, 0, 0));
        compositeSwitch_ = vsg::Switch::create();
        compositeSwitch_->addChild(true, group); // kept ON until compiled()
        compositeRoot_->addChild(compositeSwitch_);
    }

    offscreen_ = true;
    setScreen(width, height);
    LOG_INFO("world") << "NVIDIA Flow: offscreen half-res front-to-back raymarch + bilateral composite ready (" << allocHalfW_ << "x" << allocHalfH_ << ")";
    return true;
}

void FlowVolumes::compiled() {
    if (offscreen_ && switch_) switch_->setAllChildren(false);
    if (lightSwitch_) lightSwitch_->setAllChildren(false);
    if (marchSwitch_) marchSwitch_->setAllChildren(false);
    if (compositeSwitch_) compositeSwitch_->setAllChildren(false);
}

void FlowVolumes::setAircraft(std::size_t slot, double wingspanM, double massKg) {
    if (slot >= aircraft_.size()) aircraft_.resize(slot + 1, vsg::dvec2(0.0, 0.0));
    aircraft_[slot] = vsg::dvec2(std::max(wingspanM, 0.0), std::max(massKg, 0.0));
}

double FlowVolumes::nearFieldThinning() { return -std::log(1.0 - ff::kSmokeDilution); }

void FlowVolumes::setScreen(std::uint32_t width, std::uint32_t height) {
    screenWidth_ = std::max<std::uint32_t>(width, 1);
    screenHeight_ = std::max<std::uint32_t>(height, 1);
    coarse_ = shadingRate_ && static_cast<double>(width) * static_cast<double>(height) >= 2.0e6 ? 2u : 1u;
    if (shadingRate_) static_cast<ShadingRate*>(shadingRate_.get())->size = coarse_;
}

void FlowVolumes::setVisible(bool on) {
    if (on == visible_) return;
    visible_ = on;
    if (switch_) switch_->setAllChildren(on && !offscreen_);
    if (!on) clear();
}

void FlowVolumes::clear() {
    bursts_.clear();
    leaks_.clear();
    pools_.clear();
    craterPoolCenters_.clear();
    groundPlane_ = {};
    groundCarrierId_ = effects::kNoCarrier;
    haveOrigin_ = false;
    lastTime_ = -1.0;
    stepIndex_ = -1;
    quietSince_ = -1.0;
    cleared_ = true;
    lightValid_ = false;
    active_ = false;
    {
        // what the solver was asked and has packed since is of the grid before
        std::lock_guard<std::mutex> lock(mutex_);
        ++epoch_;
        jobs_.clear();
    }
    if (draw_) draw_->instanceCount = 0;
    if (lightSwitch_) lightSwitch_->setAllChildren(false);
    if (marchSwitch_) marchSwitch_->setAllChildren(false);
    if (compositeSwitch_) compositeSwitch_->setAllChildren(false);
}

vsg::dvec3 FlowVolumes::windLocal() const {
    // blowing towards from + 180 degrees
    const double from = vsg::radians(air_.windFromDeg);
    return vsg::dvec3(-std::sin(from), -std::cos(from), 0.0) * air_.windMs;
}

vsg::dvec3 FlowVolumes::toAir(const vsg::dvec3& ecef, double t) const {
    const vsg::dvec3 d = ecef - origin_;
    return vsg::dvec3(vsg::dot(d, east_), vsg::dot(d, north_), vsg::dot(d, up_)) - windLocal() * (t - originTime_);
}

vsg::dvec3 FlowVolumes::velocityToAir(const vsg::dvec3& v) const {
    return vsg::dvec3(vsg::dot(v, east_), vsg::dot(v, north_), vsg::dot(v, up_)) - windLocal();
}

void FlowVolumes::origin(const vsg::dvec3& at, double t, const vsg::EllipsoidModel& ellipsoid) {
    if (haveOrigin_) return;
    const vsg::dvec3 lla = ellipsoid.convertECEFToLatLongAltitude(at);
    const double lat = vsg::radians(lla.x), lon = vsg::radians(lla.y); // (vsg's are degrees)
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    origin_ = at;
    originTime_ = t;
    east_ = vsg::dvec3(-so, co, 0.0);
    north_ = vsg::dvec3(-sl * co, -sl * so, cl);
    up_ = vsg::dvec3(cl * co, cl * so, sl);
    haveOrigin_ = true;
}

void FlowVolumes::add(const ipc::EngagementEvent& event, const vsg::EllipsoidModel& ellipsoid,
                      Span<const effects::CarrierState> carriers) {
    if (!available()) return;
    const bool fire = event.kind == static_cast<std::uint8_t>(ipc::EngagementKind::Fire);
    if (event.kind != static_cast<std::uint8_t>(ipc::EngagementKind::Detonation) && !fire) return;
    vsg::dvec3 at(event.positionEcef[0], event.positionEcef[1], event.positionEcef[2]);
    const vsg::dvec3 surfaceEcef = at;
    const vsg::dvec3 velocity(event.velocityEcef[0], event.velocityEcef[1], event.velocityEcef[2]);
    // Check whether this surface impact/fire occurs on a live steaming aircraft carrier flight deck/superstructure.
    effects::CarrierId hitCarrierId = effects::kNoCarrier;
    double hitShipLocal[3] = {0.0, 0.0, 0.0};
    if (!carriers.empty()) {
        double bestDist2 = 230.0 * 230.0;
        for (const auto& cs : carriers) {
            const double relEcef[3] = {
                surfaceEcef.x - cs.positionEcef[0],
                surfaceEcef.y - cs.positionEcef[1],
                surfaceEcef.z - cs.positionEcef[2]
            };
            const double d2 = relEcef[0] * relEcef[0] + relEcef[1] * relEcef[1] + relEcef[2] * relEcef[2];
            if (d2 > bestDist2) continue;
            double loc[3] = {};
            effects::carrier_math::mulMat3TVec(cs.rotationShipToEcef, relEcef, loc);
            const double halfLen = 0.5 * cs.geometry.lengthM + 10.0;
            const double halfBeam = 0.5 * cs.geometry.flightDeckWidthM + 10.0;
            if (std::abs(loc[0]) <= halfLen && std::abs(loc[1]) <= halfBeam &&
                loc[2] <= 4.0 && loc[2] >= -(cs.geometry.deckHeightMslM + 50.0)) {
                bestDist2 = d2;
                hitCarrierId = cs.id;
                const double clX = std::clamp(loc[0], -0.5 * cs.geometry.lengthM + 2.0, 0.5 * cs.geometry.lengthM - 2.0);
                double yP = -25.0, yS = 25.0;
                double clY = loc[1];
                if (cs.geometry.deckEdgesAtX(clX, yP, yS)) {
                    clY = std::clamp(loc[1], yP + 1.5, yS - 1.5);
                }
                hitShipLocal[0] = clX;
                hitShipLocal[1] = clY;
                hitShipLocal[2] = -cs.geometry.deckSurfaceHeightLocalM(clX, clY);
            }
        }
    }

    // a ground/deck strike's spill (its Fire event has the surface normal): its cloud of fuel stands on the surface,
    // bounded below by the solid ground/deck collider (B-53), and leaves a burning surface pool slick.
    const vsg::dvec3 normal(event.normalEcef[0], event.normalEcef[1], event.normalEcef[2]);
    const bool groundStrike = fire && event.amountKg >= 1e-2 && vsg::length(normal) > 0.5;
    // Preserve exact physical EngagementEvent::amountKg while capping Flow's volumetric spill mass so 100+ ton bomber
    // crashes form towering ~71 m multi-lobe fireballs with black soot billows inside Flow's 4096-leaf sparse atlas!
    const double visualSpillKg = fire ? (event.amountKg >= 1e-2 ? std::min(event.amountKg, 1800.0) : 0.0) : event.amountKg;
    const double visualPoolKg = std::min(event.amountKg, 2500.0);
    if (groundStrike)
        // Hug the terrain/deck/mountain surface so the lower expansion collides with groundPlane_ and rolls radially
        // along the true surface slope rather than inflating in mid-air or burrowing into rock/steel!
        at += vsg::normalize(normal) * (0.38 * std::cbrt(visualSpillKg));
    origin(at, event.simTime, ellipsoid);
    const double altitude = ellipsoid.convertECEFToLatLongAltitude(at).z;
    const double pressure = flowfires::pressureAt(air_, altitude);
    const vsg::dvec3 p = toAir(at, event.simTime), v = velocityToAir(velocity);
    if (groundStrike) {
        const vsg::dvec3 surf = toAir(surfaceEcef, event.simTime);
        const vsg::dvec3 nUnit = vsg::normalize(normal);
        const vsg::dvec3 nLocal = vsg::normalize(vsg::dvec3(vsg::dot(nUnit, east_), vsg::dot(nUnit, north_), vsg::dot(nUnit, up_)));
        groundPlane_.enabled = true;
        groundPlane_.z = surf.z;
        groundPlane_.centerX = surf.x;
        groundPlane_.centerY = surf.y;
        groundPlane_.normal[0] = nLocal.x;
        groundPlane_.normal[1] = nLocal.y;
        groundPlane_.normal[2] = nLocal.z;
        groundPlane_.halfExtent = (hitCarrierId != effects::kNoCarrier) ? 165.0 : 250.0;
        groundCarrierId_ = hitCarrierId;
        if (event.rateKgS > 0.0) {
            PoolFire pool;
            pool.spilledKg = visualPoolKg;
            // SFPE JP-5 / JP-8 surface pool burning rate (~0.055 kg/(m^2*s) over slick area, capped at 4 kg/s).
            const double poolR = ff::poolRadius(visualPoolKg);
            const double sfpeRate = 0.055 * 3.141592653589793 * poolR * poolR;
            pool.rateKgS = std::clamp(event.rateKgS, 0.4, std::max(4.0, sfpeRate));
            pool.since = event.simTime;
            pool.pressurePa = pressure;
            pool.at[0] = surf.x, pool.at[1] = surf.y, pool.at[2] = surf.z;
            pool.luid = nextLuid_;
            pool.ownerSlot = event.slot;
            pool.carrierId = hitCarrierId;
            pool.shipLocalPos[0] = hitShipLocal[0];
            pool.shipLocalPos[1] = hitShipLocal[1];
            pool.shipLocalPos[2] = hitShipLocal[2];
            nextLuid_ += 24;
            if (pools_.size() >= 64u) pools_.erase(pools_.begin());
            pools_.push_back(pool);
        }
    }
    if (fire) {
        // what leaks and burns on, from its component (written again as it changes; 0: it is out)
        const std::string component(event.name, ::strnlen(event.name, sizeof event.name));
        Leak* leak = nullptr;
        for (Leak& l : leaks_)
            if (l.slot == event.slot && l.component == component) leak = &l;
        if (!leak && event.rateKgS > 0.0) {
            if (leaks_.size() >= 128u) leaks_.erase(leaks_.begin());
            leaks_.push_back(Leak{event.slot, component, 0.0, event.simTime, nextLuid_});
            nextLuid_ += 2;
            leak = &leaks_.back();
        }
        if (leak) {
            leak->rateKgS = std::max(event.rateKgS, 0.0);
            LOG_INFO("world") << "Flow: " << component << " on slot " << event.slot << " leaks " << leak->rateKgS << " kg/s from t=" << event.simTime;
        }
        // When a wreck fire is explicitly quenched (e.g., overboard plunge into ocean or fuel exhausted),
        // extinguish any non-deck-slick wreck PoolFire bound to this slot.
        if (event.rateKgS <= 0.0 && event.amountKg <= 0.0) {
            pools_.erase(std::remove_if(pools_.begin(), pools_.end(),
                                        [&](const PoolFire& pf) {
                                            return pf.ownerSlot == event.slot && pf.carrierId == effects::kNoCarrier;
                                        }),
                         pools_.end());
        }
    }
    if (!(visualSpillKg > 0.0)) return;
    Burst b;
    b.detonation = !fire;
    b.time = event.simTime;
    b.amountKg = visualSpillKg;
    b.pressurePa = pressure;
    b.at[0] = p.x, b.at[1] = p.y, b.at[2] = p.z;
    vsg::dvec3 motion = v; // a spill: the hole's path
    if (b.detonation) {
        // its products leave with the warhead's momentum, shared with the air the fireball takes in
        const double R = 0.5 * ff::detonationDiameter(event.amountKg, pressure);
        const double T = std::max(216.65, air_.seaLevelK - 0.0065 * altitude);
        const double air = pressure / (287.05 * T) * 4.0 / 3.0 * 3.141592653589793 * R * R * R;
        motion = v * (event.amountKg / (event.amountKg + air));
    }
    b.motion[0] = motion.x, b.motion[1] = motion.y, b.motion[2] = motion.z;
    b.luid = nextLuid_;
    nextLuid_ += 24;
    if (bursts_.size() >= 128u) bursts_.erase(bursts_.begin());
    bursts_.push_back(b);
    LOG_INFO("world") << "Flow: " << (fire ? "a fire's spill" : "a detonation") << " at t=" << event.simTime << " s, " << event.amountKg
                      << " kg" << (fire ? "" : " TNT") << " at " << altitude << " m";
}

void FlowVolumes::update(double now, Span<const sim::VehicleState> states, const std::vector<unsigned char>& alive, const VehicleVisuals& visuals,
                         const vsg::dmat4& projection, const vsg::dvec3& eye, const vsg::EllipsoidModel& ellipsoid, const vsg::dvec3& sunEcef,
                         const vsg::dmat4* view, const ipc::DebrisFrameV1* debris,
                         Span<const effects::CarrierState> carriers) {
    if (!available() || !visible_) return;
    const auto t0 = std::chrono::steady_clock::now();
    // (a replay's seek back: start over)
    if (lastTime_ >= 0.0 && now < lastTime_ - 0.25) clear();
    lastTime_ = now;

    const auto findCarrierById = [&](effects::CarrierId cid) -> const effects::CarrierState* {
        if (cid == effects::kNoCarrier) return nullptr;
        for (const auto& cs : carriers) {
            if (cs.id == cid) return &cs;
        }
        return nullptr;
    };

    // Presentation-only ground/deck crater residual fire/smoke: derived directly from grounded burning
    // munition/deck crater debris cores in DebrisFrameV1 so World::detonate() never emits synthetic Fire events.
    if (debris && !debris->bodies.empty()) {
        for (const auto& b : debris->bodies) {
            if (b.archetype != static_cast<std::uint8_t>(ipc::DebrisArchetypeV1::BurningChunk)) continue;
            if ((b.flags & ipc::kDebrisFlagBurning) == 0u || (b.flags & ipc::kDebrisFlagGrounded) == 0u ||
                (b.flags & ipc::kDebrisFlagWater) != 0u)
                continue;
            if (ipc::debrisPartTagV1(b.flags) != ipc::DebrisPartTagV1::Generic) continue;
            if (b.ageS > 3.0f) continue;

            const vsg::dvec3 pEcef(b.positionEcef[0], b.positionEcef[1], b.positionEcef[2]);
            effects::CarrierId chunkCarrierId = effects::kNoCarrier;
            double chunkShipLocal[3] = {0.0, 0.0, 0.0};
            for (const auto& cs : carriers) {
                const double relEcef[3] = {pEcef.x - cs.positionEcef[0], pEcef.y - cs.positionEcef[1], pEcef.z - cs.positionEcef[2]};
                if (relEcef[0] * relEcef[0] + relEcef[1] * relEcef[1] + relEcef[2] * relEcef[2] > 230.0 * 230.0) continue;
                double loc[3] = {};
                effects::carrier_math::mulMat3TVec(cs.rotationShipToEcef, relEcef, loc);
                if (cs.geometry.isPointOnDeck(loc[0], loc[1]) &&
                    std::abs(loc[2] + cs.geometry.deckSurfaceHeightLocalM(loc[0], loc[1])) <= 6.0) {
                    chunkCarrierId = cs.id;
                    chunkShipLocal[0] = loc[0];
                    chunkShipLocal[1] = loc[1];
                    chunkShipLocal[2] = -cs.geometry.deckSurfaceHeightLocalM(loc[0], loc[1]);
                    break;
                }
            }

            bool alreadyTracked = false;
            if (chunkCarrierId != effects::kNoCarrier) {
                for (const PoolFire& pf : pools_) {
                    if (pf.carrierId == chunkCarrierId) {
                        const double dx = pf.shipLocalPos[0] - chunkShipLocal[0];
                        const double dy = pf.shipLocalPos[1] - chunkShipLocal[1];
                        if (dx * dx + dy * dy < 144.0) {
                            alreadyTracked = true;
                            break;
                        }
                    }
                }
            } else {
                for (const vsg::dvec3& c : craterPoolCenters_) {
                    if (vsg::length2(pEcef - c) < 144.0) { // within 12 m belongs to the same crater cluster
                        alreadyTracked = true;
                        break;
                    }
                }
            }
            if (alreadyTracked) continue;
            if (chunkCarrierId == effects::kNoCarrier) craterPoolCenters_.push_back(pEcef);
            origin(pEcef, now, ellipsoid);
            const double alt = ellipsoid.convertECEFToLatLongAltitude(pEcef).z;
            const double pressure = flowfires::pressureAt(air_, alt);
            const vsg::dvec3 surf = toAir(pEcef, now);
            if (!groundPlane_.enabled) {
                groundPlane_.enabled = true;
                groundPlane_.z = surf.z;
                groundPlane_.centerX = surf.x;
                groundPlane_.centerY = surf.y;
                groundPlane_.normal[0] = 0.0;
                groundPlane_.normal[1] = 0.0;
                groundPlane_.normal[2] = 1.0;
                groundPlane_.halfExtent = (chunkCarrierId != effects::kNoCarrier) ? 165.0 : 250.0;
                groundCarrierId_ = chunkCarrierId;
            }
            const double ext = std::clamp(static_cast<double>(b.halfExtentsM[0]), 0.3, 3.0);
            PoolFire pool;
            pool.spilledKg = std::clamp(45.0 * ext * ext, 18.0, 140.0);
            pool.rateKgS = std::clamp(0.65 * ext, 0.55, 2.6);
            pool.since = std::max(0.0, now - static_cast<double>(b.ageS));
            pool.pressurePa = pressure;
            pool.at[0] = surf.x; pool.at[1] = surf.y; pool.at[2] = surf.z;
            pool.luid = nextLuid_;
            pool.carrierId = chunkCarrierId;
            pool.shipLocalPos[0] = chunkShipLocal[0];
            pool.shipLocalPos[1] = chunkShipLocal[1];
            pool.shipLocalPos[2] = chunkShipLocal[2];
            nextLuid_ += 24;
            if (pools_.size() >= 64u) pools_.erase(pools_.begin());
            pools_.push_back(pool);
        }
    }

    // Collect top burning structural debris chunks (mid-air ruptured fuselage/wings) so real NVIDIA Flow
    // volumetric flames and pitch-black hydrocarbon smoke stream directly out of the breaking aircraft!
    struct DebrisBurner {
        vsg::dvec3 posEcef;
        vsg::dvec3 velEcef;
        double rateKgS = 0.0;
        double altitudeM = 0.0;
        std::uint64_t luid = 0;
    };
    std::vector<DebrisBurner> debrisBurners;
    // Dedicate Flow's voxel budget to airborne mid-air catastrophic chunks when no ground crater pool fire is active;
    // on steep ground crashes, Flow focuses on the giant central hemispherical mushroom fireball & crater pool fire
    // while DebrisVisuals draws crisp pitch-black soot arcs behind flying wreckage chunks.
    if (debris && !debris->bodies.empty() && pools_.empty()) {
        struct Cand {
            const ipc::DebrisBodyWireV1* b;
            float sizeScore;
        };
        std::vector<Cand> cands;
        for (const auto& b : debris->bodies) {
            if ((b.flags & ipc::kDebrisFlagBurning) == 0u || (b.flags & ipc::kDebrisFlagWater) != 0u) continue;
            if (b.archetype != static_cast<std::uint8_t>(ipc::DebrisArchetypeV1::AirframeHull) &&
                b.archetype != static_cast<std::uint8_t>(ipc::DebrisArchetypeV1::WingFragment))
                continue;
            const float score = b.halfExtentsM[0] * b.halfExtentsM[1] +
                                (ipc::debrisPartTagV1(b.flags) == ipc::DebrisPartTagV1::SectionCentre ? 20.0f : 0.0f);
            cands.push_back({&b, score});
        }
        std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.sizeScore > b.sizeScore; });
        const std::size_t keep = std::min<std::size_t>(cands.size(), 2u);
        for (std::size_t i = 0; i < keep; ++i) {
            const auto& b = *cands[i].b;
            const vsg::dvec3 p(b.positionEcef[0], b.positionEcef[1], b.positionEcef[2]);
            const vsg::dvec3 v(b.velocityEcef[0], b.velocityEcef[1], b.velocityEcef[2]);
            // Rapidly taper airborne burning debris Flow injection over 1.5 s so mid-air kills form a realistic
            // explosive fireball cooling into pitch-black soot rather than a 100 m continuous fiery torch!
            const double decay = std::clamp(1.0 - static_cast<double>(b.ageS) / 1.5, 0.0, 1.0);
            const bool isCentre = ipc::debrisPartTagV1(b.flags) == ipc::DebrisPartTagV1::SectionCentre;
            const double chunkScale = std::clamp(static_cast<double>(b.halfExtentsM[0]) / 2.6, 0.22, 2.2);
            const double rate = (isCentre ? 3.2 : 1.4) * chunkScale * decay * decay;
            if (rate < 0.12) continue;
            const double alt = ellipsoid.convertECEFToLatLongAltitude(p).z;
            debrisBurners.push_back({p, v, rate, alt, (1ull << 24) + static_cast<std::uint64_t>(b.id)});
        }
    }

    // the leaks that burn now:
    //  - In-flight burning aircraft (!crashed && airspeed > 25 m/s) emit high-speed aerodynamic jet flames (ff::leak)
    //  - Crashed intact burning wrecks (crashed && !hullRetired) emit buoyant hydrocarbon pool fires (ff::poolFire)
    //    moving with their live hull/deck position — NEVER an aerodynamic horizontal jet-flame cigar!
    struct Burning {
        const Leak* leak;
        const sim::VehicleState* state;
        vsg::dvec3 at; ///< the component (body axes)
        bool isWreck = false;
    };
    std::vector<Burning> burning;
    for (const Leak& l : leaks_) {
        if (!(l.rateKgS > 0.0) || now < l.since || l.slot >= states.size() || l.slot >= alive.size() || !alive[l.slot]) continue;
        bool slotRetired = false;
        bool slotWaterImpact = false;
        if (debris) {
            for (const auto& dv : debris->vehicles) {
                if (dv.slot == l.slot) {
                    if (dv.hullRetired != 0u) slotRetired = true;
                    if (dv.surfaceKind == static_cast<std::uint8_t>(ipc::SurfaceKindV1::Water)) slotWaterImpact = true;
                    break;
                }
            }
        }
        if (slotRetired || (states[l.slot].crashed && slotWaterImpact)) continue;
        const VehicleVisuals::Shape& shape = visuals.shape(l.slot);
        if (!shape.valid) continue;
        const bool isWreck = states[l.slot].crashed || states[l.slot].airspeedTrueMs < 22.0;
        bool matched = false;
        for (const auto& c : shape.components) {
            if (c.name == l.component) {
                burning.push_back(Burning{&l, &states[l.slot], c.at, isWreck});
                matched = true;
                break;
            }
        }
        if (!matched && isWreck) {
            burning.push_back(Burning{&l, &states[l.slot], vsg::dvec3(0.0, 0.0, 0.0), true});
        }
    }
    // (a leak burning on after the solver was left to rest: its frame made again, where the aircraft is now)
    if (!haveOrigin_ && !burning.empty()) origin(positionEcef(*burning.front().state), now, ellipsoid);
    if (!haveOrigin_ && !debrisBurners.empty()) origin(debrisBurners.front().posEcef, now, ellipsoid);

    if (haveOrigin_ || cleared_) {
        // the leaks' holes now, and how they move (through the air)
        struct Hole {
            double rateKgS = 0.0;
            double ageS = 0.0;
            std::uint64_t luid = 0;
            vsg::dvec3 at, velocity;
            double pressure;
            bool isWreckPool = false;
        };
        std::vector<Hole> holes;
        // and the burning aircraft's wakes: each its middle, velocity, axes (the solver's frame), its air
        struct Wake {
            std::size_t slot;
            vsg::dvec3 at, velocity, right, up;
            double pressure, airK;
        };
        std::vector<Wake> wakes;
        if (haveOrigin_) {
            for (const Burning& fire : burning) {
                const Leak& l = *fire.leak;
                const sim::VehicleState& st = *fire.state;
                const vsg::dvec3 v = bodyAxisEcef(st, 0) * st.velocityBodyMs[0] + bodyAxisEcef(st, 1) * st.velocityBodyMs[1] +
                                     bodyAxisEcef(st, 2) * st.velocityBodyMs[2];
                holes.push_back(Hole{l.rateKgS, std::max(0.0, now - l.since), l.luid,
                                     toAir(bodyToEcef(st) * fire.at, now), velocityToAir(v),
                                     flowfires::pressureAt(air_, st.altitudeMslM), fire.isWreck});
                if (!fire.isWreck) {
                    bool laid = false;
                    for (const Wake& w : wakes) laid = laid || w.slot == l.slot;
                    if (!laid && l.slot < aircraft_.size() && aircraft_[l.slot].x > 0.0) {
                        const auto axis = [&](const vsg::dvec3& e) { return vsg::dvec3(vsg::dot(e, east_), vsg::dot(e, north_), vsg::dot(e, up_)); };
                        wakes.push_back(Wake{l.slot, toAir(positionEcef(st), now), velocityToAir(v), axis(bodyAxisEcef(st, 1)), -axis(bodyAxisEcef(st, 2)),
                                             flowfires::pressureAt(air_, st.altitudeMslM),
                                             std::max(216.65, air_.seaLevelK - 0.0065 * st.altitudeMslM)});
                    }
                }
            }
            for (const DebrisBurner& db : debrisBurners) {
                const vsg::dvec3 dbVelAir = velocityToAir(db.velEcef);
                const bool slowOrDeckChunk = vsg::length(dbVelAir) < 35.0;
                holes.push_back(Hole{db.rateKgS, 0.0, db.luid, toAir(db.posEcef, now), dbVelAir,
                                     flowfires::pressureAt(air_, db.altitudeM), slowOrDeckChunk});
            }
        }
        // The solver's steps that have fallen due, each given with its sources where they are at its time (the
        // calibration's way: one call a step, world/FlowFires.h). The steps stand on a grid of the world's time, so a
        // replay's fire is stepped at the same times every run. After a slow frame (a screenshot saved, a hitch) the
        // steps missed are given together, a second of them at most (a longer gap - a seek forward - is not caught up).
        const double step = 1.0 / settings_.stepsPerSecond;
        const auto due = static_cast<std::int64_t>(std::floor(now / step + 1e-9));
        if (stepIndex_ < 0) {
            // Start at the earliest active burst/pool onset time rather than jumping past its initial fuel release window
            // (kSpillReleaseS = 0.10 s) when waking from idle on a seek, frame hitch, or replay screenshot step!
            double startAt = now;
            for (const Burst& b : bursts_) startAt = std::min(startAt, b.time);
            for (const PoolFire& p : pools_) startAt = std::min(startAt, p.since);
            const auto firstIdx = static_cast<std::int64_t>(std::floor(startAt / step + 1e-9)) - 1;
            stepIndex_ = std::min(due - 1, firstIdx);
        }
        stepIndex_ = std::max(stepIndex_, due - static_cast<std::int64_t>(settings_.stepsPerSecond * 2.0));
        const vsg::dvec3 eyeLocal = haveOrigin_ ? toAir(eye, now) : vsg::dvec3(0.0, 0.0, 0.0);
        std::vector<Job> given;
        while (stepIndex_ < due) {
            ++stepIndex_;
            const double t = static_cast<double>(stepIndex_) * step;
            sources_.clear();
            bursts_.erase(std::remove_if(bursts_.begin(), bursts_.end(),
                                         [&](const Burst& b) {
                                             const double age = t - b.time;
                                             return b.detonation ? !ff::detonation(b.amountKg, b.at, b.motion, b.pressurePa, age, step, b.luid, sources_)
                                                                 : !ff::spill(b.amountKg, b.at, b.motion, b.pressurePa, age, step, b.luid, sources_);
                                         }),
                          bursts_.end());
            for (const Wake& w : wakes) {
                const vsg::dvec3 a = w.at - w.velocity * (now - t);
                const double at[3] = {a.x, a.y, a.z}, velocity[3] = {w.velocity.x, w.velocity.y, w.velocity.z};
                const double right[3] = {w.right.x, w.right.y, w.right.z}, up[3] = {w.up.x, w.up.y, w.up.z};
                ff::wake(aircraft_[w.slot].y, aircraft_[w.slot].x, at, velocity, right, up, w.pressure, w.airK, step,
                         (1u << 20) + w.slot, sources_);
            }
            for (const Hole& h : holes) {
                const vsg::dvec3 a = h.at - h.velocity * (now - t);
                const double at[3] = {a.x, a.y, a.z}, velocity[3] = {h.velocity.x, h.velocity.y, h.velocity.z};
                if (h.isWreckPool) {
                    // Crashed burning wreck on carrier deck or ground: buoyant hydrocarbon pool fire rising off the hull!
                    const double wreckPoolKg = std::clamp(h.rateKgS * 20.0, 22.0, 240.0);
                    ff::poolFire(wreckPoolKg, std::clamp(h.rateKgS, 0.5, 4.0), at, h.pressure,
                                 std::max(0.0, h.ageS - (now - t)), h.luid, sources_, velocity, step);
                } else {
                    ff::leak(h.rateKgS, at, velocity, h.pressure, step, h.luid, sources_);
                }
            }
            const vsg::dvec3 wind = windLocal();
            pools_.erase(std::remove_if(pools_.begin(), pools_.end(),
                                        [&](const PoolFire& pool) {
                                            const double age = t - pool.since;
                                            const double onset = std::min(0.42 * ff::ccpsDuration(pool.spilledKg), 1.35);
                                            const double life = std::clamp(onset + 14.0 + 0.006 * pool.spilledKg, 14.0, 26.0);
                                            if (age < onset) return false;
                                            if (age > life) return true;
                                            const double rampIn = std::clamp((age - onset) / 1.5, 0.0, 1.0);
                                            const double fadeOut = age > 0.65 * life ? std::max(0.0, 1.0 - (age - 0.65 * life) / (0.35 * life)) : 1.0;
                                            if (const effects::CarrierState* cs = findCarrierById(pool.carrierId)) {
                                                // Live moving 6-DOF carrier flight-deck pool fire: rigidly glued to the steaming ship!
                                                double deckEcefArr[3] = {};
                                                effects::carrier_math::shipLocalToEcef(*cs, pool.shipLocalPos, deckEcefArr);
                                                const vsg::dvec3 shipVel(cs->velocityEcefMs[0], cs->velocityEcefMs[1], cs->velocityEcefMs[2]);
                                                // Back-extrapolate carrier linearly from frame time `now` to substep time `t`.
                                                const vsg::dvec3 liveEcef =
                                                    vsg::dvec3(deckEcefArr[0], deckEcefArr[1], deckEcefArr[2]) - shipVel * (now - t);
                                                const vsg::dvec3 atAir = toAir(liveEcef, t);
                                                const vsg::dvec3 velAir = velocityToAir(shipVel);
                                                const double at[3] = {atAir.x, atAir.y, atAir.z};
                                                const double va[3] = {velAir.x, velAir.y, velAir.z};
                                                ff::poolFire(pool.spilledKg, pool.rateKgS * rampIn * fadeOut, at, pool.pressurePa,
                                                             age - onset, pool.luid, sources_, va, step);
                                            } else {
                                                const double at[3] = {pool.at[0] - wind.x * age, pool.at[1] - wind.y * age, pool.at[2]};
                                                const double va[3] = {-wind.x, -wind.y, 0.0};
                                                ff::poolFire(pool.spilledKg, pool.rateKgS * rampIn * fadeOut, at, pool.pressurePa,
                                                             age - onset, pool.luid, sources_, va, step);
                                            }
                                            return false;
                                        }),
                         pools_.end());
            Job job;
            job.dt = step;
            job.sources = sources_;
            job.ground = groundPlane_;
            if (job.ground.enabled) {
                if (const effects::CarrierState* gcs = findCarrierById(groundCarrierId_)) {
                    // Track the live steaming carrier flight deck collider plane (axis-aligned below deck surface
                    // by 0.35 m so Sea State pitch/roll never clips bow/stern fire emitter spheres!).
                    const double deckCenterLocal[3] = {0.0, 0.0, -gcs->geometry.deckHeightMslM};
                    double deckCenterEcef[3] = {};
                    effects::carrier_math::shipLocalToEcef(*gcs, deckCenterLocal, deckCenterEcef);
                    const vsg::dvec3 shipVel(gcs->velocityEcefMs[0], gcs->velocityEcefMs[1], gcs->velocityEcefMs[2]);
                    const vsg::dvec3 liveCenter =
                        vsg::dvec3(deckCenterEcef[0], deckCenterEcef[1], deckCenterEcef[2]) - shipVel * (now - t);
                    const vsg::dvec3 liveAir = toAir(liveCenter, t);
                    job.ground.centerX = liveAir.x;
                    job.ground.centerY = liveAir.y;
                    job.ground.z = liveAir.z - 0.35;
                    job.ground.normal[0] = 0.0;
                    job.ground.normal[1] = 0.0;
                    job.ground.normal[2] = 1.0;
                    job.ground.halfExtent = 165.0;
                } else {
                    const double dtGround = t - originTime_;
                    job.ground.centerX -= wind.x * dtGround;
                    job.ground.centerY -= wind.y * dtGround;
                }
            }
            job.clear = cleared_;
            job.epoch = epoch_;
            job.eye[0] = eyeLocal.x, job.eye[1] = eyeLocal.y, job.eye[2] = eyeLocal.z;
            given.push_back(std::move(job));
            cleared_ = false;
        }
        if (!given.empty()) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                for (Job& job : given) jobs_.push_back(std::move(job));
            }
            wake_.notify_one();
        }
    }
    else stepIndex_ = -1; // (at rest: the next fire's steps start at its own time, none owed for the time between)

    // the newest fields the solver's thread has packed: its buffer the texture's from here on, the one the texture
    // had its to pack into after the next
    bool taken = false;
    {
        std::unique_lock<std::mutex> lock(mutex_);
        if (synchronous_) idle_.wait(lock, [this] { return jobs_.empty() && !busy_; });
        if (fresh_) {
            std::swap(front_, ready_);
            fresh_ = false;
            taken = true;
        }
        cost_.waiting = jobs_.size();
    }
    const bool drawn = haveOrigin_ && front_->epoch == epoch_;
    bool lightDirty = false;
    if (taken && drawn) {
        if (interopEnabled_) {
            if (brickMeta_ && !front_->brickMeta.empty()) {
                const std::size_t nb = std::min<std::size_t>(front_->brickMeta.size(), brickMeta_->size());
                std::copy(front_->brickMeta.begin(), front_->brickMeta.begin() + static_cast<std::ptrdiff_t>(nb), brickMeta_->begin());
                brickMeta_->dirty();
            }
            if (unpackParams_) {
                unpackParams_->set(0, vsg::uivec4(interopInfo_.dim[0], interopInfo_.dim[1],
                                                  static_cast<std::uint32_t>(interopInfo_.tableOffsetBytes / 8ull),
                                                  static_cast<std::uint32_t>(front_->leaves)));
                unpackParams_->dirty();
            }
            if (interopUnpack_) {
                interopUnpack_->schedule(front_->interopSlot, static_cast<std::uint32_t>(front_->leaves));
            }
        } else if (atlas_) {
            vsg::Data::Properties properties = atlas_->properties;
            atlas_->assign(kAtlas, kAtlas, kAtlas, front_->atlas.data(), properties); // (and dirty: uploaded this frame)
        }
        std::copy(front_->hash.begin(), front_->hash.end(), hash_->begin());
        hash_->dirty();
        if (brickCoords_ && !front_->brickCoords.empty()) {
            const std::size_t nb = std::min<std::size_t>(front_->brickCoords.size(), brickCoords_->size());
            std::copy(front_->brickCoords.begin(), front_->brickCoords.begin() + static_cast<std::ptrdiff_t>(nb), brickCoords_->begin());
            brickCoords_->dirty();
        }
        lightDirty = true;
        cost_.solverGpuMs = front_->solverGpuMs, cost_.workerMs = front_->workerMs, cost_.packMs = front_->packMs;
        cost_.leaves = front_->leaves, cost_.leavesRead = front_->leavesRead, cost_.readbackBytes = front_->bytes;
        cost_.gpuInterop = interopEnabled_ && interopUnpack_ && interopUnpack_->ready();
    }

    const vsg::dvec3 sun = vsg::normalize(sunEcef);
    if (vsg::length2(sun - lastLightSun_) > 1e-8) lightDirty = true;

    const bool useOffscreen = offscreen_ && view != nullptr;
    double marchScale = static_cast<double>(coarse_);
    const auto updateFrameUbo = [&](double scale) {
        // the frame, as a detonation's: the eye, a pixel's angle, the altitude correction, the sun, the night light
        const vsg::dvec3 lla = ellipsoid.convertECEFToLatLongAltitude(eye);
        const vsg::dvec3 surface = ellipsoid.convertLatLongAltitudeToECEF(vsg::dvec3(lla.x, lla.y, 0.0));
        const double a2 = ellipsoid.radiusEquator() * ellipsoid.radiusEquator(), b2 = ellipsoid.radiusPolar() * ellipsoid.radiusPolar();
        const vsg::dvec3 normal = vsg::normalize(vsg::dvec3(surface.x / a2, surface.y / a2, surface.z / b2));
        const vsg::dvec3 correction = -(surface - normal * kBottomRadius);
        const double pixel = 1.0 / std::max(1.0, 0.5 * std::abs(projection[1][1]) * static_cast<double>(screenHeight_));
        const Daylight d = daylightAt(sunEcef, normal);
        const double sunUp = vsg::dot(sun, vsg::normalize(eye));
        const double night = (1.0 - std::clamp((sunUp + 0.10) / 0.25, 0.0, 1.0)) * d.ambient;
        const auto F = [](double v) { return static_cast<float>(v); };
        frame_->set(0, vsg::vec4(F(eye.x), F(eye.y), F(eye.z), F(pixel * scale)));
        frame_->set(1, vsg::vec4(F(correction.x), F(correction.y), F(correction.z), F(kBottomRadius)));
        frame_->set(2, vsg::vec4(F(sun.x), F(sun.y), F(sun.z), F(std::fmod(std::max(now, 0.0), 3600.0))));
        frame_->set(3, vsg::vec4(F(d.ambientColour.x * night), F(d.ambientColour.y * night), F(d.ambientColour.z * night), F(kExposure)));
        frame_->dirty();
    };
    if (useOffscreen) {
        marchScale = static_cast<double>(screenWidth_) * static_cast<double>(screenHeight_) >= 2.0e6 ? 2.0 : 1.0;
        const double minScaleX = static_cast<double>(screenWidth_) / std::max<std::uint32_t>(allocHalfW_, 1);
        const double minScaleY = static_cast<double>(screenHeight_) / std::max<std::uint32_t>(allocHalfH_, 1);
        marchScale = std::max({marchScale, minScaleX, minScaleY});
    }
    updateFrameUbo(marchScale);

    if (haveOrigin_) {
        // the air's frame where it has drifted to, from the eye; its axes; the index's zero; the soot's constants
        const auto F = [](double v) { return static_cast<float>(v); };
        const vsg::dvec3 w = windLocal() * (now - originTime_);
        const vsg::dvec3 from = origin_ + east_ * w.x + north_ * w.y + up_ * w.z - eye;
        const Packed& f = *front_;
        rows_->set(0, vsg::vec4(F(from.x), F(from.y), F(from.z), F(f.voxel)));
        rows_->set(1, vsg::vec4(F(east_.x), F(east_.y), F(east_.z), 0.0f));
        rows_->set(2, vsg::vec4(F(north_.x), F(north_.y), F(north_.z), 0.0f));
        rows_->set(3, vsg::vec4(F(up_.x), F(up_.y), F(up_.z), 0.0f));
        rows_->set(4, vsg::vec4(F(f.zero[0]), F(f.zero[1]), F(f.zero[2]), 0.0f));
        rows_->set(5, vsg::vec4(1.0f, F(kSootAlbedo), F(ff::kFlameK - ff::kAmbientK), F(ff::kAmbientK)));
        // the flame's flicker below the cells (kFlicker of its temperature rms, its mean that of CCPS's emissive
        // power), its eddies kFlickerM across, the time they evolve by
        rows_->set(6, vsg::vec4(F(kFlicker), F(SunlitBlackbody::meanOfFlicker(ff::kFlameK, kFlicker) / ff::kFlameK), F(kFlickerM),
                                F(std::fmod(std::max(now, 0.0), 600.0))));
    }

    if (drawn && front_->leaves > 0 && front_->voxel > 0.0) {
        const Packed& f = *front_;
        const vsg::dvec3 eyeLocal = toAir(eye, now);
        const double leafM = 8.0 * f.voxel;
        std::vector<std::pair<double, const Page*>> order;
        order.reserve(f.pages.size());
        for (const Page& page : f.pages) {
            vsg::dvec3 c;
            for (std::size_t a = 0; a < 3; ++a) c[a] = f.zero[a] + ((page.lo[a] >> 3) * 8 + 4) * leafM;
            order.emplace_back(vsg::length(c - eyeLocal), &page);
        }
        if (useOffscreen) {
            // Front-to-back for single-pass compute raymarching with cross-page early ray termination (B-60).
            std::sort(order.begin(), order.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
            if (order.size() > kPages) order.resize(kPages);
        } else {
            // Back-to-front for legacy per-page graphics compositing.
            std::sort(order.begin(), order.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
            if (order.size() > kPages) order.erase(order.begin(), order.begin() + static_cast<std::ptrdiff_t>(order.size() - kPages));
        }
        const auto F = [](double v) { return static_cast<float>(v); };
        for (std::uint32_t k = 0; k < order.size(); ++k) {
            const Page& p = *order[k].second;
            vsg::dvec3 lo, size;
            for (std::size_t a = 0; a < 3; ++a) lo[a] = f.zero[a] + p.lo[a] * leafM, size[a] = (p.hi[a] - p.lo[a] + 1) * leafM;
            rows_->set(kPagesAt + 2 * k, vsg::vec4(F(lo.x), F(lo.y), F(lo.z), 1.0f));
            rows_->set(kPagesAt + 2 * k + 1, vsg::vec4(F(size.x), F(size.y), F(size.z), 0.0f));
        }
        rows_->dirty();
        cost_.pages = order.size();
        draw_->instanceCount = useOffscreen ? 0u : static_cast<std::uint32_t>(order.size());

        // Refresh the precomputed 3D light grid only when solver data or sun direction changed.
        if (lightSwitch_ && lightDispatch_) {
            if (!lightValid_ || lightDirty) {
                lightDispatch_->groupCountX = static_cast<std::uint32_t>(f.leaves);
                lightDispatch_->groupCountY = 1;
                lightDispatch_->groupCountZ = 1;
                lightSwitch_->setAllChildren(true);
                lightValid_ = true;
                lastLightSun_ = sun;
            } else {
                lightSwitch_->setAllChildren(false);
            }
        }

        if (useOffscreen) {
            const vsg::dvec3 w = windLocal() * (now - originTime_);
            const vsg::dvec3 localOrigin = origin_ + east_ * w.x + north_ * w.y + up_ * w.z;
            vsg::dmat4 localToEcef;
            localToEcef(0, 0) = east_.x;  localToEcef(0, 1) = east_.y;  localToEcef(0, 2) = east_.z;  localToEcef(0, 3) = 0.0;
            localToEcef(1, 0) = north_.x; localToEcef(1, 1) = north_.y; localToEcef(1, 2) = north_.z; localToEcef(1, 3) = 0.0;
            localToEcef(2, 0) = up_.x;    localToEcef(2, 1) = up_.y;    localToEcef(2, 2) = up_.z;    localToEcef(2, 3) = 0.0;
            localToEcef(3, 0) = localOrigin.x; localToEcef(3, 1) = localOrigin.y; localToEcef(3, 2) = localOrigin.z; localToEcef(3, 3) = 1.0;
            const vsg::dmat4 toClip = projection * (*view) * localToEcef;
            double sLeft = 1e30, sRight = -1e30, sBottom = 1e30, sTop = -1e30;
            double bMinX = 1e30, bMaxX = -1e30, bMinY = 1e30, bMaxY = -1e30, bMinZ = 1e30, bMaxZ = -1e30;
            bool behind = false;
            for (std::uint32_t k = 0; k < order.size(); ++k) {
                const Page& p = *order[k].second;
                const double x0 = f.zero[0] + p.lo[0] * leafM, x1 = f.zero[0] + (p.hi[0] + 1) * leafM;
                const double y0 = f.zero[1] + p.lo[1] * leafM, y1 = f.zero[1] + (p.hi[1] + 1) * leafM;
                const double z0 = f.zero[2] + p.lo[2] * leafM, z1 = f.zero[2] + (p.hi[2] + 1) * leafM;
                bMinX = std::min(bMinX, x0); bMaxX = std::max(bMaxX, x1);
                bMinY = std::min(bMinY, y0); bMaxY = std::max(bMaxY, y1);
                bMinZ = std::min(bMinZ, z0); bMaxZ = std::max(bMaxZ, z1);
                if (behind) continue;
                for (int c = 0; c < 8; ++c) {
                    const vsg::dvec4 q = toClip * vsg::dvec4((c & 1) ? x1 : x0, (c & 2) ? y1 : y0, (c & 4) ? z1 : z0, 1.0);
                    if (q.w <= 0.0) {
                        behind = true;
                        break;
                    }
                    sLeft = std::min(sLeft, q.x / q.w);
                    sRight = std::max(sRight, q.x / q.w);
                    sBottom = std::min(sBottom, q.y / q.w);
                    sTop = std::max(sTop, q.y / q.w);
                }
            }
            const double ww = static_cast<double>(screenWidth_), wh = static_cast<double>(screenHeight_);
            const double uLeft = behind ? 0.0 : std::clamp((sLeft * 0.5 + 0.5) * ww, 0.0, ww);
            const double uRight = behind ? ww : std::clamp((sRight * 0.5 + 0.5) * ww, 0.0, ww);
            const double uBottom = behind ? 0.0 : std::clamp((sBottom * 0.5 + 0.5) * wh, 0.0, wh);
            const double uTop = behind ? wh : std::clamp((sTop * 0.5 + 0.5) * wh, 0.0, wh);
            // Adaptive close-up ray budget: keep marched compute rays bounded when explosions fill a 4K viewport,
            // while depth-aware bilateral compositing preserves razor-sharp full-res aircraft/terrain silhouettes.
            const double areaPx = std::max(0.0, uRight - uLeft) * std::max(0.0, uTop - uBottom);
            constexpr double kFlowRayBudget = 280000.0;
            if (areaPx > kFlowRayBudget) {
                const double budgetScale = std::sqrt(areaPx / kFlowRayBudget);
                marchScale = std::clamp(std::max(marchScale, budgetScale), 2.0, 4.5);
                updateFrameUbo(marchScale);
            }
            const int halfW = static_cast<int>(std::min<std::uint32_t>(allocHalfW_, static_cast<std::uint32_t>(std::ceil(ww / marchScale))));
            const int halfH = static_cast<int>(std::min<std::uint32_t>(allocHalfH_, static_cast<std::uint32_t>(std::ceil(wh / marchScale))));
            const int tx0 = static_cast<int>(std::floor(uLeft / marchScale));
            const int ty0 = static_cast<int>(std::floor(uBottom / marchScale));
            const int tx1 = static_cast<int>(std::ceil(uRight / marchScale));
            const int ty1 = static_cast<int>(std::ceil(uTop / marchScale));
            const int rx0 = std::clamp(tx0 - 2, 0, halfW), ry0 = std::clamp(ty0 - 2, 0, halfH);
            const int rx1 = std::clamp(tx1 + 2, 0, halfW), ry1 = std::clamp(ty1 + 2, 0, halfH);
            const bool onScreen = uRight > uLeft && uTop > uBottom && rx1 > rx0 && ry1 > ry0;
            if (onScreen) {
                const vsg::dmat4 invProj = vsg::inverse(projection);
                const vsg::dmat4 viewToEcef = vsg::inverse(*view);
                for (std::size_t col = 0; col < 4; ++col) {
                    const vsg::vec4 ip(F(invProj[col][0]), F(invProj[col][1]), F(invProj[col][2]), F(invProj[col][3]));
                    marchParams_->set(static_cast<std::uint32_t>(col), ip);
                    compositeParams_->set(static_cast<std::uint32_t>(col), ip);
                    marchParams_->set(static_cast<std::uint32_t>(4 + col),
                                      vsg::vec4(F(viewToEcef[col][0]), F(viewToEcef[col][1]), F(viewToEcef[col][2]), F(viewToEcef[col][3])));
                }
                const vsg::vec4 screenVec(F(ww), F(wh), F(halfW), F(halfH));
                const vsg::vec4 regionVec(F(rx0), F(ry0), F(rx1), F(ry1));
                const vsg::vec4 countsVec(static_cast<float>(order.size()), F(marchScale), 0.0f, 0.0f);
                marchParams_->set(8, screenVec);
                marchParams_->set(9, regionVec);
                marchParams_->set(10, countsVec);
                marchParams_->dirty();

                const float lx0 = static_cast<float>(std::max(0.0, std::floor((tx0 - 1) * marchScale)));
                const float ly0 = static_cast<float>(std::max(0.0, std::floor((ty0 - 1) * marchScale)));
                const float lx1 = static_cast<float>(std::min(ww, std::ceil((tx1 + 1) * marchScale)));
                const float ly1 = static_cast<float>(std::min(wh, std::ceil((ty1 + 1) * marchScale)));
                compositeParams_->set(4, screenVec);
                compositeParams_->set(5, regionVec);
                compositeParams_->set(6, vsg::vec4(lx0, ly0, lx1, ly1));
                compositeParams_->set(7, countsVec);
                compositeParams_->dirty();

                marchDispatch_->groupCountX = static_cast<std::uint32_t>(rx1 - rx0 + 7) / 8;
                marchDispatch_->groupCountY = static_cast<std::uint32_t>(ry1 - ry0 + 7) / 8;
                marchDispatch_->groupCountZ = 1;
                marchSwitch_->setAllChildren(true);
                compositeSwitch_->setAllChildren(true);
                active_ = true;
                warmupPending_ = false;
                if (bMaxX > bMinX) {
                    const vsg::dvec4 ctrEcef = localToEcef * vsg::dvec4(0.5 * (bMinX + bMaxX), 0.5 * (bMinY + bMaxY), 0.5 * (bMinZ + bMaxZ), 1.0);
                    activeCenterEcef_ = vsg::dvec3(ctrEcef.x, ctrEcef.y, ctrEcef.z);
                    activeLaid_ = vsg::vec4(lx0, ly0, lx1, ly1);
                    activeScale_ = static_cast<float>(marchScale);
                    hasActiveCenter_ = true;
                } else {
                    hasActiveCenter_ = false;
                }
            } else {
                marchSwitch_->setAllChildren(false);
                compositeSwitch_->setAllChildren(false);
                active_ = false;
                hasActiveCenter_ = false;
            }
        }
    }
    else {
        if (haveOrigin_) rows_->dirty();
        draw_->instanceCount = 0;
        cost_.pages = 0;
        if (!drawn) cost_.leaves = cost_.leavesRead = 0;
        if (warmupPending_) {
            // Frame-0 1-workgroup shader cache warmup + initial image layout transition (B-62).
            if (lightSwitch_ && lightDispatch_) {
                lightDispatch_->groupCountX = 1;
                lightDispatch_->groupCountY = 1;
                lightDispatch_->groupCountZ = 1;
                lightSwitch_->setAllChildren(true);
            }
            if (offscreen_ && marchSwitch_ && compositeSwitch_ && marchDispatch_) {
                marchParams_->set(8, vsg::vec4(static_cast<float>(screenWidth_), static_cast<float>(screenHeight_),
                                               static_cast<float>(allocHalfW_), static_cast<float>(allocHalfH_)));
                marchParams_->set(9, vsg::vec4(0.0f, 0.0f, 1.0f, 1.0f));
                marchParams_->set(10, vsg::vec4(0.0f, 2.0f, 0.0f, 0.0f));
                marchParams_->dirty();
                compositeParams_->set(6, vsg::vec4(0.0f, 0.0f, -1.0f, -1.0f));
                compositeParams_->dirty();
                marchDispatch_->groupCountX = 1;
                marchDispatch_->groupCountY = 1;
                marchDispatch_->groupCountZ = 1;
                marchSwitch_->setAllChildren(true);
                compositeSwitch_->setAllChildren(true);
            }
            warmupPending_ = false;
            active_ = false;
        } else {
            if (lightSwitch_) lightSwitch_->setAllChildren(false);
            if (marchSwitch_) marchSwitch_->setAllChildren(false);
            if (compositeSwitch_) compositeSwitch_->setAllChildren(false);
            active_ = false;
            hasActiveCenter_ = false;
        }
    }
    // Nothing burning and nothing left of what did (its smoke thinned away, the solver's blocks freed): the solver is
    // left to rest - no step asked of it, its frame given up, made again round the next fire - until there is one.
    if (haveOrigin_ && bursts_.empty() && burning.empty() && pools_.empty() && drawn && front_->leavesRead == 0 && cost_.waiting == 0) {
        if (quietSince_ < 0.0) quietSince_ = now;
        else if (now - quietSince_ > kRestAfterS) {
            haveOrigin_ = false;
            groundPlane_ = {};
            cleared_ = true; // (one more step, emptying the grid of what moves in it unseen)
            quietSince_ = -1.0;
        }
    }
    else quietSince_ = -1.0;

    at_->matrix = vsg::translate(eye);
    cost_.cpuMs = msSince(t0);
}

void FlowVolumes::pack(const FlowSolver::Fields& f, const vsg::dvec3& eyeLocal, Packed& out) {
    out.leavesRead = f.leaves.size();
    out.bytes = f.bytes;
    out.voxel = f.voxel;
    std::copy(f.zero, f.zero + 3, out.zero);
    out.pages.clear();
    out.leaves = 0;
    if (f.leaves.empty() || !(f.voxel > 0.0)) return;
    // the leaves drawn: all, or the nearest that fit
    const std::size_t most = static_cast<std::size_t>(kBricks) * kBricks * kBricks;
    std::vector<const FlowSolver::Leaf*> drawn;
    drawn.reserve(f.leaves.size());
    for (const auto& leaf : f.leaves) drawn.push_back(&leaf);
    const auto middle = [&](const FlowSolver::Leaf* l) {
        return vsg::dvec3(f.zero[0] + (l->origin[0] + 4) * f.voxel, f.zero[1] + (l->origin[1] + 4) * f.voxel, f.zero[2] + (l->origin[2] + 4) * f.voxel);
    };
    if (drawn.size() > most) {
        std::nth_element(drawn.begin(), drawn.begin() + static_cast<std::ptrdiff_t>(most), drawn.end(),
                         [&](const FlowSolver::Leaf* a, const FlowSolver::Leaf* b) { return vsg::length2(middle(a) - eyeLocal) < vsg::length2(middle(b) - eyeLocal); });
        drawn.resize(most);
    }
    out.leaves = drawn.size();
    out.brickCoords.resize(drawn.size());
    // their bricks, and the open-addressed hash table the shader (and neighbor lookup below) finds them by
    std::fill(out.hash.begin(), out.hash.end(), vsg::uivec4(0, 0, 0, 0));
    for (std::uint32_t s = 0; s < drawn.size(); ++s) {
        const int* o = drawn[s]->origin;
        const int L[3] = {o[0] >> 3, o[1] >> 3, o[2] >> 3};
        out.brickCoords[s] = vsg::ivec4(L[0], L[1], L[2], 0);
        std::uint32_t h = leafHash(L[0], L[1], L[2]) & (kHash - 1);
        while (out.hash[h].w != 0) h = (h + 1) & (kHash - 1);
        out.hash[h] = vsg::uivec4(static_cast<std::uint32_t>(L[0]), static_cast<std::uint32_t>(L[1]), static_cast<std::uint32_t>(L[2]), s + 1);
    }
    const auto lookupLeaf = [&](int lx, int ly, int lz) -> const FlowSolver::Leaf* {
        std::uint32_t h = leafHash(lx, ly, lz) & (kHash - 1);
        const auto ux = static_cast<std::uint32_t>(lx), uy = static_cast<std::uint32_t>(ly), uz = static_cast<std::uint32_t>(lz);
        for (;;) {
            const vsg::uivec4 e = out.hash[h];
            if (e.w == 0) return nullptr;
            if (e.x == ux && e.y == uy && e.z == uz) return drawn[e.w - 1];
            h = (h + 1) & (kHash - 1);
        }
    };
    vsg::usvec2* atlas = out.atlas.data();
    // (the bricks shared among threads: each its own, the flat hash table only read)
    const auto fill = [&](std::uint32_t first, std::uint32_t last) {
    for (std::uint32_t s = first; s < last; ++s) {
        const FlowSolver::Leaf& leaf = *drawn[s];
        const int L[3] = {leaf.origin[0] >> 3, leaf.origin[1] >> 3, leaf.origin[2] >> 3};
        // the leaf and its neighbours after it (the brick's last texels: the next leaf's first voxels)
        const FlowSolver::Leaf* next[8] = {&leaf, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
        for (int n = 1; n < 8; ++n)
            next[n] = lookupLeaf(L[0] + (n & 1), L[1] + ((n >> 1) & 1), L[2] + ((n >> 2) & 1));
        const std::uint32_t bx = (s % kBricks) * kBrick, by = ((s / kBricks) % kBricks) * kBrick, bz = (s / (kBricks * kBricks)) * kBrick;
        const float* const sm0 = leaf.smoke;
        const float* const tm0 = leaf.temperature;
        // Interior 8x8x8: branchless streaming writes into atlas rows; skip IEEE half conversion on empty voxels.
        for (std::uint32_t k = 0; k < 8u; ++k) {
            const std::size_t rowZ = static_cast<std::size_t>(bz + k) * kAtlas;
            for (std::uint32_t j = 0; j < 8u; ++j) {
                vsg::usvec2* dst = atlas + (rowZ + by + j) * kAtlas + bx;
                const std::uint32_t base = (j << 3) | k;
                for (std::uint32_t i = 0; i < 8u; ++i) {
                    const std::uint32_t at = (i << 6) | base;
                    const float sv = sm0[at], tv = tm0[at];
                    dst[i] = (sv <= 6.1035156e-5f && tv <= 6.1035156e-5f) ? vsg::usvec2(0, 0) : vsg::usvec2(toHalf(sv), toHalf(tv));
                }
                // +X face (i == 8)
                const FlowSolver::Leaf* fx = next[1];
                dst[8] = fx ? vsg::usvec2(toHalf(fx->smoke[base]), toHalf(fx->temperature[base])) : vsg::usvec2(0, 0);
            }
            // +Y face (j == 8, i = 0..8)
            vsg::usvec2* dstY = atlas + (rowZ + by + 8u) * kAtlas + bx;
            const FlowSolver::Leaf* fy = next[2];
            if (fy) {
                for (std::uint32_t i = 0; i < 8u; ++i) {
                    const std::uint32_t at = (i << 6) | k;
                    dstY[i] = vsg::usvec2(toHalf(fy->smoke[at]), toHalf(fy->temperature[at]));
                }
            } else {
                std::fill_n(dstY, 8u, vsg::usvec2(0, 0));
            }
            const FlowSolver::Leaf* fxy = next[3];
            dstY[8] = fxy ? vsg::usvec2(toHalf(fxy->smoke[k]), toHalf(fxy->temperature[k])) : vsg::usvec2(0, 0);
        }
        // +Z face (k == 8, j = 0..8, i = 0..8)
        const std::size_t rowZ8 = static_cast<std::size_t>(bz + 8u) * kAtlas;
        for (std::uint32_t j = 0; j < kBrick; ++j) {
            vsg::usvec2* dst = atlas + (rowZ8 + by + j) * kAtlas + bx;
            for (std::uint32_t i = 0; i < kBrick; ++i) {
                const int n = 4 | (i >= 8u ? 1 : 0) | (j >= 8u ? 2 : 0);
                const FlowSolver::Leaf* from = next[n];
                if (from) {
                    const std::uint32_t at = ((i & 7u) << 6) | ((j & 7u) << 3);
                    dst[i] = vsg::usvec2(toHalf(from->smoke[at]), toHalf(from->temperature[at]));
                } else {
                    dst[i] = vsg::usvec2(0, 0);
                }
            }
        }
    }
    };
    pool_->each(static_cast<std::uint32_t>(drawn.size()), fill);
    // the pages (8^3 leaves): each the box round its leaves
    std::unordered_map<std::uint64_t, Page> pages;
    for (const FlowSolver::Leaf* l : drawn) {
        const int L[3] = {l->origin[0] >> 3, l->origin[1] >> 3, l->origin[2] >> 3};
        auto [it, fresh] = pages.try_emplace(leafKey(L[0] >> 3, L[1] >> 3, L[2] >> 3), Page{{L[0], L[1], L[2]}, {L[0], L[1], L[2]}});
        if (!fresh)
            for (int a = 0; a < 3; ++a) it->second.lo[a] = std::min(it->second.lo[a], L[a]), it->second.hi[a] = std::max(it->second.hi[a], L[a]);
    }
    out.pages.reserve(pages.size());
    for (const auto& [key, page] : pages) {
        (void)key;
        out.pages.push_back(page);
    }
    // (in an order of their own, whatever the map's: equal distances then sort alike every run)
    std::sort(out.pages.begin(), out.pages.end(), [](const Page& a, const Page& b) {
        return std::lexicographical_compare(a.lo, a.lo + 3, b.lo, b.lo + 3);
    });
}

void FlowVolumes::packInterop(const FlowSolver::InteropFrame& f, const vsg::dvec3& eyeLocal, Packed& out) {
    out.leavesRead = f.blocks.size() * 2u;
    out.bytes = 0; // B-61 zero-copy GPU external memory: 0 B PCIe CPU readback
    out.interopSlot = f.slot;
    out.voxel = f.voxel;
    std::copy(f.zero, f.zero + 3, out.zero);
    out.pages.clear();
    out.brickCoords.clear();
    out.brickMeta.clear();
    out.leaves = 0;
    if (f.blocks.empty() || !(f.voxel > 0.0)) return;

    struct LeafRef {
        int L[3];
        std::uint32_t meta;
    };
    std::vector<LeafRef> drawn;
    drawn.reserve(f.blocks.size() * 2u);
    for (const FlowSolver::InteropBlock& blk : f.blocks) {
        drawn.push_back(LeafRef{{blk.loc[0] * 2, blk.loc[1], blk.loc[2]}, (blk.index << 1u) | 0u});
        drawn.push_back(LeafRef{{blk.loc[0] * 2 + 1, blk.loc[1], blk.loc[2]}, (blk.index << 1u) | 1u});
    }
    const std::size_t most = static_cast<std::size_t>(kBricks) * kBricks * kBricks;
    const auto middle = [&](const LeafRef& r) {
        return vsg::dvec3(f.zero[0] + (r.L[0] * 8 + 4) * f.voxel,
                          f.zero[1] + (r.L[1] * 8 + 4) * f.voxel,
                          f.zero[2] + (r.L[2] * 8 + 4) * f.voxel);
    };
    if (drawn.size() > most) {
        std::nth_element(drawn.begin(), drawn.begin() + static_cast<std::ptrdiff_t>(most), drawn.end(),
                         [&](const LeafRef& a, const LeafRef& b) {
                             return vsg::length2(middle(a) - eyeLocal) < vsg::length2(middle(b) - eyeLocal);
                         });
        drawn.resize(most);
    }

    out.leaves = drawn.size();
    out.brickCoords.resize(drawn.size());
    out.brickMeta.resize(drawn.size());
    std::fill(out.hash.begin(), out.hash.end(), vsg::uivec4(0, 0, 0, 0));
    std::unordered_map<std::uint64_t, Page> pages;
    for (std::uint32_t s = 0; s < drawn.size(); ++s) {
        const int* L = drawn[s].L;
        out.brickCoords[s] = vsg::ivec4(L[0], L[1], L[2], 0);
        out.brickMeta[s] = vsg::ivec4(L[0], L[1], L[2], static_cast<std::int32_t>(drawn[s].meta));
        std::uint32_t h = leafHash(L[0], L[1], L[2]) & (kHash - 1);
        while (out.hash[h].w != 0) h = (h + 1) & (kHash - 1);
        out.hash[h] = vsg::uivec4(static_cast<std::uint32_t>(L[0]), static_cast<std::uint32_t>(L[1]),
                                  static_cast<std::uint32_t>(L[2]), s + 1u);
        auto [it, fresh] = pages.try_emplace(leafKey(L[0] >> 3, L[1] >> 3, L[2] >> 3),
                                             Page{{L[0], L[1], L[2]}, {L[0], L[1], L[2]}});
        if (!fresh) {
            for (int a = 0; a < 3; ++a) {
                it->second.lo[a] = std::min(it->second.lo[a], L[a]);
                it->second.hi[a] = std::max(it->second.hi[a], L[a]);
            }
        }
    }
    out.pages.reserve(pages.size());
    for (const auto& [key, page] : pages) {
        (void)key;
        out.pages.push_back(page);
    }
    std::sort(out.pages.begin(), out.pages.end(), [](const Page& a, const Page& b) {
        return std::lexicographical_compare(a.lo, a.lo + 3, b.lo, b.lo + 3);
    });
}

} // namespace fsim::world
