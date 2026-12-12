#include "visualization/render/Viewer.h"
#include "visualization/render/PacedDatabasePager.h"

#include <vsgImGui/RenderImGui.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <thread>
#include <unordered_map>

#include "foundation/core/Log.h"
#include "foundation/platform/Clock.h"
#include "foundation/platform/Paths.h"
#include "foundation/platform/Threads.h"

#include <vsgXchange/all.h>

#ifdef _WIN32
#include <vsg/platform/win32/Win32_Window.h>
#include <shellapi.h>
#include <vulkan/vulkan_win32.h>
#endif

namespace fsim::render {

namespace {
#ifdef _WIN32
constexpr WORD kAppIconResourceId = 101u;

void applyWin32WindowIcon(const vsg::ref_ptr<vsg::Window>& window, bool recreateTaskbarButton) {
    auto* win32 = dynamic_cast<vsgWin32::Win32_Window*>(window.get());
    if (!win32) return;
    HWND hwnd = *win32;
    if (!hwnd || !::IsWindow(hwnd)) return;
    HINSTANCE hInst = ::GetModuleHandleW(nullptr);
    const int bigW = std::max(32, ::GetSystemMetrics(SM_CXICON));
    const int bigH = std::max(32, ::GetSystemMetrics(SM_CYICON));
    const int smW = std::max(16, ::GetSystemMetrics(SM_CXSMICON));
    const int smH = std::max(16, ::GetSystemMetrics(SM_CYSMICON));

    HANDLE hBig = hInst ? ::LoadImageW(hInst, MAKEINTRESOURCEW(kAppIconResourceId), IMAGE_ICON,
                                       bigW, bigH, LR_DEFAULTCOLOR | LR_SHARED)
                        : nullptr;
    HANDLE hSmall = hInst ? ::LoadImageW(hInst, MAKEINTRESOURCEW(kAppIconResourceId), IMAGE_ICON,
                                         smW, smH, LR_DEFAULTCOLOR | LR_SHARED)
                          : nullptr;
    // Fallback: load from packaged share/flightsim/ui/app_icon.ico if exe resource is absent.
    if (!hBig || !hSmall) {
        std::error_code ec;
        const auto exeDir = platform::executableDir();
        const std::filesystem::path icoCandidates[] = {
            exeDir / ".." / "share" / "flightsim" / "ui" / "app_icon.ico",
            exeDir / ".." / ".." / "assets" / "ui" / "app_icon.ico",
        };
        for (const auto& cand : icoCandidates) {
            if (!std::filesystem::is_regular_file(cand, ec)) continue;
            if (!hBig) hBig = ::LoadImageW(nullptr, cand.wstring().c_str(), IMAGE_ICON, bigW, bigH, LR_LOADFROMFILE);
            if (!hSmall) hSmall = ::LoadImageW(nullptr, cand.wstring().c_str(), IMAGE_ICON, smW, smH, LR_LOADFROMFILE);
            if (hBig && hSmall) break;
        }
    }
    if (!hBig && !hSmall) {
        LOG_WARN("render") << "Win32 window icon could not be loaded (resource id=" << kAppIconResourceId << ")";
        return;
    }

    // VSG's Win32_Window registers its class with IDI_APPLICATION and calls ShowWindow(SW_SHOW)
    // before Window::create() returns, which causes Windows 11's Taskbar to cache the default blank
    // app icon on HSHELL_WINDOWCREATED. Hiding briefly, updating both class & window icons, and
    // re-showing forces Explorer to recreate the taskbar button with our custom aerospace icon.
    const bool wasVisible = (::IsWindowVisible(hwnd) != FALSE);
    const bool doRehide = recreateTaskbarButton && wasVisible;
    if (doRehide) {
        ::ShowWindow(hwnd, SW_HIDE);
    }

    const bool unicodeWin = (::IsWindowUnicode(hwnd) != FALSE);
    if (hBig) {
        if (unicodeWin) {
            ::SetClassLongPtrW(hwnd, GCLP_HICON, reinterpret_cast<LONG_PTR>(hBig));
            ::SendMessageW(hwnd, WM_SETICON, ICON_BIG, reinterpret_cast<LPARAM>(hBig));
        } else {
            ::SetClassLongPtrA(hwnd, GCLP_HICON, reinterpret_cast<LONG_PTR>(hBig));
            ::SendMessageA(hwnd, WM_SETICON, ICON_BIG, reinterpret_cast<LPARAM>(hBig));
        }
    }
    if (hSmall) {
        if (unicodeWin) {
            ::SetClassLongPtrW(hwnd, GCLP_HICONSM, reinterpret_cast<LONG_PTR>(hSmall));
            ::SendMessageW(hwnd, WM_SETICON, ICON_SMALL, reinterpret_cast<LPARAM>(hSmall));
        } else {
            ::SetClassLongPtrA(hwnd, GCLP_HICONSM, reinterpret_cast<LONG_PTR>(hSmall));
            ::SendMessageA(hwnd, WM_SETICON, ICON_SMALL, reinterpret_cast<LPARAM>(hSmall));
        }
    }
    ::SetWindowPos(hwnd, nullptr, 0, 0, 0, 0,
                   SWP_NOMOVE | SWP_NOSIZE | SWP_NOZORDER | SWP_NOACTIVATE | SWP_FRAMECHANGED);

    if (doRehide) {
        ::ShowWindow(hwnd, SW_SHOW);
        ::SetForegroundWindow(hwnd);
        MSG msg{};
        while (::PeekMessageW(&msg, hwnd, WM_GETICON, WM_GETICON, PM_REMOVE)) {
            ::DispatchMessageW(&msg);
        }
    }
    LOG_INFO("render") << "Win32 window icon applied: big=" << (hBig ? "ok" : "none")
                       << " small=" << (hSmall ? "ok" : "none")
                       << " rehide=" << (doRehide ? "yes" : "no");
}

struct Win32DropSubclassEntry {
    Viewer* viewer = nullptr;
    WNDPROC origProc = nullptr;
    bool unicode = true;
};

std::mutex gWin32DropMutex;
std::unordered_map<HWND, Win32DropSubclassEntry> gWin32DropMap;

LRESULT CALLBACK viewerDropSubclassProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    Win32DropSubclassEntry entry{};
    {
        std::lock_guard<std::mutex> lock(gWin32DropMutex);
        auto it = gWin32DropMap.find(hwnd);
        if (it != gWin32DropMap.end()) {
            entry = it->second;
            if (msg == WM_NCDESTROY) {
                gWin32DropMap.erase(it);
            }
        }
    }

    if (msg == WM_DROPFILES && wParam != 0) {
        HDROP hDrop = reinterpret_cast<HDROP>(wParam);
        POINT pt{};
        ::DragQueryPoint(hDrop, &pt);
        const UINT count = ::DragQueryFileW(hDrop, 0xFFFFFFFFu, nullptr, 0u);
        Viewer::DroppedFilesEvent ev{};
        ev.clientX = static_cast<int>(pt.x);
        ev.clientY = static_cast<int>(pt.y);
        if (count > 0u && count <= 256u) {
            ev.paths.reserve(count);
            for (UINT i = 0u; i < count; ++i) {
                const UINT len = ::DragQueryFileW(hDrop, i, nullptr, 0u);
                if (len == 0u || len > 32767u) continue;
                std::wstring buf(static_cast<std::size_t>(len) + 1u, L'\0');
                const UINT copied = ::DragQueryFileW(hDrop, i, buf.data(), len + 1u);
                if (copied > 0u) {
                    buf.resize(copied);
                    ev.paths.emplace_back(std::filesystem::path(buf));
                }
            }
        }
        ::DragFinish(hDrop);
        if (entry.viewer && !ev.paths.empty()) {
            entry.viewer->enqueueDroppedFiles(std::move(ev));
        }
        return 0;
    }

    if (msg == WM_NCDESTROY && entry.origProc) {
        if (entry.unicode) {
            ::SetWindowLongPtrW(hwnd, GWLP_WNDPROC, reinterpret_cast<LONG_PTR>(entry.origProc));
        } else {
            ::SetWindowLongPtrA(hwnd, GWLP_WNDPROC, reinterpret_cast<LONG_PTR>(entry.origProc));
        }
    }

    if (entry.origProc) {
        return entry.unicode
            ? ::CallWindowProcW(entry.origProc, hwnd, msg, wParam, lParam)
            : ::CallWindowProcA(entry.origProc, hwnd, msg, wParam, lParam);
    }
    return ::DefWindowProcW(hwnd, msg, wParam, lParam);
}
#endif
} // namespace

Viewer::~Viewer() {
    uninstallWin32DropTarget();
}

void Viewer::installWin32DropTarget() {
#ifdef _WIN32
    uninstallWin32DropTarget();
    auto* win32 = dynamic_cast<vsgWin32::Win32_Window*>(window_.get());
    if (!win32) return;
    HWND hwnd = *win32;
    if (!hwnd || !::IsWindow(hwnd)) return;

    ::DragAcceptFiles(hwnd, TRUE);

    // Allow WM_DROPFILES across UIPI integrity boundaries when Explorer runs at medium IL.
    if (HMODULE user32 = ::GetModuleHandleW(L"user32.dll")) {
        using ChangeWindowMessageFilterExFn = BOOL(WINAPI*)(HWND, UINT, DWORD, void*);
        void* rawSym = reinterpret_cast<void*>(::GetProcAddress(user32, "ChangeWindowMessageFilterEx"));
        if (rawSym) {
            auto fn = reinterpret_cast<ChangeWindowMessageFilterExFn>(rawSym);
            constexpr DWORD kMsgFltAllow = 1u;
            constexpr UINT kWmCopyGlobalData = 0x0049u;
            fn(hwnd, WM_DROPFILES, kMsgFltAllow, nullptr);
            fn(hwnd, WM_COPYDATA, kMsgFltAllow, nullptr);
            fn(hwnd, kWmCopyGlobalData, kMsgFltAllow, nullptr);
        }
    }

    const bool unicodeWin = (::IsWindowUnicode(hwnd) != FALSE);
    const LONG_PTR prevProc = unicodeWin
        ? ::SetWindowLongPtrW(hwnd, GWLP_WNDPROC, reinterpret_cast<LONG_PTR>(&viewerDropSubclassProc))
        : ::SetWindowLongPtrA(hwnd, GWLP_WNDPROC, reinterpret_cast<LONG_PTR>(&viewerDropSubclassProc));
    if (prevProc != 0 && reinterpret_cast<WNDPROC>(prevProc) != &viewerDropSubclassProc) {
        std::lock_guard<std::mutex> lock(gWin32DropMutex);
        gWin32DropMap[hwnd] = Win32DropSubclassEntry{this, reinterpret_cast<WNDPROC>(prevProc), unicodeWin};
        dropSubclassHwnd_ = static_cast<void*>(hwnd);
        LOG_INFO("render") << "Win32 WM_DROPFILES drag-and-drop target installed";
    }
#endif
}

void Viewer::uninstallWin32DropTarget() noexcept {
#ifdef _WIN32
    HWND hwnd = static_cast<HWND>(dropSubclassHwnd_);
    dropSubclassHwnd_ = nullptr;
    if (!hwnd) return;
    Win32DropSubclassEntry entry{};
    bool found = false;
    {
        std::lock_guard<std::mutex> lock(gWin32DropMutex);
        auto it = gWin32DropMap.find(hwnd);
        if (it != gWin32DropMap.end()) {
            entry = it->second;
            gWin32DropMap.erase(it);
            found = true;
        }
    }
    if (::IsWindow(hwnd)) {
        if (found && entry.origProc) {
            const LONG_PTR curProc = entry.unicode
                ? ::GetWindowLongPtrW(hwnd, GWLP_WNDPROC)
                : ::GetWindowLongPtrA(hwnd, GWLP_WNDPROC);
            if (reinterpret_cast<WNDPROC>(curProc) == &viewerDropSubclassProc) {
                if (entry.unicode) {
                    ::SetWindowLongPtrW(hwnd, GWLP_WNDPROC, reinterpret_cast<LONG_PTR>(entry.origProc));
                } else {
                    ::SetWindowLongPtrA(hwnd, GWLP_WNDPROC, reinterpret_cast<LONG_PTR>(entry.origProc));
                }
            }
        }
        ::DragAcceptFiles(hwnd, FALSE);
    }
#endif
}

void* Viewer::nativeWindowHandle() const noexcept {
#ifdef _WIN32
    auto* win32 = dynamic_cast<vsgWin32::Win32_Window*>(window_.get());
    if (!win32) return nullptr;
    HWND hwnd = *win32;
    return (hwnd && ::IsWindow(hwnd)) ? static_cast<void*>(hwnd) : nullptr;
#else
    return nullptr;
#endif
}

void Viewer::enqueueDroppedFiles(DroppedFilesEvent event) {
    if (event.paths.empty()) return;
    std::lock_guard<std::mutex> lock(droppedFilesMutex_);
    droppedFiles_.push_back(std::move(event));
}

std::vector<Viewer::DroppedFilesEvent> Viewer::takeDroppedFileEvents() {
    std::vector<DroppedFilesEvent> out;
    std::lock_guard<std::mutex> lock(droppedFilesMutex_);
    out.swap(droppedFiles_);
    return out;
}

void Viewer::quiesce(double graceSeconds) {
    uninstallWin32DropTarget();
    if (!viewer_) return;
    viewer_->close(); // the window goes now, not after the scene has been freed

    // Tell the pager's read threads to stop taking work. numActiveRequests
    // counts queued requests rather than reads in flight, so it does not fall
    // to zero here - while the camera moves the queue refills as fast as it
    // drains, and after cancelling it simply stays where it was. It is not a
    // signal to wait on.
    for (const auto& task : viewer_->recordAndSubmitTasks)
        if (task && task->databasePager && task->databasePager->status) task->databasePager->status->set(false);

    // A short grace instead. A tile is written into the on-disk cache as it
    // arrives, and leaving mid-write would leave a truncated file that every
    // later run fails to decode. That write is one pass over a buffer that has
    // already been downloaded - microseconds - so a brief pause covers it.
    // What can take seconds is a read still waiting on the network, and a
    // thread blocked there has not started writing anything, so abandoning it
    // costs nothing.
    std::this_thread::sleep_for(std::chrono::duration<double>(std::max(0.0, graceSeconds)));
}

bool Viewer::create(const ViewerSettings& settings) {
    settings_ = settings;

    platform::enableHighDpiAwareness(); // client rect in physical pixels == swapchain extent

    options_ = vsg::Options::create();
    options_->add(vsgXchange::all::create()); // glTF/KTX/PNG/JPEG readers + http tile fetching
    const std::filesystem::path tileCache =
        settings_.tileCacheDir.empty() ? platform::mapsDir() : settings_.tileCacheDir;
    options_->fileCache = vsg::Path(tileCache.string());
    options_->sharedObjects = vsg::SharedObjects::create();

    auto traits = vsg::WindowTraits::create();
    traits->windowTitle = settings.title;
    unsigned screenWidth = 0, screenHeight = 0;
    platform::screenSize(screenWidth, screenHeight);
    traits->width = screenWidth ? screenWidth : settings.width;
    traits->height = screenHeight ? screenHeight : settings.height;
    traits->fullscreen = true;
    traits->debugLayer = settings.debugLayer;
    traits->samples = settings.samples;
    // Depth precision over the 2 m .. 200 km range of a full-Earth scene (design 12.3).
    traits->depthFormat = VK_FORMAT_D32_SFLOAT;
    // The depth resolved to one sample as the frame's pass ends (Vulkan 1.2's depth resolve), for the pass over the
    // scene (setScene's overScene) to test against
    traits->vulkanVersion = VK_API_VERSION_1_2;
    traits->depthImageUsage |= VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    // and the swapchain's images copied from (the scene's colour for that pass; screenshots) and blitted to (dynamic 3-D render resolution upscale)
    traits->swapchainPreferences.imageUsage |= VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    // Vsync (FIFO) paces the loop for free; a frame cap needs a non-blocking present.
    if (settings_.maxFps > 0.0) traits->swapchainPreferences.presentMode = VK_PRESENT_MODE_MAILBOX_KHR;

    viewer_ = vsg::Viewer::create();
    window_ = vsg::Window::create(traits);
    if (!window_) {
        LOG_ERROR("render") << "could not create a Vulkan window (is a Vulkan 1.1 driver installed?)";
        return false;
    }
#ifdef _WIN32
    applyWin32WindowIcon(window_, /*recreateTaskbarButton=*/true);
    installWin32DropTarget();
#endif
    viewer_->addWindow(window_);

    const auto& physical = window_->getOrCreatePhysicalDevice();
    // a draw's own shading rate, coarser than its pixels where what it draws is soft (the contrails' march at large
    // window sizes): asked for before the device is made (on first use), when the device has it
    if (physical->supportsDeviceExtension(VK_KHR_FRAGMENT_SHADING_RATE_EXTENSION_NAME)) {
        const auto rate = physical->getFeatures<VkPhysicalDeviceFragmentShadingRateFeaturesKHR,
                                                VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FRAGMENT_SHADING_RATE_FEATURES_KHR>();
        if (rate.pipelineFragmentShadingRate) {
            traits->deviceExtensionNames.push_back(VK_KHR_FRAGMENT_SHADING_RATE_EXTENSION_NAME);
            if (!traits->deviceFeatures) traits->deviceFeatures = vsg::DeviceFeatures::create();
            traits->deviceFeatures->get<VkPhysicalDeviceFragmentShadingRateFeaturesKHR,
                                        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FRAGMENT_SHADING_RATE_FEATURES_KHR>()
                .pipelineFragmentShadingRate = VK_TRUE;
            coarseShading_ = true;
        }
    }
    {
        VkPhysicalDeviceIDProperties idProps{};
        idProps.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ID_PROPERTIES;
        VkPhysicalDeviceProperties2 props2{};
        props2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
        props2.pNext = &idProps;
        vkGetPhysicalDeviceProperties2(*physical, &props2);
        std::memcpy(deviceUuid_, idProps.deviceUUID, sizeof(deviceUuid_));
        hasDeviceUuid_ = true;
    }
#ifdef VK_EXT_MEMORY_BUDGET_EXTENSION_NAME
    if (physical->supportsDeviceExtension(VK_EXT_MEMORY_BUDGET_EXTENSION_NAME)) {
        traits->deviceExtensionNames.push_back(VK_EXT_MEMORY_BUDGET_EXTENSION_NAME);
        memoryBudgetSupported_ = true;
    }
#endif
#ifdef _WIN32
    if (physical->supportsDeviceExtension(VK_KHR_EXTERNAL_MEMORY_WIN32_EXTENSION_NAME) &&
        physical->supportsDeviceExtension(VK_KHR_EXTERNAL_SEMAPHORE_WIN32_EXTENSION_NAME)) {
        traits->deviceExtensionNames.push_back(VK_KHR_EXTERNAL_MEMORY_WIN32_EXTENSION_NAME);
        traits->deviceExtensionNames.push_back(VK_KHR_EXTERNAL_SEMAPHORE_WIN32_EXTENSION_NAME);
        externalMemoryWin32_ = true;
    }
#endif
    // Instance was already created with validation layers above; Vulkan 1.0+ deprecates device layers
    // (VUID-VkDeviceCreateInfo-enabledLayerCount-12384), so pass an empty layer list to vkCreateDevice.
    traits->requestedLayers.clear();
    LOG_INFO("render") << "Vulkan device: " << physical->getProperties().deviceName << ", " << window_->extent2D().width << "x"
                       << window_->extent2D().height << (settings.debugLayer ? ", validation on" : "")
                       << (externalMemoryWin32_ ? ", external_memory_win32" : "");
    return true;
}

namespace {

// The scene's colour copied out of the swapchain image the frame draws into, between the frame's pass and the pass
// over it: the image left as a colour attachment for that pass, the copy as a texture. Not wanted, the image is only
// handed on to that pass and the copy keeps what it had (made once, so it is always a texture to bind).
class CopySceneColour : public vsg::Inherit<vsg::Command, CopySceneColour> {
public:
    CopySceneColour(vsg::ref_ptr<vsg::Window> w, vsg::ref_ptr<vsg::Image> t, const bool* w2, const VkExtent2D* activeExt) :
        window(w), target(std::move(t)), wanted(w2), activeExtent(activeExt) {}
    vsg::observer_ptr<vsg::Window> window;
    vsg::ref_ptr<vsg::Image> target;
    const bool* wanted;
    const VkExtent2D* activeExtent;
    mutable bool made = false;

    void compile(vsg::Context& context) override { target->compile(context); }
    void record(vsg::CommandBuffer& commandBuffer) const override {
        auto w = window.ref_ptr();
        if (!w) return;
        const std::size_t index = w->imageIndex();
        if (index >= w->numFrames()) return;
        const VkImage source = w->imageView(index)->image->vk(commandBuffer.deviceID);
        const VkImage copy = target->vk(commandBuffer.deviceID);
        const VkImageSubresourceRange range{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        const auto barrier = [&](VkImage image, VkAccessFlags from, VkAccessFlags to, VkImageLayout a, VkImageLayout b) {
            VkImageMemoryBarrier m{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER, nullptr, from, to, a, b, VK_QUEUE_FAMILY_IGNORED, VK_QUEUE_FAMILY_IGNORED,
                                   image, range};
            return m;
        };
        if (made && !*wanted) {
            const VkImageMemoryBarrier handOn = barrier(source, VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
                                                        VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
                                                        VK_IMAGE_LAYOUT_PRESENT_SRC_KHR, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL);
            vkCmdPipelineBarrier(commandBuffer, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, 0, 0,
                                 nullptr, 0, nullptr, 1, &handOn);
            return;
        }
        made = true;
        const VkImageMemoryBarrier before[2] = {
            barrier(source, VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
                    VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL),
            barrier(copy, VK_ACCESS_SHADER_READ_BIT, VK_ACCESS_TRANSFER_WRITE_BIT, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL)};
        vkCmdPipelineBarrier(commandBuffer, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                             VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 2, before);
        const VkExtent2D swap = w->extent2D();
        const VkExtent2D extent = (activeExtent && activeExtent->width > 0 && activeExtent->height > 0)
                                      ? VkExtent2D{std::min(activeExtent->width, swap.width), std::min(activeExtent->height, swap.height)}
                                      : swap;
        VkImageCopy region{};
        region.srcSubresource = VkImageSubresourceLayers{VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        region.dstSubresource = region.srcSubresource;
        region.extent = VkExtent3D{std::min(extent.width, target->extent.width), std::min(extent.height, target->extent.height), 1};
        vkCmdCopyImage(commandBuffer, source, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, copy, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);
        const VkImageMemoryBarrier after[2] = {
            barrier(source, VK_ACCESS_TRANSFER_READ_BIT, VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
                    VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL),
            barrier(copy, VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                    VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL)};
        vkCmdPipelineBarrier(commandBuffer, VK_PIPELINE_STAGE_TRANSFER_BIT,
                             VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, nullptr, 0, nullptr, 2, after);
    }
};

// Resolved full-res D32_SFLOAT depth copied out of the window's depth image between the main render pass and
// betweenPass/overPass (for offscreen volumetric raymarching and depth-aware bilateral upsampling).
class CopySceneDepth : public vsg::Inherit<vsg::Command, CopySceneDepth> {
public:
    CopySceneDepth(vsg::ref_ptr<vsg::Window> w, vsg::ref_ptr<vsg::Image> t, const bool* w2, const VkExtent2D* activeExt) :
        window(w), target(std::move(t)), wanted(w2), activeExtent(activeExt) {}
    vsg::observer_ptr<vsg::Window> window;
    vsg::ref_ptr<vsg::Image> target;
    const bool* wanted;
    const VkExtent2D* activeExtent;
    mutable bool made = false;

    void compile(vsg::Context& context) override { target->compile(context); }
    void record(vsg::CommandBuffer& commandBuffer) const override {
        auto w = window.ref_ptr();
        if (!w || !target) return;
        auto depthView = w->getDepthImageView();
        if (!depthView || !depthView->image) return;
        if (made && !*wanted) return;
        made = true;
        const VkImage source = depthView->image->vk(commandBuffer.deviceID);
        const VkImage copy = target->vk(commandBuffer.deviceID);
        const VkImageSubresourceRange range{VK_IMAGE_ASPECT_DEPTH_BIT, 0, 1, 0, 1};
        const auto barrier = [&](VkImage image, VkAccessFlags from, VkAccessFlags to, VkImageLayout a, VkImageLayout b) {
            return VkImageMemoryBarrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER, nullptr, from, to, a, b,
                                        VK_QUEUE_FAMILY_IGNORED, VK_QUEUE_FAMILY_IGNORED, image, range};
        };
        const VkImageMemoryBarrier before[2] = {
            barrier(source, VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT,
                    VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL),
            barrier(copy, VK_ACCESS_SHADER_READ_BIT, VK_ACCESS_TRANSFER_WRITE_BIT,
                    VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL)};
        vkCmdPipelineBarrier(commandBuffer,
                             VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                             VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 2, before);
        const VkExtent2D swap = w->extent2D();
        const VkExtent2D extent = (activeExtent && activeExtent->width > 0 && activeExtent->height > 0)
                                      ? VkExtent2D{std::min(activeExtent->width, swap.width), std::min(activeExtent->height, swap.height)}
                                      : swap;
        VkImageCopy region{};
        region.srcSubresource = VkImageSubresourceLayers{VK_IMAGE_ASPECT_DEPTH_BIT, 0, 0, 1};
        region.dstSubresource = region.srcSubresource;
        region.extent = VkExtent3D{std::min(extent.width, target->extent.width), std::min(extent.height, target->extent.height), 1};
        vkCmdCopyImage(commandBuffer, source, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, copy, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);
        const VkImageMemoryBarrier after[2] = {
            barrier(source, VK_ACCESS_TRANSFER_READ_BIT,
                    VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
                    VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL),
            barrier(copy, VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT,
                    VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL)};
        vkCmdPipelineBarrier(commandBuffer, VK_PIPELINE_STAGE_TRANSFER_BIT,
                             VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT |
                                 VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                             0, 0, nullptr, 0, nullptr, 2, after);
    }
};

float srgbChannelToLinear(float c) noexcept {
    return (c <= 0.04045f) ? (c / 12.92f) : std::pow((c + 0.055f) / 1.055f, 2.4f);
}

// Blit the rendered 3-D origin-(0,0) subregion [0..activeExtent] onto swapchain sub-rect `dstViewportRect`
// (or full swapchain for 1K/2K fullscreen scaling) via `staging` (sceneCopy_, distinct VkImage so there is zero
// self-blit overlap) right before native-res ImGui draws. Clears the full swapchain to studio obsidian (#0b0f17)
// before blitting whenever `dstViewportRect` does not cover the full swapchain.
// Strictly a 0.000 ms no-op when fullscreen at native resolution.
class UpscaleSceneToSwapchain : public vsg::Inherit<vsg::Command, UpscaleSceneToSwapchain> {
public:
    UpscaleSceneToSwapchain(vsg::ref_ptr<vsg::Window> w, vsg::ref_ptr<vsg::Image> stagingImg,
                            const VkExtent2D* activeExt, const SceneViewportRect* dstRect,
                            const bool* blitOk, bool hasUi, bool isSrgb) :
        window(w), staging(std::move(stagingImg)), activeExtent(activeExt),
        dstViewportRect(dstRect), blitSupported(blitOk), hasUiPass(hasUi), isSrgbSwapchain(isSrgb) {}
    vsg::observer_ptr<vsg::Window> window;
    vsg::ref_ptr<vsg::Image> staging;
    const VkExtent2D* activeExtent;
    const SceneViewportRect* dstViewportRect;
    const bool* blitSupported;
    bool hasUiPass = true;
    bool isSrgbSwapchain = false;

    void record(vsg::CommandBuffer& commandBuffer) const override {
        auto w = window.ref_ptr();
        if (!w) return;
        const std::size_t index = w->imageIndex();
        if (index >= w->numFrames()) return;
        const VkImage swapImg = w->imageView(index)->image->vk(commandBuffer.deviceID);
        const VkExtent2D swap = w->extent2D();
        if (swap.width == 0u || swap.height == 0u) return;
        const VkImageSubresourceRange range{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        const auto barrier = [&](VkImage image, VkAccessFlags from, VkAccessFlags to, VkImageLayout a, VkImageLayout b) {
            return VkImageMemoryBarrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER, nullptr, from, to, a, b,
                                        VK_QUEUE_FAMILY_IGNORED, VK_QUEUE_FAMILY_IGNORED, image, range};
        };

        const std::uint32_t srcW = (activeExtent && activeExtent->width > 0u) ? std::min(activeExtent->width, swap.width) : swap.width;
        const std::uint32_t srcH = (activeExtent && activeExtent->height > 0u) ? std::min(activeExtent->height, swap.height) : swap.height;
        const SceneViewportRect dst = (dstViewportRect && dstViewportRect->width > 0u && dstViewportRect->height > 0u)
                                          ? Viewer::resolveSceneViewportRect(*dstViewportRect, swap)
                                          : SceneViewportRect{0u, 0u, swap.width, swap.height};
        const bool subRectActive =
            (dst.x != 0u || dst.y != 0u || dst.width != swap.width || dst.height != swap.height);
        const bool needBlit = blitSupported && *blitSupported && staging &&
                              srcW > 0u && srcH > 0u &&
                              srcW <= staging->extent.width && srcH <= staging->extent.height &&
                              (subRectActive || srcW != dst.width || srcH != dst.height);

        if (!needBlit) {
            if (!hasUiPass) {
                const VkImageMemoryBarrier toPresent = barrier(swapImg, VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT, 0,
                                                               VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR);
                vkCmdPipelineBarrier(commandBuffer, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
                                     VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, 0, 0, nullptr, 0, nullptr, 1, &toPresent);
            }
            return;
        }

        const VkImage stageImg = staging->vk(commandBuffer.deviceID);
        const VkImageMemoryBarrier step1[2] = {
            barrier(swapImg, VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT,
                    VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL),
            barrier(stageImg, VK_ACCESS_SHADER_READ_BIT, VK_ACCESS_TRANSFER_WRITE_BIT,
                    VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL)};
        vkCmdPipelineBarrier(commandBuffer, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                             VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 2, step1);

        VkImageCopy copyReg{};
        copyReg.srcSubresource = VkImageSubresourceLayers{VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        copyReg.dstSubresource = copyReg.srcSubresource;
        copyReg.extent = VkExtent3D{srcW, srcH, 1};
        vkCmdCopyImage(commandBuffer, swapImg, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, stageImg, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copyReg);

        const VkImageMemoryBarrier step2[2] = {
            barrier(stageImg, VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT,
                    VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL),
            barrier(swapImg, VK_ACCESS_TRANSFER_READ_BIT, VK_ACCESS_TRANSFER_WRITE_BIT,
                    VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL)};
        vkCmdPipelineBarrier(commandBuffer, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 2, step2);

        if (subRectActive) {
            // Clear the full swapchain behind docks to studio obsidian (#0b0f17) before blitting the 3-D sub-rect,
            // with an explicit TRANSFER_WRITE -> TRANSFER_WRITE barrier to avoid any WAW validation hazard.
            VkClearColorValue obsidianClear{};
            if (isSrgbSwapchain) {
                obsidianClear.float32[0] = srgbChannelToLinear(11.0f / 255.0f);
                obsidianClear.float32[1] = srgbChannelToLinear(15.0f / 255.0f);
                obsidianClear.float32[2] = srgbChannelToLinear(23.0f / 255.0f);
                obsidianClear.float32[3] = 1.0f;
            } else {
                obsidianClear.float32[0] = 11.0f / 255.0f;
                obsidianClear.float32[1] = 15.0f / 255.0f;
                obsidianClear.float32[2] = 23.0f / 255.0f;
                obsidianClear.float32[3] = 1.0f;
            }
            vkCmdClearColorImage(commandBuffer, swapImg, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &obsidianClear, 1, &range);
            const VkImageMemoryBarrier clearToBlit = barrier(
                swapImg, VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_TRANSFER_WRITE_BIT,
                VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
            vkCmdPipelineBarrier(commandBuffer, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                                 0, 0, nullptr, 0, nullptr, 1, &clearToBlit);
        }

        VkImageBlit blit{};
        blit.srcSubresource = VkImageSubresourceLayers{VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        blit.srcOffsets[0] = VkOffset3D{0, 0, 0};
        blit.srcOffsets[1] = VkOffset3D{static_cast<std::int32_t>(srcW), static_cast<std::int32_t>(srcH), 1};
        blit.dstSubresource = blit.srcSubresource;
        blit.dstOffsets[0] = VkOffset3D{static_cast<std::int32_t>(dst.x), static_cast<std::int32_t>(dst.y), 0};
        blit.dstOffsets[1] = VkOffset3D{static_cast<std::int32_t>(dst.x + dst.width), static_cast<std::int32_t>(dst.y + dst.height), 1};
        const VkFilter filter = (srcW == dst.width && srcH == dst.height) ? VK_FILTER_NEAREST : VK_FILTER_LINEAR;
        vkCmdBlitImage(commandBuffer, stageImg, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, swapImg, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                       1, &blit, filter);

        const VkImageLayout dstLayout = hasUiPass ? VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL : VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
        const VkAccessFlags dstAccess = hasUiPass ? (VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT) : 0;
        const VkPipelineStageFlags dstStage = hasUiPass
            ? (VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT)
            : (VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);
        const VkImageMemoryBarrier step3[2] = {
            barrier(swapImg, VK_ACCESS_TRANSFER_WRITE_BIT, dstAccess, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, dstLayout),
            barrier(stageImg, VK_ACCESS_TRANSFER_READ_BIT, VK_ACCESS_SHADER_READ_BIT,
                    VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL)};
        vkCmdPipelineBarrier(commandBuffer, VK_PIPELINE_STAGE_TRANSFER_BIT, dstStage, 0, 0, nullptr, 0, nullptr, 2, step3);
    }
};

} // namespace

vsg::ref_ptr<vsg::ImageInfo> Viewer::sceneColour() {
    if (sceneColour_ || !window_) return sceneColour_;
    VkExtent2D extent = window_->extent2D();
    unsigned sw = 0, sh = 0;
    platform::screenSize(sw, sh);
    sceneCopy_ = vsg::Image::create();
    sceneCopy_->imageType = VK_IMAGE_TYPE_2D;
    sceneCopy_->format = window_->surfaceFormat().format;
    sceneCopy_->extent = VkExtent3D{std::max(extent.width, sw), std::max(extent.height, sh), 1};
    sceneCopy_->mipLevels = 1;
    sceneCopy_->arrayLayers = 1;
    sceneCopy_->samples = VK_SAMPLE_COUNT_1_BIT;
    sceneCopy_->tiling = VK_IMAGE_TILING_OPTIMAL;
    sceneCopy_->usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    auto sampler = vsg::Sampler::create();
    sampler->minFilter = sampler->magFilter = VK_FILTER_LINEAR;
    sampler->addressModeU = sampler->addressModeV = sampler->addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sceneColour_ = vsg::ImageInfo::create(sampler, vsg::ImageView::create(sceneCopy_, VK_IMAGE_ASPECT_COLOR_BIT), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    return sceneColour_;
}

vsg::ref_ptr<vsg::ImageInfo> Viewer::sceneDepth() {
    if (sceneDepth_ || !window_) return sceneDepth_;
    VkExtent2D extent = window_->extent2D();
    unsigned sw = 0, sh = 0;
    platform::screenSize(sw, sh);
    sceneDepthCopy_ = vsg::Image::create();
    sceneDepthCopy_->imageType = VK_IMAGE_TYPE_2D;
    sceneDepthCopy_->format = window_->depthFormat();
    sceneDepthCopy_->extent = VkExtent3D{std::max(extent.width, sw), std::max(extent.height, sh), 1};
    sceneDepthCopy_->mipLevels = 1;
    sceneDepthCopy_->arrayLayers = 1;
    sceneDepthCopy_->samples = VK_SAMPLE_COUNT_1_BIT;
    sceneDepthCopy_->tiling = VK_IMAGE_TILING_OPTIMAL;
    sceneDepthCopy_->usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    auto sampler = vsg::Sampler::create();
    sampler->minFilter = sampler->magFilter = VK_FILTER_NEAREST;
    sampler->addressModeU = sampler->addressModeV = sampler->addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler->maxLod = 0.0f;
    sceneDepth_ = vsg::ImageInfo::create(sampler, vsg::ImageView::create(sceneDepthCopy_, VK_IMAGE_ASPECT_DEPTH_BIT),
                                         VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    return sceneDepth_;
}

vsg::ref_ptr<vsg::RenderPass> Viewer::overPass() {
    if (overPass_ || !window_) return overPass_;
    // the swapchain image and the resolved depth as the frame's pass left them, nothing cleared (the depth stored
    // too, though nothing reads it after: NVIDIA's driver lost the device on a frame that loaded it, drew nothing in
    // the pass and let it go - a frame with no gas and no panels).
    // Final colour layout stays COLOR_ATTACHMENT_OPTIMAL so UpscaleSceneToSwapchain + uiPass() can run cleanly after.
    auto device = window_->getOrCreateDevice();
    const vsg::AttachmentDescription colour{0, window_->surfaceFormat().format, VK_SAMPLE_COUNT_1_BIT, VK_ATTACHMENT_LOAD_OP_LOAD,
                                            VK_ATTACHMENT_STORE_OP_STORE, VK_ATTACHMENT_LOAD_OP_DONT_CARE, VK_ATTACHMENT_STORE_OP_DONT_CARE,
                                            VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    const vsg::AttachmentDescription depth{0, window_->depthFormat(), VK_SAMPLE_COUNT_1_BIT, VK_ATTACHMENT_LOAD_OP_LOAD,
                                           VK_ATTACHMENT_STORE_OP_STORE, VK_ATTACHMENT_LOAD_OP_DONT_CARE, VK_ATTACHMENT_STORE_OP_DONT_CARE,
                                           VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
    vsg::SubpassDescription subpass;
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachments.push_back(vsg::AttachmentReference{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL});
    subpass.depthStencilAttachments.push_back(vsg::AttachmentReference{1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL});
    vsg::SubpassDependency in{};
    in.srcSubpass = VK_SUBPASS_EXTERNAL;
    in.dstSubpass = 0;
    in.srcStageMask = VK_PIPELINE_STAGE_TRANSFER_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    in.dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT |
                      VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    in.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    in.dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT |
                       VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT |
                       VK_ACCESS_SHADER_READ_BIT;
    overPass_ = vsg::RenderPass::create(device, vsg::RenderPass::Attachments{colour, depth}, vsg::RenderPass::Subpasses{subpass},
                                        vsg::RenderPass::Dependencies{in});
    return overPass_;
}

vsg::ref_ptr<vsg::RenderPass> Viewer::uiPass() {
    if (uiPass_ || !window_) return uiPass_;
    auto device = window_->getOrCreateDevice();
    const vsg::AttachmentDescription colour{0, window_->surfaceFormat().format, VK_SAMPLE_COUNT_1_BIT, VK_ATTACHMENT_LOAD_OP_LOAD,
                                            VK_ATTACHMENT_STORE_OP_STORE, VK_ATTACHMENT_LOAD_OP_DONT_CARE, VK_ATTACHMENT_STORE_OP_DONT_CARE,
                                            VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR};
    vsg::SubpassDescription subpass;
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachments.push_back(vsg::AttachmentReference{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL});
    vsg::SubpassDependency in{};
    in.srcSubpass = VK_SUBPASS_EXTERNAL;
    in.dstSubpass = 0;
    in.srcStageMask = VK_PIPELINE_STAGE_TRANSFER_BIT | VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    in.dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    in.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    in.dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    uiPass_ = vsg::RenderPass::create(device, vsg::RenderPass::Attachments{colour}, vsg::RenderPass::Subpasses{subpass},
                                      vsg::RenderPass::Dependencies{in});
    return uiPass_;
}

vsg::ref_ptr<vsgImGui::RenderImGui> Viewer::createImGui() {
    if (!window_) return {};
    // Rendered in its own native-resolution single-sample colour pass after optional 3-D scene upscaling so all text/MFDs stay razor-sharp.
    auto device = window_->getOrCreateDevice();
    auto physical = device->getPhysicalDevice();
    uint32_t queueFamily = 0;
    std::tie(queueFamily, std::ignore) = physical->getQueueFamily(window_->traits()->queueFlags, window_->getSurface());
    VkSurfaceCapabilitiesKHR capabilities;
    vkGetPhysicalDeviceSurfaceCapabilitiesKHR(*physical, *(window_->getSurface()), &capabilities);
    uint32_t imageCount = std::max(3u, capabilities.minImageCount);
    if (capabilities.maxImageCount > 0) imageCount = std::min(imageCount, capabilities.maxImageCount);
    return vsgImGui::RenderImGui::create(device, queueFamily, uiPass(), capabilities.minImageCount, imageCount, window_->extent2D());
}

VkExtent2D Viewer::resolveActiveRenderExtent(VkExtent2D swapExtent) const noexcept {
    if (swapExtent.width == 0u || swapExtent.height == 0u) return swapExtent;
    if (!blitSupported_ || !overGraph_ || requestedRenderExtent_.width == 0u || requestedRenderExtent_.height == 0u) {
        return swapExtent;
    }
    const std::uint32_t w = std::clamp(requestedRenderExtent_.width, std::min(320u, swapExtent.width), swapExtent.width);
    const std::uint32_t h = std::clamp(requestedRenderExtent_.height, std::min(180u, swapExtent.height), swapExtent.height);
    return VkExtent2D{w, h};
}

SceneViewportRect Viewer::resolveSceneViewportRect(SceneViewportRect requested, VkExtent2D swapExtent) noexcept {
    if (swapExtent.width == 0u || swapExtent.height == 0u) return SceneViewportRect{};
    if (requested.width == 0u || requested.height == 0u) {
        return SceneViewportRect{0u, 0u, swapExtent.width, swapExtent.height};
    }
    constexpr std::uint32_t kMinSceneViewportDim = 64u;
    const std::uint32_t minW = std::min(kMinSceneViewportDim, swapExtent.width);
    const std::uint32_t minH = std::min(kMinSceneViewportDim, swapExtent.height);
    const std::uint32_t x = std::min(requested.x, swapExtent.width - minW);
    const std::uint32_t y = std::min(requested.y, swapExtent.height - minH);
    const std::uint32_t w = std::clamp(requested.width, minW, swapExtent.width - x);
    const std::uint32_t h = std::clamp(requested.height, minH, swapExtent.height - y);
    return SceneViewportRect{x, y, w, h};
}

SceneViewportRect Viewer::mapViewportToRenderExtent(SceneViewportRect swapRect, VkExtent2D swapExtent,
                                                    VkExtent2D renderExtent) noexcept {
    if (renderExtent.width == 0u || renderExtent.height == 0u) return SceneViewportRect{};
    if (swapExtent.width == 0u || swapExtent.height == 0u || swapRect.width == 0u || swapRect.height == 0u) {
        return SceneViewportRect{0u, 0u, renderExtent.width, renderExtent.height};
    }
    if (renderExtent.width == swapExtent.width && renderExtent.height == swapExtent.height) {
        const std::uint32_t x = std::min(swapRect.x, renderExtent.width - 1u);
        const std::uint32_t y = std::min(swapRect.y, renderExtent.height - 1u);
        const std::uint32_t w = std::clamp(swapRect.width, 1u, renderExtent.width - x);
        const std::uint32_t h = std::clamp(swapRect.height, 1u, renderExtent.height - y);
        return SceneViewportRect{x, y, w, h};
    }
    const double scaleX = static_cast<double>(renderExtent.width) / static_cast<double>(swapExtent.width);
    const double scaleY = static_cast<double>(renderExtent.height) / static_cast<double>(swapExtent.height);
    const std::int64_t x0I = std::llround(static_cast<double>(swapRect.x) * scaleX);
    const std::int64_t y0I = std::llround(static_cast<double>(swapRect.y) * scaleY);
    const std::int64_t x1I = std::llround(static_cast<double>(swapRect.x + swapRect.width) * scaleX);
    const std::int64_t y1I = std::llround(static_cast<double>(swapRect.y + swapRect.height) * scaleY);
    const std::uint32_t x0 = static_cast<std::uint32_t>(
        std::clamp<std::int64_t>(x0I, 0, static_cast<std::int64_t>(renderExtent.width - 1u)));
    const std::uint32_t y0 = static_cast<std::uint32_t>(
        std::clamp<std::int64_t>(y0I, 0, static_cast<std::int64_t>(renderExtent.height - 1u)));
    const std::uint32_t x1 = static_cast<std::uint32_t>(
        std::clamp<std::int64_t>(x1I, static_cast<std::int64_t>(x0 + 1u), static_cast<std::int64_t>(renderExtent.width)));
    const std::uint32_t y1 = static_cast<std::uint32_t>(
        std::clamp<std::int64_t>(y1I, static_cast<std::int64_t>(y0 + 1u), static_cast<std::int64_t>(renderExtent.height)));
    return SceneViewportRect{x0, y0, x1 - x0, y1 - y0};
}

VkExtent2D Viewer::resolveSubRectRenderExtent(SceneViewportRect swapRect, VkExtent2D swapExtent,
                                              VkExtent2D requestedRenderExtent) noexcept {
    if (swapExtent.width == 0u || swapExtent.height == 0u) return swapExtent;
    const SceneViewportRect dst = resolveSceneViewportRect(swapRect, swapExtent);
    const bool subRectActive =
        (dst.x > 0u || dst.y > 0u || dst.width < swapExtent.width || dst.height < swapExtent.height);
    if (!subRectActive) {
        if (requestedRenderExtent.width == 0u || requestedRenderExtent.height == 0u) {
            return swapExtent;
        }
        const std::uint32_t w = std::clamp(requestedRenderExtent.width, std::min(320u, swapExtent.width), swapExtent.width);
        const std::uint32_t h = std::clamp(requestedRenderExtent.height, std::min(180u, swapExtent.height), swapExtent.height);
        return VkExtent2D{w, h};
    }
    if (requestedRenderExtent.width == 0u || requestedRenderExtent.height == 0u ||
        (requestedRenderExtent.width >= swapExtent.width && requestedRenderExtent.height >= swapExtent.height)) {
        return VkExtent2D{dst.width, dst.height};
    }
    const std::uint32_t reqW = std::min(requestedRenderExtent.width, swapExtent.width);
    const std::uint32_t reqH = std::min(requestedRenderExtent.height, swapExtent.height);
    const double scaleX = static_cast<double>(reqW) / static_cast<double>(swapExtent.width);
    const double scaleY = static_cast<double>(reqH) / static_cast<double>(swapExtent.height);
    const std::int64_t rwI = std::llround(static_cast<double>(dst.width) * scaleX);
    const std::int64_t rhI = std::llround(static_cast<double>(dst.height) * scaleY);
    const std::uint32_t minW = std::min(64u, dst.width);
    const std::uint32_t minH = std::min(64u, dst.height);
    const std::uint32_t rw = static_cast<std::uint32_t>(
        std::clamp<std::int64_t>(rwI, static_cast<std::int64_t>(minW), static_cast<std::int64_t>(dst.width)));
    const std::uint32_t rh = static_cast<std::uint32_t>(
        std::clamp<std::int64_t>(rhI, static_cast<std::int64_t>(minH), static_cast<std::int64_t>(dst.height)));
    return VkExtent2D{rw, rh};
}

bool Viewer::updateProjectionAspectRatio(vsg::ProjectionMatrix* projection,
                                         std::uint32_t width, std::uint32_t height) noexcept {
    if (!projection || width == 0u || height == 0u) return false;
    const double aspect = static_cast<double>(width) / static_cast<double>(height);
    if (!(aspect > 0.0) || !std::isfinite(aspect)) return false;
    if (auto* ep = dynamic_cast<vsg::EllipsoidPerspective*>(projection)) {
        ep->aspectRatio = aspect;
        return true;
    }
    if (auto* p = dynamic_cast<vsg::Perspective*>(projection)) {
        p->aspectRatio = aspect;
        return true;
    }
    if (auto* rp = dynamic_cast<vsg::RelativeProjection*>(projection)) {
        return updateProjectionAspectRatio(rp->projectionMatrix.get(), width, height);
    }
    return false;
}

void Viewer::applySceneViewport(VkExtent2D swapExtent) noexcept {
    if (swapExtent.width == 0u || swapExtent.height == 0u) return;
    activeSceneViewportRect_ = resolveSceneViewportRect(requestedSceneViewportRect_, swapExtent);
    const bool subRectActive =
        (activeSceneViewportRect_.x > 0u || activeSceneViewportRect_.y > 0u ||
         activeSceneViewportRect_.width < swapExtent.width || activeSceneViewportRect_.height < swapExtent.height);
    if (subRectActive && blitSupported_ && overGraph_) {
        activeRenderExtent_ = resolveSubRectRenderExtent(activeSceneViewportRect_, swapExtent, requestedRenderExtent_);
    } else {
        activeRenderExtent_ = resolveActiveRenderExtent(swapExtent);
    }
    activeRenderExtent_.width = std::clamp(activeRenderExtent_.width, 1u, swapExtent.width);
    activeRenderExtent_.height = std::clamp(activeRenderExtent_.height, 1u, swapExtent.height);
    if (sceneCopy_ && sceneCopy_->extent.width > 0u && sceneCopy_->extent.height > 0u) {
        activeRenderExtent_.width = std::min(activeRenderExtent_.width, sceneCopy_->extent.width);
        activeRenderExtent_.height = std::min(activeRenderExtent_.height, sceneCopy_->extent.height);
    }

    // All 3-D render passes render strictly from origin (0, 0) across [0 .. activeRenderExtent_] so every
    // screen-space shader (clouds, ocean, flow, vapour, particles, tactical/engineering overlays) matches
    // gl_FragCoord.xy pixel-for-pixel. UpscaleSceneToSwapchain then blits to activeSceneViewportRect_.
    activeRenderViewportRect_ = SceneViewportRect{0u, 0u, activeRenderExtent_.width, activeRenderExtent_.height};

    if (camera_ && camera_->viewportState) {
        camera_->viewportState->set(0, 0, activeRenderExtent_.width, activeRenderExtent_.height);
    }
    if (camera_ && camera_->projectionMatrix) {
        updateProjectionAspectRatio(camera_->projectionMatrix.get(), activeRenderExtent_.width, activeRenderExtent_.height);
    }
    if (prepassCamera_ && prepassCamera_->viewportState && prepassExtent_.width > 0u && prepassExtent_.height > 0u) {
        // Keep prepass at full prepassExtent_ from origin (0, 0): shaders sample prepassDepth_ via
        // ivec2((gl_FragCoord.xy / renderExtent) * vec2(textureSize(prepassDepth, 0))), and prepassCamera_
        // shares camera_->projectionMatrix (activeRenderExtent_ aspect), keeping depth occlusion pixel-exact.
        prepassCamera_->viewportState->set(0, 0, prepassExtent_.width, prepassExtent_.height);
    }
    if (renderGraph_) {
        renderGraph_->renderArea = VkRect2D{VkOffset2D{0, 0}, activeRenderExtent_};
    }
    if (overGraph_) {
        overGraph_->renderArea = VkRect2D{VkOffset2D{0, 0}, activeRenderExtent_};
    }
}

void Viewer::setRenderExtent(VkExtent2D extent) noexcept {
    requestedRenderExtent_ = extent;
    if (window_) {
        applySceneViewport(window_->extent2D());
    }
}

VkExtent2D Viewer::renderExtent() const noexcept {
    if (activeRenderExtent_.width > 0u && activeRenderExtent_.height > 0u) return activeRenderExtent_;
    return window_ ? window_->extent2D() : VkExtent2D{0u, 0u};
}

void Viewer::setSceneViewportRect(std::uint32_t x, std::uint32_t y, std::uint32_t width, std::uint32_t height) noexcept {
    requestedSceneViewportRect_ = SceneViewportRect{x, y, width, height};
    if (window_) {
        applySceneViewport(window_->extent2D());
    }
}

SceneViewportRect Viewer::sceneViewportRect() const noexcept {
    if (window_) {
        const VkExtent2D swapExtent = window_->extent2D();
        if (swapExtent.width > 0u && swapExtent.height > 0u) {
            return resolveSceneViewportRect(requestedSceneViewportRect_, swapExtent);
        }
    }
    return requestedSceneViewportRect_;
}

void Viewer::minimizeWindow() {
#ifdef _WIN32
    auto* win32 = dynamic_cast<vsgWin32::Win32_Window*>(window_.get());
    if (!win32) return;
    HWND hwnd = *win32;
    if (!hwnd || !::IsWindow(hwnd)) return;
    ::ShowWindow(hwnd, SW_MINIMIZE);
#endif
}

void Viewer::toggleWindowedFullscreen() {
#ifdef _WIN32
    auto* win32 = dynamic_cast<vsgWin32::Win32_Window*>(window_.get());
    if (!win32) return;
    HWND hwnd = *win32;
    if (!hwnd || !::IsWindow(hwnd)) return;

    if (viewer_) viewer_->deviceWaitIdle();

    HMONITOR mon = ::MonitorFromWindow(hwnd, MONITOR_DEFAULTTONEAREST);
    MONITORINFO mi{};
    mi.cbSize = sizeof(MONITORINFO);
    RECT monRect{0, 0, 1920, 1080};
    RECT workRect{0, 0, 1920, 1080};
    if (mon && ::GetMonitorInfoW(mon, &mi)) {
        monRect = mi.rcMonitor;
        workRect = mi.rcWork;
    }

    if (isFullscreen_) {
        // Switch borderless fullscreen -> resizable dark-chrome windowed mode centered on work area.
        const int workW = std::max(640, static_cast<int>(workRect.right - workRect.left));
        const int workH = std::max(480, static_cast<int>(workRect.bottom - workRect.top));
        if (!hasSavedWindowRect_) {
            savedWinWidth_ = std::clamp((workW * 82) / 100, std::min(1280, workW), workW);
            savedWinHeight_ = std::clamp((workH * 82) / 100, std::min(720, workH), workH);
            savedWinLeft_ = static_cast<int>(workRect.left) + (workW - savedWinWidth_) / 2;
            savedWinTop_ = static_cast<int>(workRect.top) + (workH - savedWinHeight_) / 2;
            hasSavedWindowRect_ = true;
        }

        // Match Windows 11 title bar & border seamlessly to the dark obsidian studio header (zero link dependency).
        if (HMODULE dwm = ::LoadLibraryW(L"dwmapi.dll")) {
            using DwmSetAttrFn = HRESULT(WINAPI*)(HWND, DWORD, LPCVOID, DWORD);
            void* rawSym = reinterpret_cast<void*>(::GetProcAddress(dwm, "DwmSetWindowAttribute"));
            if (rawSym) {
                auto fn = reinterpret_cast<DwmSetAttrFn>(rawSym);
                const BOOL dark = TRUE;
                constexpr DWORD kDwmwaUseImmersiveDarkMode = 20u;
                constexpr DWORD kDwmwaBorderColor = 34u;
                constexpr DWORD kDwmwaCaptionColor = 35u;
                constexpr DWORD kDwmwaTextColor = 36u;
                const COLORREF captionRgb = RGB(14, 20, 30);
                const COLORREF textRgb = RGB(214, 226, 240);
                const COLORREF borderRgb = RGB(64, 90, 122);
                fn(hwnd, kDwmwaUseImmersiveDarkMode, &dark, sizeof(dark));
                fn(hwnd, kDwmwaCaptionColor, &captionRgb, sizeof(captionRgb));
                fn(hwnd, kDwmwaTextColor, &textRgb, sizeof(textRgb));
                fn(hwnd, kDwmwaBorderColor, &borderRgb, sizeof(borderRgb));
            }
            ::FreeLibrary(dwm);
        }

        const LONG_PTR style = static_cast<LONG_PTR>(WS_OVERLAPPEDWINDOW | WS_VISIBLE);
        ::SetWindowLongPtrW(hwnd, GWL_STYLE, style);
        ::SetWindowPos(hwnd, HWND_NOTOPMOST, savedWinLeft_, savedWinTop_, savedWinWidth_, savedWinHeight_,
                       SWP_FRAMECHANGED | SWP_NOOWNERZORDER | SWP_SHOWWINDOW);
        applyWin32WindowIcon(window_, /*recreateTaskbarButton=*/false);
        if (window_->traits()) window_->traits()->fullscreen = false;
        isFullscreen_ = false;
    } else {
        // Remember current windowed bounds and restore primary-monitor borderless fullscreen.
        if (::IsZoomed(hwnd)) ::ShowWindow(hwnd, SW_RESTORE);
        RECT cur{};
        if (::GetWindowRect(hwnd, &cur) && (cur.right - cur.left) >= 320 && (cur.bottom - cur.top) >= 200) {
            savedWinLeft_ = static_cast<int>(cur.left);
            savedWinTop_ = static_cast<int>(cur.top);
            savedWinWidth_ = static_cast<int>(cur.right - cur.left);
            savedWinHeight_ = static_cast<int>(cur.bottom - cur.top);
            hasSavedWindowRect_ = true;
        }
        const LONG_PTR style = static_cast<LONG_PTR>(WS_POPUP | WS_VISIBLE);
        ::SetWindowLongPtrW(hwnd, GWL_STYLE, style);
        ::SetWindowPos(hwnd, HWND_TOP, static_cast<int>(monRect.left), static_cast<int>(monRect.top),
                       static_cast<int>(monRect.right - monRect.left),
                       static_cast<int>(monRect.bottom - monRect.top),
                       SWP_FRAMECHANGED | SWP_NOOWNERZORDER | SWP_SHOWWINDOW);
        if (window_->traits()) window_->traits()->fullscreen = true;
        isFullscreen_ = true;
    }

    window_->resize();
    if (viewer_) viewer_->deviceWaitIdle();
#endif
}

void Viewer::selectOverFramebuffer() {
    if (!window_ || !window_->visible()) return;
    const VkExtent2D extent2D = window_->extent2D();
    if (extent2D.width == 0u || extent2D.height == 0u) return;

    applySceneViewport(extent2D);

    if (renderGraph_) {
        // Render 3-D world from origin (0, 0) across [0 .. activeRenderExtent_]; UpscaleSceneToSwapchain
        // clears the full swapchain to obsidian (#0b0f17) and blits into activeSceneViewportRect_.
        renderGraph_->renderArea = VkRect2D{VkOffset2D{0, 0}, activeRenderExtent_};
        renderGraph_->previous_extent = extent2D;
    }
    if (ImGui::GetCurrentContext()) {
        // UI always renders at full swapchain / Win32 client pixel extent regardless of 3-D renderRes or sub-rect.
        auto& io = ImGui::GetIO();
        io.DisplaySize = ImVec2(static_cast<float>(extent2D.width), static_cast<float>(extent2D.height));
        io.DisplayFramebufferScale = ImVec2(1.0f, 1.0f);
        if (!loggedDisplayMetrics_) {
            loggedDisplayMetrics_ = true;
            std::uint32_t clientW = extent2D.width;
            std::uint32_t clientH = extent2D.height;
            unsigned dpi = 96u;
#ifdef _WIN32
            if (auto* win32 = dynamic_cast<vsgWin32::Win32_Window*>(window_.get())) {
                HWND hwnd = *win32;
                RECT cr{};
                if (hwnd && ::IsWindow(hwnd) && ::GetClientRect(hwnd, &cr)) {
                    clientW = static_cast<std::uint32_t>(std::max<LONG>(0, cr.right - cr.left));
                    clientH = static_cast<std::uint32_t>(std::max<LONG>(0, cr.bottom - cr.top));
                }
                if (HMODULE user32 = ::GetModuleHandleW(L"user32.dll")) {
                    using GetDpiForWindowFn = UINT(WINAPI*)(HWND);
                    if (auto fn = reinterpret_cast<GetDpiForWindowFn>(
                            reinterpret_cast<void*>(::GetProcAddress(user32, "GetDpiForWindow")))) {
                        if (hwnd) dpi = static_cast<unsigned>(fn(hwnd));
                    }
                }
            }
#endif
            LOG_INFO("render") << "Display/DPI audit: winExt=" << extent2D.width << "x" << extent2D.height
                               << ", io.DisplaySize=" << static_cast<int>(io.DisplaySize.x) << "x"
                               << static_cast<int>(io.DisplaySize.y)
                               << ", fbScale=" << io.DisplayFramebufferScale.x << "x" << io.DisplayFramebufferScale.y
                               << ", clientRect=" << clientW << "x" << clientH
                               << ", dpi=" << dpi << " (" << (dpi * 100u / 96u) << "%)";
        }
    }

    if (!overGraph_ && !uiGraph_) return;
    const std::size_t frames = window_->numFrames();
    // (held, not just their addresses: a swapchain made anew could put its views where the old ones were)
    std::vector<vsg::ref_ptr<vsg::ImageView>> views;
    for (std::size_t i = 0; i < frames; ++i) views.push_back(window_->imageView(i));
    auto depth = window_->getDepthImageView();
    views.push_back(depth);
    if (views != overViews_ || extent2D.width != overExtent_.width || extent2D.height != overExtent_.height) {
        // (made anew with the swapchain: at the start and when the window is resized)
        if (overExtent_.width > 0u && overExtent_.height > 0u && camera_ && camera_->projectionMatrix &&
            (extent2D.width != overExtent_.width || extent2D.height != overExtent_.height)) {
            if (!updateProjectionAspectRatio(camera_->projectionMatrix.get(),
                                             activeRenderViewportRect_.width, activeRenderViewportRect_.height)) {
                camera_->projectionMatrix->changeExtent(overExtent_, extent2D);
            }
        }
        overExtent_ = extent2D;
        overFramebuffers_.clear();
        uiFramebuffers_.clear();
        for (std::size_t i = 0; i < frames; ++i) {
            if (overGraph_) {
                overFramebuffers_.push_back(
                    vsg::Framebuffer::create(overPass(), vsg::ImageViews{window_->imageView(i), depth}, extent2D.width, extent2D.height, 1));
            }
            if (uiGraph_) {
                uiFramebuffers_.push_back(
                    vsg::Framebuffer::create(uiPass(), vsg::ImageViews{window_->imageView(i)}, extent2D.width, extent2D.height, 1));
            }
        }
        overViews_ = views;
    }
    const std::size_t index = window_->imageIndex();
    if (overGraph_) {
        if (index < overFramebuffers_.size()) overGraph_->framebuffer = overFramebuffers_[index];
        overGraph_->renderArea = VkRect2D{VkOffset2D{0, 0}, activeRenderExtent_};
    }
    if (uiGraph_) {
        if (index < uiFramebuffers_.size()) uiGraph_->framebuffer = uiFramebuffers_[index];
        uiGraph_->renderArea = VkRect2D{VkOffset2D{0, 0}, extent2D};
    }
}

bool Viewer::setScene(vsg::ref_ptr<vsg::Node> scene, vsg::ref_ptr<vsg::EllipsoidModel> ellipsoid,
                      vsg::ref_ptr<vsg::Node> imguiOverlay, vsg::ref_ptr<vsg::Node> beforePass,
                      vsg::ref_ptr<vsg::Node> overScene, vsg::ref_ptr<vsg::Node> betweenPass) {
    if (!viewer_ || !window_) return false;

    root_ = vsg::Group::create();
    root_->addChild(scene);

    // Initial camera: a few hundred km above the scene's centre, looking down.
    lookAt_ = vsg::LookAt::create(vsg::dvec3(0.0, -3.0e7, 0.0), vsg::dvec3(0.0, 0.0, 0.0), vsg::dvec3(0.0, 0.0, 1.0));
    const double aspect = static_cast<double>(window_->extent2D().width) / static_cast<double>(window_->extent2D().height);
    vsg::ref_ptr<vsg::ProjectionMatrix> projection;
    if (ellipsoid) {
        // Far = distance to the horizon (+ mountains) from the eye's height above
        // the ellipsoid; near = far * ratio. VSG renders reverse depth into a
        // 32-bit float buffer, where the depth's precision is relative to the
        // distance whatever the ratio, so the ratio can be tiny: at 1e-5 the
        // near plane sat 3-4 km in front of a 10 km-high eye and clipped the
        // nearby terrain into flat grey slabs, and 1e-6 (0.36 m near the
        // ground) cut into a 9 cm quadrotor followed from 11 cm. 1e-8 keeps
        // it at millimetres near the ground and under 1 cm at 10 km.
        projection = vsg::EllipsoidPerspective::create(lookAt_, ellipsoid, settings_.fieldOfViewDeg, aspect, 1.0e-8, 9000.0);
    } else {
        projection = vsg::Perspective::create(settings_.fieldOfViewDeg, aspect, 1.0, 1.0e6);
    }
    camera_ = vsg::Camera::create(projection, lookAt_, vsg::ViewportState::create(window_->extent2D()));

    const VkFormat swapFmt = window_->surfaceFormat().format;
    const bool isSrgbSwapchain = (swapFmt == VK_FORMAT_B8G8R8A8_SRGB || swapFmt == VK_FORMAT_R8G8B8A8_SRGB ||
                                  swapFmt == VK_FORMAT_A8B8G8R8_SRGB_PACK32);
    // Clear the full render target behind docks to studio dark obsidian (#0a0e15).
    window_->clearColor() = isSrgbSwapchain
        ? vsg::vec4(0.003035f, 0.004391f, 0.007499f, 1.0f)
        : vsg::vec4(10.0f / 255.0f, 14.0f / 255.0f, 21.0f / 255.0f, 1.0f);

    auto commandGraph = vsg::CommandGraph::create(window_);
    renderGraph_ = vsg::RenderGraph::create(window_);
    renderGraph_->previous_extent = window_->extent2D();
    if (prepassScene_ && prepassDepth_) commandGraph->addChild(depthPrepass(projection));
    if (beforePass) commandGraph->addChild(beforePass); // (compute work the scene draws from)
    commandGraph->addChild(renderGraph_);

    auto view = vsg::View::create(camera_, root_);
    // Tight 4 km directional shadow frustum: delivers 5x sharper aircraft/runway/carrier self-shadows
    // while preventing distant Earth tiles (> 4 km, e.g. 20.5 km strato) from bloating preRender shadow maps
    // (cloud shadows up to 100 km are handled separately by Clouds Beer Shadow Maps).
    view->viewDependentState->maxShadowDistance = 4000.0;
    view->viewDependentState->lambda = 0.88;
    if (settings_.headlight) view->addChild(vsg::createHeadlight());
    renderGraph_->addChild(view);

    // Probe hardware linear-blit & transfer-dst capability for dynamic 3-D render resolution scaling.
    {
        auto physical = window_->getOrCreatePhysicalDevice();
        VkFormatProperties fp{};
        vkGetPhysicalDeviceFormatProperties(*physical, window_->surfaceFormat().format, &fp);
        constexpr VkFormatFeatureFlags kBlitFeatures =
            VK_FORMAT_FEATURE_BLIT_SRC_BIT | VK_FORMAT_FEATURE_BLIT_DST_BIT | VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT;
        VkSurfaceCapabilitiesKHR caps{};
        vkGetPhysicalDeviceSurfaceCapabilitiesKHR(*physical, *(window_->getSurface()), &caps);
        constexpr VkImageUsageFlags kSwapTransfer = VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        blitSupported_ = ((fp.optimalTilingFeatures & kBlitFeatures) == kBlitFeatures) &&
                         ((caps.supportedUsageFlags & kSwapTransfer) == kSwapTransfer);
    }

    if (overScene) {
        // the scene's colour copied (and optional resolved depth + betweenPass compute), then the 3-D over-scene pass,
        // optional hardware linear upscale to full swapchain extent, and finally the crisp native-res ImGui pass.
        sceneColour();
        commandGraph->addChild(CopySceneColour::create(window_, sceneCopy_, &sceneCopied_, &activeRenderExtent_));
        if (sceneDepthCopy_) commandGraph->addChild(CopySceneDepth::create(window_, sceneDepthCopy_, &sceneDepthCopied_, &activeRenderExtent_));
        if (betweenPass) commandGraph->addChild(betweenPass);
        overGraph_ = vsg::RenderGraph::create();
        overGraph_->renderPass = overPass();
        if (imguiOverlay) {
            uiGraph_ = vsg::RenderGraph::create();
            uiGraph_->renderPass = uiPass();
        }
        window_->getOrCreateSwapchain(); // (its images now: the compile below makes the pass's pipelines for its framebuffers)
        selectOverFramebuffer();
        overGraph_->addChild(vsg::View::create(camera_, overScene));
        commandGraph->addChild(overGraph_);
        commandGraph->addChild(UpscaleSceneToSwapchain::create(window_, sceneCopy_, &activeRenderExtent_,
                                                               &activeSceneViewportRect_, &blitSupported_,
                                                               imguiOverlay != nullptr, isSrgbSwapchain));
        if (uiGraph_) {
            uiGraph_->addChild(imguiOverlay);
            commandGraph->addChild(uiGraph_);
        }
    } else if (imguiOverlay) {
        applySceneViewport(window_->extent2D());
        renderGraph_->addChild(imguiOverlay); // same render pass, drawn last
    } else {
        applySceneViewport(window_->extent2D());
    }

    viewer_->assignRecordAndSubmitTaskAndPresentation({commandGraph});
    auto closeHandler = vsg::CloseHandler::create(viewer_);
    // Disable VSG's unconditional Escape-to-quit so Escape cleanly closes ImGui modals/find bars
    // (window close button, Alt+F4, and Shift+Esc in KeyHandler still quit cleanly).
    closeHandler->closeKey = vsg::KEY_Undefined;
    viewer_->addEventHandler(closeHandler);

    auto hints = vsg::ResourceHints::create();
    // Pre-size TransferTask staging buffer (dynamic trails/UI/uniforms) and offload static
    // DatabasePager Earth tile transfers + mipmap blits onto the pager background threads so
    // the main render loop never stalls on staging reallocation or tile-upload fence waits.
    hints->minimumStagingBufferSize = 64ull * 1024ull * 1024ull;
    hints->numDatabasePagerReadThreads = 2u;
    hints->dataTransferHint = vsg::COMPILE_TRAVERSAL_USE_TRANSFER_TASK;
    if (memoryBudgetSupported_) {
        // VK_EXT_memory_budget heapBudget already excludes OS/WDDM reservation; 0.90 keeps Earth
        // tile streaming comfortably within budget without falsely starving 4K 4xMSAA + Flow on 8 GB GPUs.
        hints->allocatedMemoryLimit = 0.90;
    }

    // Scale DatabasePager high-res PagedLOD cache cap to actual GPU DEVICE_LOCAL VRAM so
    // 8 GB GPUs (e.g. RTX 4060) never accumulate VSG's default 1500 PagedLODs (~3.4 GB VRAM)
    // and thrash over WDDM PCIe shared memory during long flights, and install PacedDatabasePager
    // BEFORE viewer_->compile() so VSG wires its CompileManager & ResourceScavenger directly to it.
    double vramGiB = 0.0;
    std::uint32_t maxPagedLods = 220u;
    TilePacingBudget pacingBudget{};
    // Merge at most 1 high-res Earth tile per frame (still 120-160 tiles/sec at native 4K refresh)
    // to prevent multi-tile Vulkan staging/compilation hitches during rapid zooms or turns.
    pacingBudget.maxMergesPerFrame = 1u;
    pacingBudget.maxUploadBytesPerFrame = 1536ull * 1024ull;
    {
        auto physical = window_->getOrCreatePhysicalDevice();
        VkPhysicalDeviceMemoryProperties memProps{};
        vkGetPhysicalDeviceMemoryProperties(*physical, &memProps);
        VkDeviceSize deviceLocalBytes = 0;
        for (std::uint32_t hi = 0; hi < memProps.memoryHeapCount; ++hi) {
            if ((memProps.memoryHeaps[hi].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) != 0u) {
                deviceLocalBytes = std::max(deviceLocalBytes, memProps.memoryHeaps[hi].size);
            }
        }
        vramGiB = static_cast<double>(deviceLocalBytes) / (1024.0 * 1024.0 * 1024.0);
        maxPagedLods = (vramGiB <= 8.5) ? 220u : ((vramGiB <= 12.5) ? 420u : 720u);
        auto pacedPager = PacedDatabasePager::create(pacingBudget);
        pacedPager->targetMaxNumPagedLODWithHighResSubgraphs = maxPagedLods;
        for (auto& task : viewer_->recordAndSubmitTasks) {
            if (task) task->databasePager = pacedPager;
        }
    }

    const auto result = viewer_->compile(hints);
    if (!result) {
        LOG_ERROR("render") << "vsg::Viewer::compile failed";
        return false;
    }

    {
        for (auto& task : viewer_->recordAndSubmitTasks) {
            if (task && task->databasePager) {
                task->databasePager->targetMaxNumPagedLODWithHighResSubgraphs = maxPagedLods;
            }
            if (task && task->transferTask) {
                task->transferTask->minimumStagingBufferSize = 64ull * 1024ull * 1024ull;
            }
        }
        LOG_INFO("render") << "Earth pager configured (paced): vram=" << static_cast<int>(vramGiB * 1024.0 + 0.5)
                           << " MiB, maxPagedLODs=" << maxPagedLods
                           << ", maxMergesPerFrame=" << pacingBudget.maxMergesPerFrame
                           << ", maxUploadKiB=" << (pacingBudget.maxUploadBytesPerFrame / 1024ull)
                           << ", maxEvictPerFrame=" << pacingBudget.maxEvictionsPerFrame
                           << ", readThreads=" << hints->numDatabasePagerReadThreads
                           << ", stagingMiB=64, memBudget=" << (memoryBudgetSupported_ ? "0.90" : "off");
    }
    lastFrame_ = vsg::clock::now();
    lastPoolPrune_ = lastFrame_;
    lastDeletedPagedLods_ = 0;
    return true;
}

void Viewer::setDepthPrepass(vsg::ref_ptr<vsg::Node> subgraph) {
    prepassScene_ = std::move(subgraph);
    if (!prepassScene_ || !window_ || prepassDepth_) return;
    // its own framebuffer's images (a later resize leaves them as they are: read where the window's pixels fall, it is
    // only coarser or finer), a colour attachment the pipelines draw into and nothing reads, and the depth kept for the
    // effects to read - as big as the screen, not the window as it starts (maximised later, it would be read coarser
    // than drawn)
    auto device = window_->getOrCreateDevice();
    VkExtent2D extent = window_->extent2D();
    unsigned sw = 0, sh = 0;
    platform::screenSize(sw, sh);
    extent.width = std::max(extent.width, sw);
    extent.height = std::max(extent.height, sh);
    const auto image = [&](VkFormat format, VkImageUsageFlags usage, VkImageAspectFlags aspect) {
        auto i = vsg::Image::create();
        i->imageType = VK_IMAGE_TYPE_2D;
        i->format = format;
        i->extent = VkExtent3D{extent.width, extent.height, 1};
        i->mipLevels = 1;
        i->arrayLayers = 1;
        i->samples = VK_SAMPLE_COUNT_1_BIT;
        i->tiling = VK_IMAGE_TILING_OPTIMAL;
        i->usage = usage;
        return vsg::createImageView(device, i, aspect);
    };
    prepassColourView_ = image(VK_FORMAT_R8G8B8A8_UNORM, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT, VK_IMAGE_ASPECT_COLOR_BIT);
    prepassDepthView_ = image(VK_FORMAT_D32_SFLOAT, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, VK_IMAGE_ASPECT_DEPTH_BIT);
    prepassExtent_ = extent;
    auto sampler = vsg::Sampler::create();
    sampler->minFilter = sampler->magFilter = VK_FILTER_NEAREST;
    sampler->addressModeU = sampler->addressModeV = sampler->addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler->maxLod = 0.0f;
    prepassDepth_ = vsg::ImageInfo::create(sampler, prepassDepthView_, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL);
}

vsg::ref_ptr<vsg::Node> Viewer::depthPrepass(vsg::ref_ptr<vsg::ProjectionMatrix> projection) {
    // the pass drawing into the images setDepthPrepass made
    auto device = window_->getOrCreateDevice();
    const VkExtent2D extent = prepassExtent_;
    auto colour = prepassColourView_, depth = prepassDepthView_;

    const vsg::AttachmentDescription colourAttachment{0, VK_FORMAT_R8G8B8A8_UNORM, VK_SAMPLE_COUNT_1_BIT, VK_ATTACHMENT_LOAD_OP_DONT_CARE,
                                                      VK_ATTACHMENT_STORE_OP_DONT_CARE, VK_ATTACHMENT_LOAD_OP_DONT_CARE,
                                                      VK_ATTACHMENT_STORE_OP_DONT_CARE, VK_IMAGE_LAYOUT_UNDEFINED,
                                                      VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    const vsg::AttachmentDescription depthAttachment{0, VK_FORMAT_D32_SFLOAT, VK_SAMPLE_COUNT_1_BIT, VK_ATTACHMENT_LOAD_OP_CLEAR,
                                                     VK_ATTACHMENT_STORE_OP_STORE, VK_ATTACHMENT_LOAD_OP_DONT_CARE,
                                                     VK_ATTACHMENT_STORE_OP_DONT_CARE, VK_IMAGE_LAYOUT_UNDEFINED,
                                                     VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL};
    vsg::SubpassDescription subpass;
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachments.push_back(vsg::AttachmentReference{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, 0});
    subpass.depthStencilAttachments.push_back(vsg::AttachmentReference{1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL, 0});
    // the last frame's readers done before it is cleared; the depth written before this frame's read it
    const vsg::SubpassDependency in{VK_SUBPASS_EXTERNAL, 0, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                                    VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT,
                                    VK_ACCESS_SHADER_READ_BIT, VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT, 0, 0};
    const vsg::SubpassDependency out{0, VK_SUBPASS_EXTERNAL, VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                                     VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT, 0, 0};
    auto renderPass = vsg::RenderPass::create(device, vsg::RenderPass::Attachments{colourAttachment, depthAttachment},
                                              vsg::RenderPass::Subpasses{subpass}, vsg::RenderPass::Dependencies{in, out});
    auto graph = vsg::RenderGraph::create();
    graph->framebuffer = vsg::Framebuffer::create(renderPass, vsg::ImageViews{colour, depth}, extent.width, extent.height, 1);
    graph->renderArea = VkRect2D{{0, 0}, extent};
    VkClearValue clearColour{}, clearDepth{};
    clearDepth.depthStencil = {0.0f, 0}; // reverse depth: nothing nearer than the far plane
    graph->clearValues = {clearColour, clearDepth};
    prepassGraph_ = graph;
    prepassCamera_ = vsg::Camera::create(projection, lookAt_, vsg::ViewportState::create(extent));
    auto view = vsg::View::create(prepassCamera_, prepassScene_);
    view->mask = vsg::MASK_ALL & ~kNotInPrepass;
    graph->addChild(view);

    prepassSwitch_ = vsg::Switch::create();
    prepassSwitch_->addChild(true, graph); // (on while the viewer compiles: views switched off are not compiled for)
    return prepassSwitch_;
}

bool Viewer::compile(vsg::ref_ptr<vsg::Object> object) {
    if (!viewer_ || !viewer_->compileManager || !object) return false;
    auto result = viewer_->compileManager->compile(object);
    if (result) {
        vsg::updateViewer(*viewer_, result);
        return true;
    }
    // Critical foreground asset compiles (aircraft/missile GLBs, tire shaders, deformed airframes, UI)
    // must not be starved by the softer Earth-tile streaming budget on 8 GB GPUs. Reclaim empty pools
    // and retry once with an elevated headroom ceiling before reporting failure.
    if (result.result == VK_ERROR_OUT_OF_DEVICE_MEMORY && window_) {
        if (auto dev = window_->getDevice()) {
            if (auto pools = dev->deviceMemoryBufferPools.ref_ptr()) {
                pools->releaseUnusedPools();
                const double prevLimit = pools->allocatedMemoryLimit;
                if (prevLimit < 0.98) {
                    pools->allocatedMemoryLimit = 0.98;
                    result = viewer_->compileManager->compile(object);
                    pools->allocatedMemoryLimit = prevLimit;
                    if (result) {
                        vsg::updateViewer(*viewer_, result);
                        return true;
                    }
                }
            }
        }
    }
    LOG_WARN("render") << "vsg::CompileManager::compile failed: result=" << result.result
                       << (result.message.empty() ? "" : (" (" + result.message + ")"));
    return false;
}

void Viewer::addEventHandler(vsg::ref_ptr<vsg::Visitor> handler) {
    if (viewer_) viewer_->addEventHandler(handler);
}

bool Viewer::frame() {
    if (!viewer_) return false;
    using seconds = std::chrono::duration<double>;
    auto t0 = vsg::clock::now();
    timing_.app = frameEnd_.time_since_epoch().count() ? seconds(t0 - frameEnd_).count() : 0.0;

    if (!viewer_->advanceToNextFrame()) return false;
    if (!window_ || !window_->visible() || window_->extent2D().width == 0u || window_->extent2D().height == 0u) {
        viewer_->handleEvents();
        std::this_thread::sleep_for(std::chrono::milliseconds(16));
        return true;
    }
    selectOverFramebuffer(); // (the image this frame draws into, now known)
    auto t1 = vsg::clock::now();
    timing_.advance = seconds(t1 - t0).count();

    viewer_->handleEvents();
    auto t2 = vsg::clock::now();
    timing_.events = seconds(t2 - t1).count();
    viewer_->update();
    auto t3 = vsg::clock::now();
    timing_.update = seconds(t3 - t2).count();
    viewer_->recordAndSubmit();
    auto t4 = vsg::clock::now();
    timing_.record = seconds(t4 - t3).count();
    viewer_->present();
    auto t5 = vsg::clock::now();
    timing_.present = seconds(t5 - t4).count();

    // Optional frame cap (a bare sleep_for() would be rounded up to the 15.6 ms
    // scheduler period and turn "60 fps" into 40; see platform::sleepUntil).
    // Only meaningful with a non-blocking present mode: with FIFO the cap and
    // the vsync beat against each other.
    if (settings_.maxFps > 0.0) {
        const auto target = lastFrame_ + std::chrono::duration_cast<vsg::clock::duration>(seconds(1.0 / settings_.maxFps));
        platform::sleepUntil(target);
    }
    const auto t6 = vsg::clock::now();
    timing_.sleep = seconds(t6 - t5).count();
    frameEnd_ = t6;

    const auto now = t6;
    // Periodically return completely empty Vulkan device/buffer memory pools to the OS/driver
    // after DatabasePager evictions so multi-hour sessions never accumulate orphaned GPU/WDDM pools.
    if (window_ && std::chrono::duration<double>(now - lastPoolPrune_).count() >= 10.0) {
        lastPoolPrune_ = now;
        std::uint64_t deletedNow = 0;
        for (const auto& task : viewer_->recordAndSubmitTasks) {
            if (task && task->databasePager && task->databasePager->deleteQueue) {
                deletedNow += task->databasePager->deleteQueue->deletedCount.load(std::memory_order_relaxed);
            }
        }
        if (deletedNow != lastDeletedPagedLods_) {
            lastDeletedPagedLods_ = deletedNow;
            if (auto dev = window_->getDevice()) {
                if (auto pools = dev->deviceMemoryBufferPools.ref_ptr()) {
                    pools->releaseUnusedPools();
                }
            }
        }
    }
    frameSeconds_ = std::chrono::duration<double>(now - lastFrame_).count();
    lastFrame_ = now;
    fpsAccumulator_ += frameSeconds_;
    if (++fpsFrames_ >= 30) {
        fps_ = fpsAccumulator_ > 0.0 ? fpsFrames_ / fpsAccumulator_ : 0.0;
        fpsAccumulator_ = 0.0;
        fpsFrames_ = 0;
    }
    return true;
}

} // namespace fsim::render
