#pragma once

#include <vsg/all.h>

#include <cstdint>
#include <filesystem>
#include <mutex>
#include <string>
#include <vector>

namespace vsgImGui {
class RenderImGui;
}

namespace fsim::render {

/// Swapchain-pixel sub-rectangle for 3-D scene rendering (all zeros = full swapchain extent).
struct SceneViewportRect {
    std::uint32_t x = 0;
    std::uint32_t y = 0;
    std::uint32_t width = 0;
    std::uint32_t height = 0;

    bool operator==(const SceneViewportRect& rhs) const noexcept {
        return x == rhs.x && y == rhs.y && width == rhs.width && height == rhs.height;
    }
    bool operator!=(const SceneViewportRect& rhs) const noexcept { return !(*this == rhs); }
};

struct ViewerSettings {
    std::string title = "flightsim";
    std::uint32_t width = 1600;
    std::uint32_t height = 900;
    bool fullscreen = true; // On-screen views always use the primary display fullscreen.
    bool debugLayer = false;   ///< VK_LAYER_KHRONOS_validation
    VkSampleCountFlagBits samples = VK_SAMPLE_COUNT_4_BIT;
    double fieldOfViewDeg = 30.0;
    bool headlight = true;     ///< off when the scene brings its own lights (sun)
    double maxFps = 0.0;       ///< optional frame-rate cap (0 = none: vsync paces the loop, which already costs ~3% of a core)
    /// Where the map tiles are. Empty = the local map set beside the program
    /// (platform::mapsDir()).
    std::filesystem::path tileCacheDir;
};

/// One window, one vsg::Viewer, one camera, one command graph: scene first,
/// ImGui overlay last in the same render pass (design 8, ADR-4). Owns nothing
/// about what is drawn; `world` supplies the scene, `ui` the overlay.
class Viewer {
public:
    Viewer() = default;
    ~Viewer();
    Viewer(const Viewer&) = delete;
    Viewer& operator=(const Viewer&) = delete;

    /// Create the window and Vulkan device. Returns false (and logs) on failure.
    bool create(const ViewerSettings& settings);

    /// Build the command graph for `scene` (+ optional ImGui overlay node), add
    /// event handlers and compile everything. Call once after create().
    /// `beforePass` is recorded each frame before the render pass: compute work
    /// whose results the scene reads (it brings its own barriers).
    /// `overScene` is drawn in a second pass over the frame once the scene is
    /// drawn, with the scene's camera and its depth (resolved to one sample),
    /// the scene's colour copied into sceneColour() between them: what draws
    /// the scene behind it bent - the hot gas round the aircraft. The ImGui
    /// overlay is drawn there too, last.
    bool setScene(vsg::ref_ptr<vsg::Node> scene, vsg::ref_ptr<vsg::EllipsoidModel> ellipsoid,
                  vsg::ref_ptr<vsg::Node> imguiOverlay = {},
                  vsg::ref_ptr<vsg::Node> beforePass = {},
                  vsg::ref_ptr<vsg::Node> overScene = {},
                  vsg::ref_ptr<vsg::Node> betweenPass = {});
    /// The frame's colour as the scene left it, for `overScene` to read: the
    /// screen's size (the window's part used, from the top left), the
    /// swapchain's format, linear filtering; made on first call.
    vsg::ref_ptr<vsg::ImageInfo> sceneColour();
    /// Whether this frame copies the scene's colour (on by default): off, the
    /// copy keeps the last one made - for frames where nothing reads it.
    void setSceneCopied(bool on) { sceneCopied_ = on; }
    /// The resolved full-resolution scene depth (D32_SFLOAT, reverse Z) copied after the main render pass for
    /// `betweenPass` volumetric raymarching and `overScene` depth-aware bilateral upsampling; made on first call.
    vsg::ref_ptr<vsg::ImageInfo> sceneDepth();
    /// Whether this frame copies the resolved scene depth (off by default: 0 ms when no offscreen volumetric pass runs).
    void setSceneDepthCopied(bool on) { sceneDepthCopied_ = on; }
    /// Whether draws may be shaded at a coarser rate than their pixels (VK_KHR_fragment_shading_rate, the
    /// pipeline's own rate: what the contrails use at large window sizes); known once open() has made the window.
    bool coarseShading() const { return coarseShading_; }
    /// Whether VK_KHR_external_memory_win32 is enabled on the Vulkan device (B-61 Flow zero-copy GPU interop).
    bool externalMemoryWin32() const noexcept { return externalMemoryWin32_; }
    /// 16-byte Vulkan physical device UUID (for matching Flow's Vulkan device on multi-GPU systems), or nullptr if unavailable.
    const std::uint8_t* deviceUuid() const noexcept { return hasDeviceUuid_ ? deviceUuid_ : nullptr; }
    /// The render pass over the scene (one sample, nothing cleared): what is drawn there is made for it.
    vsg::ref_ptr<vsg::RenderPass> overPass();
    /// The final native-resolution colour-only pass for crisp ImGui overlays after optional 3-D scene upscaling.
    vsg::ref_ptr<vsg::RenderPass> uiPass();
    /// An ImGui overlay made for the native-resolution UI pass.
    vsg::ref_ptr<vsgImGui::RenderImGui> createImGui();
    /// Set dynamic internal 3-D render extent (clamped to swapchain extent; {0,0} or >= swapchain uses native fullscreen).
    void setRenderExtent(VkExtent2D extent) noexcept;
    /// Currently active 3-D render extent (equals swapchain extent at native 4K or when blitting is unavailable).
    VkExtent2D renderExtent() const noexcept;
    /// Restrict 3-D rendering (VkViewport, VkRect2D scissor, projection aspect, depth prepass, overPass) to a swapchain-pixel
    /// sub-rectangle. Passing {0, 0, 0, 0} (or zero width/height) resets to the full swapchain extent.
    void setSceneViewportRect(std::uint32_t x, std::uint32_t y, std::uint32_t width, std::uint32_t height) noexcept;
    /// Active 3-D scene viewport sub-rectangle in swapchain pixels (full swapchain when unset and window exists).
    SceneViewportRect sceneViewportRect() const noexcept;

    /// Pure resolution helpers (also unit-testable without a Vulkan window).
    static SceneViewportRect resolveSceneViewportRect(SceneViewportRect requested, VkExtent2D swapExtent) noexcept;
    static SceneViewportRect mapViewportToRenderExtent(SceneViewportRect swapRect, VkExtent2D swapExtent,
                                                       VkExtent2D renderExtent) noexcept;
    static VkExtent2D resolveSubRectRenderExtent(SceneViewportRect swapRect, VkExtent2D swapExtent,
                                                 VkExtent2D requestedRenderExtent) noexcept;
    static bool updateProjectionAspectRatio(vsg::ProjectionMatrix* projection,
                                            std::uint32_t width, std::uint32_t height) noexcept;

    /// Also draw `subgraph` (the vehicles) with the scene's camera before the
    /// frame's render pass, into a depth image of its own at the window's size
    /// - what an effect marching rays through the air round them reads to stop
    /// where they are solid. Call before setScene(): its depth image is made
    /// here (depthPrepass().first), its pass with the scene; the pass is drawn
    /// only while depthPrepass().second is on.
    void setDepthPrepass(vsg::ref_ptr<vsg::Node> subgraph);
    /// The traversal mask of what the pass leaves out (gas, not solid: the
    /// exhausts' ray-marched flames, which cost as much again drawn there):
    /// a child shown with only this bit is drawn by every other view.
    static constexpr vsg::Mask kNotInPrepass = vsg::Mask(1) << 62;
    /// That depth (reverse depth, 0 = nothing; in DEPTH_STENCIL_READ_ONLY
    /// layout) and the switch drawing it (on to begin with); null before
    /// setScene() or without setDepthPrepass().
    std::pair<vsg::ref_ptr<vsg::ImageInfo>, vsg::ref_ptr<vsg::Switch>> depthPrepass() const { return {prepassDepth_, prepassSwitch_}; }

    /// Compile a subgraph added to the scene after setScene() (a vehicle model
    /// loaded when a new type appears). Returns false when nothing was compiled.
    bool compile(vsg::ref_ptr<vsg::Object> object);

    /// Save the frame presented last as PNG (blocks until the GPU is idle).
    bool screenshot(const std::string& path);

    /// Add an event handler (key handler, trackball, ImGui event forwarder).
    /// ImGui's forwarder must be added before any other handler so it can
    /// consume events first (design 9.6).
    void addEventHandler(vsg::ref_ptr<vsg::Visitor> handler);

    /// Run one frame: events, update, record, submit, present. Returns false
    /// once the window has been closed.
    bool frame();

    bool active() const { return viewer_ && viewer_->active(); }
    void close() { if (viewer_) viewer_->close(); }
    /// Minimize the native OS window (no-op on unsupported platforms).
    void minimizeWindow();
    /// Toggle between primary-display borderless fullscreen and resizable windowed mode.
    void toggleWindowedFullscreen();
    /// Whether the native window is currently in fullscreen mode.
    bool isFullscreen() const noexcept { return isFullscreen_; }
    /// Native OS window handle (HWND on Windows, nullptr elsewhere).
    void* nativeWindowHandle() const noexcept;

    /// One OS drag-and-drop event delivered to the viewer window (WM_DROPFILES on Windows).
    struct DroppedFilesEvent {
        std::vector<std::filesystem::path> paths;
        int clientX = 0;
        int clientY = 0;
    };
    /// Drain all OS file/folder drop events received since the last poll.
    std::vector<DroppedFilesEvent> takeDroppedFileEvents();
    /// Internal hook invoked by the native window procedure on file drop.
    void enqueueDroppedFiles(DroppedFilesEvent event);

    /// Close the window, stop the tile pager taking new work, and pause long
    /// enough for a cache write already under way to finish. Call before
    /// leaving without unwinding the scene graph.
    void quiesce(double graceSeconds = 0.15);

    vsg::ref_ptr<vsg::Viewer> viewer() const { return viewer_; }
    vsg::ref_ptr<vsg::Window> window() const { return window_; }
    vsg::ref_ptr<vsg::Camera> camera() const { return camera_; }
    vsg::ref_ptr<vsg::LookAt> lookAt() const { return lookAt_; }
    vsg::ref_ptr<vsg::Options> options() const { return options_; }

    /// Last frame's wall-clock duration and rolling frames-per-second.
    double frameSeconds() const { return frameSeconds_; }
    double fps() const { return fps_; }

    /// Where the last frame's time went (seconds), for --stats and the debug panel.
    struct FrameTiming {
        double app = 0.0;      ///< caller's work between frames (poll, interpolate, labels)
        double advance = 0.0;  ///< advanceToNextFrame: waits for the previous frame's fences / swapchain image
        double events = 0.0;
        double update = 0.0;   ///< scene update (pager merges, animations)
        double record = 0.0;   ///< command recording + submit
        double present = 0.0;
        double sleep = 0.0;    ///< frame cap
    };
    const FrameTiming& timing() const { return timing_; }

private:
    vsg::ref_ptr<vsg::Node> depthPrepass(vsg::ref_ptr<vsg::ProjectionMatrix> projection);
    VkExtent2D resolveActiveRenderExtent(VkExtent2D swapExtent) const noexcept;
    void applySceneViewport(VkExtent2D swapExtent) noexcept;
    void selectOverFramebuffer();
    void installWin32DropTarget();
    void uninstallWin32DropTarget() noexcept;

    ViewerSettings settings_;
    vsg::ref_ptr<vsg::Options> options_;
    vsg::ref_ptr<vsg::Viewer> viewer_;
    vsg::ref_ptr<vsg::Window> window_;
    vsg::ref_ptr<vsg::Camera> camera_;
    vsg::ref_ptr<vsg::LookAt> lookAt_;
    vsg::ref_ptr<vsg::Group> root_;
    vsg::ref_ptr<vsg::Node> prepassScene_;
    vsg::ref_ptr<vsg::ImageInfo> prepassDepth_;
    vsg::ref_ptr<vsg::ImageView> prepassColourView_, prepassDepthView_;
    VkExtent2D prepassExtent_{};
    vsg::ref_ptr<vsg::Camera> prepassCamera_;
    vsg::ref_ptr<vsg::RenderGraph> prepassGraph_;
    vsg::ref_ptr<vsg::Switch> prepassSwitch_;
    // the pass over the scene: its render pass (the swapchain image and the resolved depth, both loaded), a
    // framebuffer per swapchain image (remade when the swapchain is), the copy of the scene's colour
    vsg::ref_ptr<vsg::Image> sceneCopy_;
    vsg::ref_ptr<vsg::ImageInfo> sceneColour_;
    bool sceneCopied_ = true;
    vsg::ref_ptr<vsg::Image> sceneDepthCopy_;
    vsg::ref_ptr<vsg::ImageInfo> sceneDepth_;
    bool sceneDepthCopied_ = false;
    bool coarseShading_ = false;
    bool memoryBudgetSupported_ = false;
    bool externalMemoryWin32_ = false;
    bool hasDeviceUuid_ = false;
    std::uint8_t deviceUuid_[16]{};
    bool blitSupported_ = false;
    VkExtent2D requestedRenderExtent_{0u, 0u};
    VkExtent2D activeRenderExtent_{0u, 0u};
    SceneViewportRect requestedSceneViewportRect_{};
    SceneViewportRect activeSceneViewportRect_{};
    SceneViewportRect activeRenderViewportRect_{};
    bool loggedDisplayMetrics_ = false;
    vsg::ref_ptr<vsg::RenderGraph> renderGraph_;
    vsg::ref_ptr<vsg::RenderPass> overPass_;
    vsg::ref_ptr<vsg::RenderGraph> overGraph_;
    std::vector<vsg::ref_ptr<vsg::Framebuffer>> overFramebuffers_;
    vsg::ref_ptr<vsg::RenderPass> uiPass_;
    vsg::ref_ptr<vsg::RenderGraph> uiGraph_;
    std::vector<vsg::ref_ptr<vsg::Framebuffer>> uiFramebuffers_;
    std::vector<vsg::ref_ptr<vsg::ImageView>> overViews_; ///< what they were made for: the swapchain's views, then the depth's
    VkExtent2D overExtent_{};

    double frameSeconds_ = 0.0;
    FrameTiming timing_;
    vsg::clock::time_point lastPoolPrune_{};
    std::uint64_t lastDeletedPagedLods_ = 0;
    vsg::clock::time_point frameEnd_{};
    double fps_ = 0.0;
    double fpsAccumulator_ = 0.0;
    int fpsFrames_ = 0;
    vsg::clock::time_point lastFrame_{};
    bool isFullscreen_ = true;
    bool hasSavedWindowRect_ = false;
    int savedWinLeft_ = 0, savedWinTop_ = 0, savedWinWidth_ = 1600, savedWinHeight_ = 900;
    void* dropSubclassHwnd_ = nullptr;
    std::mutex droppedFilesMutex_;
    std::vector<DroppedFilesEvent> droppedFiles_;
};

} // namespace fsim::render
