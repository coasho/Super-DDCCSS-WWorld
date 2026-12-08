#pragma once

// Instant high-DPI layered Win32 GDI+ startup splash screen for flightsim-viewer.
// Launches on a dedicated UI thread at the very start of main() (< 30 ms from process launch)
// so users see a crisp animated aerospace brand screen while Vulkan, Earth/Ocean maps,
// shaders, and scenarios initialize. Guarantees at least `minDisplaySeconds` (default 1.5 s)
// of visible presentation and fades out smoothly after the first Vulkan frame presents.

#include <memory>
#include <string>

namespace fsim::app {

class StartupSplash {
public:
    StartupSplash();
    ~StartupSplash();

    StartupSplash(const StartupSplash&) = delete;
    StartupSplash& operator=(const StartupSplash&) = delete;

    /// Spawn the borderless high-DPI splash window immediately on a background UI thread.
    /// Safe no-op on non-Windows platforms.
    void start(const std::string& versionText = "v1.1.0", double minDisplaySeconds = 1.5);

    /// Update displayed boot progress [0..1] and Simplified Chinese stage label (thread-safe).
    void setProgress(float progress01, const std::string& stageTextUtf8);

    /// Signal that the main Viewer has presented its first clean frame.
    /// Splash smoothly finishes any remaining `minDisplaySeconds` hold, reaches 100%, and alpha-fades out.
    void markViewerReady();

    /// Immediately tear down the splash window and join its thread (e.g. on early exit/error).
    void forceClose();

    /// True if start() was called and the splash thread has not yet exited.
    bool active() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace fsim::app
