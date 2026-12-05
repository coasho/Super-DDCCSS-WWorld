#include "visualization/ui/KeyHandler.h"
#include "visualization/ui/MandatoryPanel.h"
#include "visualization/scene/Clouds.h"
#include "visualization/vfx/effects/Airflow.h"

#include <vsgImGui/imgui_internal.h>

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>

#ifdef _WIN32
#    include <windows.h>
#endif

namespace {

bool runViewerFlagRefused(const char* flag, const char* expectedMessage) {
#ifdef FSIM_VIEWER_EXE
    const std::filesystem::path exe(FSIM_VIEWER_EXE);
    if (!std::filesystem::is_regular_file(exe)) return false;
#    ifdef _WIN32
    SECURITY_ATTRIBUTES sa{sizeof(SECURITY_ATTRIBUTES), nullptr, TRUE};
    HANDLE readPipe = nullptr, writePipe = nullptr;
    if (!CreatePipe(&readPipe, &writePipe, &sa, 0)) return false;
    SetHandleInformation(readPipe, HANDLE_FLAG_INHERIT, 0);
    STARTUPINFOW si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdOutput = writePipe;
    si.hStdError = writePipe;
    PROCESS_INFORMATION pi{};
    std::wstring cmd = L"\"" + exe.wstring() + L"\" " + std::filesystem::path(flag).wstring();
    const BOOL ok = CreateProcessW(exe.wstring().c_str(), cmd.data(), nullptr, nullptr, TRUE, CREATE_NO_WINDOW,
                                   nullptr, nullptr, &si, &pi);
    CloseHandle(writePipe);
    if (!ok) {
        CloseHandle(readPipe);
        return false;
    }
    std::string output;
    char buf[256];
    DWORD got = 0;
    while (ReadFile(readPipe, buf, sizeof(buf), &got, nullptr) && got > 0) output.append(buf, got);
    CloseHandle(readPipe);
    WaitForSingleObject(pi.hProcess, 10000);
    DWORD exitCode = 0;
    GetExitCodeProcess(pi.hProcess, &exitCode);
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    return exitCode != 0 && output.find(expectedMessage) != std::string::npos;
#    else
    std::string cmd = "\"" + exe.string() + "\" " + flag + " 2>&1";
    FILE* pipe = popen(cmd.c_str(), "r");
    if (!pipe) return false;
    std::string output;
    char buf[256];
    while (std::fgets(buf, sizeof(buf), pipe)) output += buf;
    const int status = pclose(pipe);
    return status != 0 && output.find(expectedMessage) != std::string::npos;
#    endif
#else
    (void)flag;
    (void)expectedMessage;
    return true;
#endif
}

} // namespace

int main() {
    auto controls = std::make_shared<fsim::ui::ViewerControls>();
    auto keys = fsim::ui::KeyHandler::create(controls);
    unsigned checks = 0, failures = 0;
    // Removed presentation shortcuts must not consume keys or hide any panel.
    // Note: [V] is the explicitly authorized Realistic / Tacview observation mode toggle.
    for (auto key : {vsg::KEY_l, vsg::KEY_L,
                     vsg::KEY_p, vsg::KEY_P, vsg::KEY_m, vsg::KEY_n,
                     vsg::KEY_t, vsg::KEY_e, vsg::KEY_k,
                     vsg::KEY_Leftbracket, vsg::KEY_Rightbracket}) {
        vsg::KeyPressEvent event;
        event.keyBase = key;
        keys->apply(event);
        ++checks;
        if (event.handled) {
            ++failures;
            std::fprintf(stderr, "Removed presentation key %u was handled\n", unsigned(key));
        }
    }
    // Verify authorized [V] hotkey toggles Realistic <-> Tacview cleanly and restores Realistic default.
    {
        vsg::KeyPressEvent ev1;
        ev1.keyBase = vsg::KEY_v;
        keys->apply(ev1);
        ++checks;
        if (!ev1.handled || controls->viewMode.load(std::memory_order_relaxed) != static_cast<int>(fsim::ui::ViewMode::Tacview)) {
            ++failures;
            std::fprintf(stderr, "Authorized [V] key did not switch to Tacview mode\n");
        }
        vsg::KeyPressEvent ev2;
        ev2.keyBase = vsg::KEY_V;
        keys->apply(ev2);
        ++checks;
        if (!ev2.handled || controls->viewMode.load(std::memory_order_relaxed) != static_cast<int>(fsim::ui::ViewMode::Realistic)) {
            ++failures;
            std::fprintf(stderr, "Authorized [V] key did not toggle back to Realistic mode\n");
        }
    }
    // ImGui needs no Vulkan device for layout. Seed a legacy collapsed layout, then
    // use the very same panel entry point as monitor/cameras/mission/radar.
    ImGui::CreateContext();
    auto& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = ImVec2(3840, 2160);
    io.DeltaTime = 1.0f / 60.0f;
    unsigned char* pixels = nullptr;
    int width = 0, height = 0;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &width, &height);
    ImGui::NewFrame();
    ImGui::SetNextWindowCollapsed(true, ImGuiCond_Always);
    ImGui::Begin("legacy collapsed panel");
    ImGui::End();
    ImGui::Render();
    ImGui::NewFrame();
    fsim::ui::beginMandatoryPanel("legacy collapsed panel");
    const auto* panel = ImGui::GetCurrentWindow();
    const auto check = [&](bool condition, const char* message) {
        ++checks;
        if (!condition) { ++failures; std::fprintf(stderr, "%s\n", message); }
    };
    check(!panel->Collapsed, "Legacy collapsed state was retained");
    check(!panel->HasCloseButton, "A required panel has a close button");
    check((panel->Flags & ImGuiWindowFlags_NoCollapse) != 0, "A required panel can collapse");
    ImGui::TextUnformatted("Visible SDK report");
    ImGui::End();
    ImGui::Render();
    check(ImGui::GetDrawData()->TotalVtxCount > 0, "Required panel produced no visible draw data");
    ImGui::DestroyContext();
    for (const auto& dir : {std::filesystem::path{}, std::filesystem::path("missing-required-cloud-assets")}) {
        fsim::world::Clouds clouds(vsg::Options::create(), dir);
        bool refused = false;
        try { clouds.build(3840, 2160, [](vsg::ref_ptr<vsg::Node>) { return true; }); }
        catch (const std::runtime_error&) { refused = true; }
        check(refused, "Missing required cloud assets silently produced a reduced scene");
        // Resource validation is CPU-only: no window/device is needed to refuse
        // a contrail renderer without its required shaders/noise/atmosphere.
        fsim::world::Airflow airflow(0, vsg::Options::create(), dir, fsim::world::AtmosphereTables{});
        check(!airflow.valid(), "Missing required contrail resources reported a ready renderer");
    }
    // HC-46: legacy scene/UI disabling flags must be rejected explicitly before creating a window.
    check(runViewerFlagRefused("--no-gui", "complete visualization is mandatory"),
          "Viewer accepted legacy --no-gui flag instead of enforcing mandatory presentation");
    check(runViewerFlagRefused("--no-effects", "all visual effects are mandatory"),
          "Viewer accepted legacy --no-effects flag instead of enforcing mandatory presentation");
    check(runViewerFlagRefused("--no-sun", "sunlight and shadows are mandatory"),
          "Viewer accepted legacy --no-sun flag instead of enforcing mandatory presentation");
    std::printf("Mandatory presentation: %u checks, %u failures\n", checks, failures);
    return failures ? 1 : 0;
}
