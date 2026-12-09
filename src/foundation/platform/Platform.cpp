#include "foundation/platform/Clock.h"
#include "foundation/platform/Memory.h"
#include "foundation/platform/Paths.h"
#include "foundation/platform/Threads.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#    include <windows.h>
#    include <shlobj.h>
#    include <timeapi.h>
#else
#    include <sys/mman.h>
#    include <unistd.h>
#endif

namespace fsim::platform {

unsigned logicalCoreCount() noexcept {
    const unsigned n = std::thread::hardware_concurrency();
    return n == 0 ? 1u : n;
}

unsigned physicalCoreCount() noexcept {
#ifdef _WIN32
    DWORD length = 0;
    GetLogicalProcessorInformationEx(RelationProcessorCore, nullptr, &length);
    if (length == 0) return logicalCoreCount();

    std::vector<unsigned char> buffer(length);
    auto* info = reinterpret_cast<SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX*>(buffer.data());
    if (!GetLogicalProcessorInformationEx(RelationProcessorCore, info, &length)) return logicalCoreCount();

    unsigned cores = 0;
    for (DWORD offset = 0; offset < length;) {
        auto* entry = reinterpret_cast<SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX*>(buffer.data() + offset);
        if (entry->Relationship == RelationProcessorCore) ++cores;
        offset += entry->Size;
    }
    return cores == 0 ? logicalCoreCount() : cores;
#else
    return logicalCoreCount();
#endif
}

void setCurrentThreadName(std::string_view name) noexcept {
#ifdef _WIN32
    // SetThreadDescription is available from Windows 10 1607; load dynamically so
    // the binary still starts on older kernels.
    using SetThreadDescriptionFn = HRESULT(WINAPI*)(HANDLE, PCWSTR);
    static const auto fn = reinterpret_cast<SetThreadDescriptionFn>(
        reinterpret_cast<void*>(GetProcAddress(GetModuleHandleW(L"kernel32.dll"), "SetThreadDescription")));
    if (!fn) return;

    std::wstring wide(name.begin(), name.end());
    fn(GetCurrentThread(), wide.c_str());
#else
    (void)name;
#endif
}

bool pinCurrentThreadToCore(unsigned logicalCore) noexcept {
#ifdef _WIN32
    if (logicalCore >= 64) return false; // single processor group only
    const DWORD_PTR mask = DWORD_PTR{1} << logicalCore;
    return SetThreadAffinityMask(GetCurrentThread(), mask) != 0;
#else
    (void)logicalCore;
    return false;
#endif
}

#ifdef _WIN32
namespace {

/// A thread's waitable timer for sleepUntil, closed as the thread ends (HC-32: a thread that slept left its timer
/// open, one handle per thread - the demo publisher starts a simulation thread at every hold). High-resolution on
/// Windows 10 1803+, else an ordinary timer; none, and sleepUntil sleeps plainly, if neither can be made.
struct ThreadTimer {
    HANDLE handle = nullptr;
    ThreadTimer() noexcept {
        handle = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
        if (!handle) handle = CreateWaitableTimerExW(nullptr, nullptr, 0, TIMER_ALL_ACCESS);
    }
    ~ThreadTimer() {
        if (handle) CloseHandle(handle);
    }
    ThreadTimer(const ThreadTimer&) = delete;
    ThreadTimer& operator=(const ThreadTimer&) = delete;
};

} // namespace
#endif

void sleepUntil(Clock::time_point deadline) noexcept {
    using namespace std::chrono;
#ifdef _WIN32
    thread_local ThreadTimer threadTimer; // (one per thread, made at its first sleep)
    const HANDLE timer = threadTimer.handle;
    constexpr auto spinMargin = microseconds(150);
    if (timer) {
        const auto remaining = deadline - Clock::now();
        if (remaining > spinMargin) {
            LARGE_INTEGER due;
            due.QuadPart = -static_cast<LONGLONG>(duration_cast<nanoseconds>(remaining - spinMargin).count() / 100); // relative, 100 ns units
            if (SetWaitableTimer(timer, &due, 0, nullptr, nullptr, FALSE)) WaitForSingleObject(timer, INFINITE);
        }
    } else {
        const auto remaining = deadline - Clock::now();
        if (remaining > milliseconds(2)) std::this_thread::sleep_for(remaining - milliseconds(2));
    }
#else
    const auto remaining = deadline - Clock::now();
    if (remaining > microseconds(200)) std::this_thread::sleep_for(remaining - microseconds(200));
#endif
    while (Clock::now() < deadline) std::this_thread::yield();
}

bool attachParentConsole() noexcept {
#ifdef _WIN32
    // Streams the parent redirected (pipes, files) already have valid handles
    // and must be left alone; only unconnected ones go to the console.
    auto valid = [](DWORD id) {
        HANDLE h = GetStdHandle(id);
        return h != nullptr && h != INVALID_HANDLE_VALUE;
    };
    const bool outRedirected = valid(STD_OUTPUT_HANDLE), errRedirected = valid(STD_ERROR_HANDLE), inRedirected = valid(STD_INPUT_HANDLE);
    if (!AttachConsole(ATTACH_PARENT_PROCESS)) return outRedirected || errRedirected;
    FILE* f = nullptr;
    if (!outRedirected) freopen_s(&f, "CONOUT$", "w", stdout);
    if (!errRedirected) freopen_s(&f, "CONOUT$", "w", stderr);
    if (!inRedirected) freopen_s(&f, "CONIN$", "r", stdin);
    std::ios::sync_with_stdio();
    return true;
#else
    return true;
#endif
}

double processCpuSeconds() noexcept {
#ifdef _WIN32
    FILETIME creation, exit, kernel, user;
    if (!GetProcessTimes(GetCurrentProcess(), &creation, &exit, &kernel, &user)) return 0.0;
    auto toSeconds = [](const FILETIME& ft) {
        ULARGE_INTEGER v;
        v.LowPart = ft.dwLowDateTime;
        v.HighPart = ft.dwHighDateTime;
        return static_cast<double>(v.QuadPart) * 1e-7;
    };
    return toSeconds(kernel) + toSeconds(user);
#else
    return static_cast<double>(std::clock()) / CLOCKS_PER_SEC;
#endif
}

unsigned logicalProcessorOfCore(unsigned physicalCore) noexcept {
#ifdef _WIN32
    // Order physical cores by descending EfficiencyClass (P-cores before E-cores on hybrid
    // Intel/AMD CPUs) so lockstep physics workers prioritize high-IPC cores first.
    static const std::vector<unsigned> orderedCores = []() {
        std::vector<unsigned> out;
        DWORD length = 0;
        GetLogicalProcessorInformationEx(RelationProcessorCore, nullptr, &length);
        if (length == 0) return out;
        std::vector<unsigned char> buffer(length);
        auto* info = reinterpret_cast<SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX*>(buffer.data());
        if (!GetLogicalProcessorInformationEx(RelationProcessorCore, info, &length)) return out;
        struct CoreInfo {
            unsigned efficiency = 0;
            unsigned ordinal = 0;
            unsigned logicalBit = 0;
        };
        std::vector<CoreInfo> cores;
        unsigned ordinal = 0;
        for (DWORD offset = 0; offset < length;) {
            auto* entry = reinterpret_cast<SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX*>(buffer.data() + offset);
            if (entry->Relationship == RelationProcessorCore && entry->Processor.GroupCount > 0) {
                const KAFFINITY mask = entry->Processor.GroupMask[0].Mask;
                for (unsigned bit = 0; bit < 64; ++bit) {
                    if (mask & (KAFFINITY{1} << bit)) {
                        cores.push_back({static_cast<unsigned>(entry->Processor.EfficiencyClass), ordinal, bit});
                        break;
                    }
                }
                ++ordinal;
            }
            offset += entry->Size;
        }
        std::stable_sort(cores.begin(), cores.end(), [](const CoreInfo& a, const CoreInfo& b) {
            return a.efficiency > b.efficiency;
        });
        out.reserve(cores.size());
        for (const auto& c : cores) out.push_back(c.logicalBit);
        return out;
    }();
    if (physicalCore < orderedCores.size()) return orderedCores[physicalCore];
    return physicalCore;
#else
    return physicalCore;
#endif
}

void screenSize(unsigned& width, unsigned& height) noexcept {
#ifdef _WIN32
    width = static_cast<unsigned>(std::max(GetSystemMetrics(SM_CXSCREEN), 0));
    height = static_cast<unsigned>(std::max(GetSystemMetrics(SM_CYSCREEN), 0));
#else
    width = height = 0;
#endif
}

bool enableHighDpiAwareness() noexcept {
#ifdef _WIN32
    // Windows 10 1703+: per-monitor v2. Loaded dynamically so older systems fall
    // back to the system-DPI-aware call from Vista.
    using SetCtxFn = BOOL(WINAPI*)(DPI_AWARENESS_CONTEXT);
    if (const auto fn = reinterpret_cast<SetCtxFn>(
            reinterpret_cast<void*>(GetProcAddress(GetModuleHandleW(L"user32.dll"), "SetProcessDpiAwarenessContext")))) {
        if (fn(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2)) return true;
    }
    return SetProcessDPIAware() != 0;
#else
    return false;
#endif
}

void requestHighResolutionTimer() noexcept {
#ifdef _WIN32
    static bool done = false;
    if (done) return;
    done = true;
    timeBeginPeriod(1);
    std::atexit([] { timeEndPeriod(1); });
#endif
}

double systemDpiScale() noexcept {
#ifdef _WIN32
    using GetDpiFn = UINT(WINAPI*)();
    if (const auto fn = reinterpret_cast<GetDpiFn>(
            reinterpret_cast<void*>(GetProcAddress(GetModuleHandleW(L"user32.dll"), "GetDpiForSystem")))) {
        return static_cast<double>(fn()) / 96.0;
    }
    const HDC dc = GetDC(nullptr);
    const int dpi = GetDeviceCaps(dc, LOGPIXELSX);
    ReleaseDC(nullptr, dc);
    return dpi > 0 ? dpi / 96.0 : 1.0;
#else
    return 1.0;
#endif
}

std::filesystem::path executableDir() {
#ifdef _WIN32
    wchar_t buffer[MAX_PATH];
    const DWORD n = GetModuleFileNameW(nullptr, buffer, MAX_PATH);
    if (n == 0 || n == MAX_PATH) return std::filesystem::current_path();
    return std::filesystem::path(buffer).parent_path();
#else
    return std::filesystem::current_path();
#endif
}

std::filesystem::path moduleDir() {
#ifdef _WIN32
    // The module that holds this very function: libfsim.dll inside a foreign
    // host, the executable itself otherwise.
    HMODULE self = nullptr;
    if (!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                            reinterpret_cast<LPCWSTR>(reinterpret_cast<void*>(&moduleDir)), &self))
        return executableDir();
    std::wstring buffer(MAX_PATH, L'\0');
    for (;;) {
        const DWORD n = GetModuleFileNameW(self, buffer.data(), static_cast<DWORD>(buffer.size()));
        if (n == 0) return executableDir();
        if (n < buffer.size()) {
            buffer.resize(n);
            return std::filesystem::path(buffer).parent_path();
        }
        buffer.resize(buffer.size() * 2); // truncated: a long path
    }
#else
    return executableDir();
#endif
}

void* reserveAddressSpace(std::size_t bytes) noexcept {
#ifdef _WIN32
    return VirtualAlloc(nullptr, bytes, MEM_RESERVE, PAGE_NOACCESS);
#else
    void* p = mmap(nullptr, bytes, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
    return p == MAP_FAILED ? nullptr : p;
#endif
}

bool commitMemory(void* address, std::size_t bytes) noexcept {
#ifdef _WIN32
    return VirtualAlloc(address, bytes, MEM_COMMIT, PAGE_READWRITE) != nullptr;
#else
    return mprotect(address, bytes, PROT_READ | PROT_WRITE) == 0;
#endif
}

void releaseAddressSpace(void* address, std::size_t bytes) noexcept {
    if (!address) return;
#ifdef _WIN32
    (void)bytes;
    VirtualFree(address, 0, MEM_RELEASE);
#else
    munmap(address, bytes);
#endif
}

std::size_t pageSize() noexcept {
#ifdef _WIN32
    SYSTEM_INFO info;
    GetSystemInfo(&info);
    return info.dwPageSize;
#else
    return static_cast<std::size_t>(sysconf(_SC_PAGESIZE));
#endif
}

std::filesystem::path mapsDir() {
    std::error_code ec;
    if (const char* env = std::getenv("FSIM_MAPS_DIR"); env && *env) return std::filesystem::path(env);
    const auto mod = moduleDir();
    const auto exe = executableDir();
    const auto cwd = std::filesystem::current_path(ec);
    const std::filesystem::path candidates[] = {
        mod / ".." / "maps",
        mod / ".." / ".." / "maps",
        mod / ".." / ".." / ".." / "maps",
        exe / ".." / "maps",
        exe / ".." / ".." / "maps",
        cwd / "build" / "ucrt64-release" / "maps",
        cwd / "maps",
#ifdef FSIM_SOURCE_MAPS_DIR
        std::filesystem::path(FSIM_SOURCE_MAPS_DIR),
#endif
    };
    // Prefer a maps directory that actually contains cached Terrarium DEM tiles
    // (`s3.amazonaws.com`) so Python SDK (staged under build/*/python/fsim/bin)
    // and Viewer share the exact same elevation tiles.
    for (const auto& dir : candidates) {
        if (!dir.empty() && std::filesystem::is_directory(dir / "s3.amazonaws.com", ec))
            return std::filesystem::weakly_canonical(dir, ec);
    }
    for (const auto& dir : candidates) {
        if (!dir.empty() && std::filesystem::is_directory(dir, ec))
            return std::filesystem::weakly_canonical(dir, ec);
    }
    return std::filesystem::weakly_canonical(mod / ".." / "maps", ec);
}

std::filesystem::path logsDir() {
    std::error_code ec;
    std::filesystem::path dir;
    if (const char* env = std::getenv("FSIM_LOGS_DIR"); env && *env) dir = env;
    else dir = std::filesystem::weakly_canonical(moduleDir() / ".." / "logs", ec);
    std::filesystem::create_directories(dir, ec);
    return dir;
}

} // namespace fsim::platform
