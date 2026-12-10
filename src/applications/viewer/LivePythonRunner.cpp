#include "applications/viewer/LivePythonRunner.h"

#include "foundation/core/Json.h"
#include "foundation/core/Log.h"
#include "foundation/platform/Paths.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <commdlg.h>
#endif

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <random>
#include <sstream>
#include <thread>
#include <vector>

namespace fsim::app {

namespace {

constexpr std::size_t kMaxConsoleBytes = 24u * 1024u;

#ifdef _WIN32

void disableWindowsPowerThrottling(HANDLE processHandle) noexcept {
    // Explicitly opt the real-time physics worker out of Windows 11 EcoQoS (Efficiency Mode)
    // and timer-resolution throttling so hybrid P-core/E-core CPUs never starve CREATE_NO_WINDOW
    // child processes for 300-2,300 ms while the fullscreen Vulkan viewer has foreground focus.
    struct PowerThrottlingStateCompat {
        ULONG Version;
        ULONG ControlMask;
        ULONG StateMask;
    };
    constexpr DWORD kProcessPowerThrottlingInfo = 4u; // ProcessPowerThrottling
    constexpr ULONG kVersion1 = 1u;
    constexpr ULONG kExecutionSpeed = 0x1u;          // PROCESS_POWER_THROTTLING_EXECUTION_SPEED
    constexpr ULONG kIgnoreTimerResolution = 0x4u;   // PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION
    using SetProcessInformationFn = BOOL(WINAPI*)(HANDLE, DWORD, LPVOID, DWORD);
    if (HMODULE k32 = ::GetModuleHandleW(L"kernel32.dll")) {
        const FARPROC raw = ::GetProcAddress(k32, "SetProcessInformation");
        SetProcessInformationFn fn = nullptr;
        static_assert(sizeof(fn) == sizeof(raw));
        std::memcpy(&fn, &raw, sizeof(fn));
        if (fn) {
            PowerThrottlingStateCompat st{kVersion1, kExecutionSpeed | kIgnoreTimerResolution, 0u};
            if (!fn(processHandle, kProcessPowerThrottlingInfo, &st, sizeof(st))) {
                st.ControlMask = kExecutionSpeed;
                (void)fn(processHandle, kProcessPowerThrottlingInfo, &st, sizeof(st));
            }
        }
    }
}

std::wstring utf8ToWide(const std::string& s) {
    if (s.empty()) return {};
    const int n = ::MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), nullptr, 0);
    if (n <= 0) return {};
    std::wstring out(static_cast<std::size_t>(n), L'\0');
    ::MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), out.data(), n);
    return out;
}

std::string wideToUtf8(const std::wstring& w) {
    if (w.empty()) return {};
    const int n = ::WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), nullptr, 0, nullptr, nullptr);
    if (n <= 0) return {};
    std::string out(static_cast<std::size_t>(n), '\0');
    ::WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), out.data(), n, nullptr, nullptr);
    return out;
}

std::wstring envVarWide(const wchar_t* name) {
    const DWORD n = ::GetEnvironmentVariableW(name, nullptr, 0u);
    if (n == 0u) return {};
    std::wstring out(n, L'\0');
    const DWORD got = ::GetEnvironmentVariableW(name, out.data(), n);
    if (got == 0u) return {};
    out.resize(got);
    return out;
}

std::string toLowerAsciiStr(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return s;
}

bool endsWithIgnoreCaseW(const std::wstring& s, const std::wstring& suffix) {
    if (s.size() < suffix.size()) return false;
    const std::size_t off = s.size() - suffix.size();
    for (std::size_t i = 0; i < suffix.size(); ++i) {
        wchar_t a = s[off + i];
        wchar_t b = suffix[i];
        if (a >= L'A' && a <= L'Z') a = static_cast<wchar_t>(a - L'A' + L'a');
        if (b >= L'A' && b <= L'Z') b = static_cast<wchar_t>(b - L'A' + L'a');
        if (a != b) return false;
    }
    return true;
}

std::string inferDefaultArgsForExe(const std::filesystem::path& exePath, bool hasDir, bool hasFile) {
    const std::string stem = toLowerAsciiStr(exePath.stem().string());
    if (stem == "code" || stem == "code-insiders" || stem == "cursor" ||
        stem == "antigravity" || stem == "windsurf") {
        if (hasDir && hasFile) return "{dir} -g {file}:{line}";
        if (hasFile) return "-g {file}:{line}";
        return "{dir}";
    }
    if (stem.find("pycharm") != std::string::npos || stem.find("idea") != std::string::npos) {
        if (hasDir && hasFile) return "{dir} --line {line} {file}";
        if (hasFile) return "--line {line} {file}";
        return "{dir}";
    }
    if (stem == "subl" || stem == "sublime_text") {
        if (hasDir && hasFile) return "{dir} {file}:{line}";
        if (hasFile) return "{file}:{line}";
        return "{dir}";
    }
    if (stem == "zed") {
        if (hasDir && hasFile) return "{dir} {file}:{line}";
        if (hasFile) return "{file}:{line}";
        return "{dir}";
    }
    if (stem == "notepad++") {
        return hasFile ? "-n{line} {file}" : "{dir}";
    }
    return hasFile ? "{file}" : "{dir}";
}

std::vector<std::wstring> expandArgTemplateW(const std::string& tmpl,
                                             const std::wstring& dirW,
                                             const std::wstring& fileW,
                                             int lineNumber) {
    const std::wstring lineW = std::to_wstring(std::max(1, lineNumber));
    const std::wstring wTmpl = utf8ToWide(tmpl);

    // Split template into argument tokens (honoring double quotes)
    std::vector<std::wstring> tokens;
    std::wstring cur;
    bool inQuote = false;
    for (std::size_t i = 0; i < wTmpl.size(); ++i) {
        const wchar_t c = wTmpl[i];
        if (c == L'"') {
            inQuote = !inQuote;
            continue;
        }
        if (!inQuote && (c == L' ' || c == L'\t')) {
            if (!cur.empty()) {
                tokens.push_back(std::move(cur));
                cur.clear();
            }
            continue;
        }
        cur.push_back(c);
    }
    if (!cur.empty()) tokens.push_back(std::move(cur));

    auto replaceAll = [](std::wstring& s, const std::wstring& from, const std::wstring& to) {
        std::size_t pos = 0;
        while ((pos = s.find(from, pos)) != std::wstring::npos) {
            s.replace(pos, from.size(), to);
            pos += to.size();
        }
    };

    std::vector<std::wstring> out;
    out.reserve(tokens.size());
    for (auto& tok : tokens) {
        if (tok.find(L"{file}") != std::wstring::npos && fileW.empty()) continue;
        if (tok.find(L"{dir}") != std::wstring::npos && dirW.empty()) continue;
        replaceAll(tok, L"{dir}", dirW);
        replaceAll(tok, L"{file}", fileW);
        replaceAll(tok, L"{line}", lineW);
        if (!tok.empty()) out.push_back(std::move(tok));
    }
    return out;
}

std::wstring quoteWinArg(const std::wstring& arg) {
    if (!arg.empty() && arg.find_first_of(L" \t\n\v\"") == std::wstring::npos) {
        return arg;
    }
    std::wstring out;
    out.push_back(L'"');
    for (auto it = arg.begin();; ++it) {
        std::size_t numBackslashes = 0;
        while (it != arg.end() && *it == L'\\') {
            ++it;
            ++numBackslashes;
        }
        if (it == arg.end()) {
            out.append(numBackslashes * 2u, L'\\');
            break;
        }
        if (*it == L'"') {
            out.append(numBackslashes * 2u + 1u, L'\\');
            out.push_back(L'"');
        } else {
            out.append(numBackslashes, L'\\');
            out.push_back(*it);
        }
    }
    out.push_back(L'"');
    return out;
}

std::wstring searchOnPathW(const wchar_t* fileName) {
    std::vector<wchar_t> buf(4096u, L'\0');
    const DWORD n = ::SearchPathW(nullptr, fileName, nullptr, static_cast<DWORD>(buf.size()), buf.data(), nullptr);
    if (n == 0u || n >= buf.size()) return {};
    return std::wstring(buf.data(), n);
}

std::wstring toUpperWide(std::wstring s) {
    for (wchar_t& ch : s) {
        if (ch >= L'a' && ch <= L'z') ch = static_cast<wchar_t>(ch - L'a' + L'A');
    }
    return s;
}

std::vector<wchar_t> buildChildEnvironmentBlock(const std::filesystem::path& buildPythonDir,
                                                const std::filesystem::path& repoPythonDir,
                                                const std::filesystem::path& binDir) {
    std::vector<std::pair<std::wstring, std::wstring>> entries;
    if (LPWCH envRaw = ::GetEnvironmentStringsW()) {
        const wchar_t* p = envRaw;
        while (*p != L'\0') {
            std::wstring item(p);
            p += item.size() + 1u;
            const std::size_t eq = item.find(L'=');
            if (eq == std::wstring::npos || eq == 0u) continue;
            entries.emplace_back(item.substr(0u, eq), item.substr(eq + 1u));
        }
        ::FreeEnvironmentStringsW(envRaw);
    }

    auto upsert = [&](const std::wstring& key, const std::wstring& val) {
        const std::wstring keyUp = toUpperWide(key);
        for (auto& kv : entries) {
            if (toUpperWide(kv.first) == keyUp) {
                kv.second = val;
                return;
            }
        }
        entries.emplace_back(key, val);
    };
    auto prependPathVar = [&](const std::wstring& key, const std::vector<std::wstring>& prefixes) {
        std::wstring combined;
        for (const auto& pref : prefixes) {
            if (pref.empty()) continue;
            if (!combined.empty()) combined.push_back(L';');
            combined += pref;
        }
        const std::wstring keyUp = toUpperWide(key);
        for (auto& kv : entries) {
            if (toUpperWide(kv.first) == keyUp) {
                if (!kv.second.empty()) {
                    if (!combined.empty()) combined.push_back(L';');
                    combined += kv.second;
                }
                kv.second = combined;
                return;
            }
        }
        if (!combined.empty()) entries.emplace_back(key, combined);
    };

    // Keep buildPythonDir first on PYTHONPATH so `fsim._native.pyd` loads cleanly;
    // `tools/arena/scenario_runner.py` then prepends `<repo>/python/fsim` to `fsim.__path__`
    // and hot-loads `<repo>/python/fsim/live_scenario.py` ahead of any staged copy.
    std::vector<std::wstring> pyPrefixes;
    if (!buildPythonDir.empty()) pyPrefixes.push_back(buildPythonDir.wstring());
    if (!repoPythonDir.empty()) pyPrefixes.push_back(repoPythonDir.wstring());
    prependPathVar(L"PYTHONPATH", pyPrefixes);

    std::vector<std::wstring> pathPrefixes;
    if (!binDir.empty()) pathPrefixes.push_back(binDir.wstring());
    if (!buildPythonDir.empty()) {
        const auto pkgBin = buildPythonDir / "fsim" / "bin";
        std::error_code ec;
        if (std::filesystem::is_directory(pkgBin, ec)) pathPrefixes.push_back(pkgBin.wstring());
    }
    prependPathVar(L"PATH", pathPrefixes);

    if (!binDir.empty()) upsert(L"FSIM_DLL_DIR", binDir.wstring());
    if (!buildPythonDir.empty()) upsert(L"FSIM_PYTHON_DIR", buildPythonDir.wstring());
    if (!repoPythonDir.empty()) upsert(L"FSIM_REPO_PYTHON_DIR", repoPythonDir.wstring());
    upsert(L"PYTHONDONTWRITEBYTECODE", L"1");
    upsert(L"PYTHONUNBUFFERED", L"1");
    upsert(L"PYTHONIOENCODING", L"utf-8");
    upsert(L"PYTHONFAULTHANDLER", L"1");

    std::sort(entries.begin(), entries.end(), [](const auto& a, const auto& b) {
        return toUpperWide(a.first) < toUpperWide(b.first);
    });

    std::vector<wchar_t> block;
    for (const auto& kv : entries) {
        block.insert(block.end(), kv.first.begin(), kv.first.end());
        block.push_back(L'=');
        block.insert(block.end(), kv.second.begin(), kv.second.end());
        block.push_back(L'\0');
    }
    block.push_back(L'\0');
    return block;
}

bool sendTcpJsonLine(std::uint16_t port, const std::string& jsonLine, std::string* replyOut, int timeoutMs = 450) {
    if (port == 0u) return false;
    static struct WsaInit {
        WsaInit() {
            WSADATA wsa{};
            WSAStartup(MAKEWORD(2, 2), &wsa);
        }
        ~WsaInit() { WSACleanup(); }
    } wsaInit;

    SOCKET sock = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (sock == INVALID_SOCKET) return false;

    const DWORD tv = static_cast<DWORD>(std::max(50, timeoutMs));
    ::setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&tv), sizeof tv);
    ::setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&tv), sizeof tv);

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    ::inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);

    if (::connect(sock, reinterpret_cast<const sockaddr*>(&addr), sizeof addr) != 0) {
        ::closesocket(sock);
        return false;
    }

    std::string payload = jsonLine;
    if (payload.empty() || payload.back() != '\n') payload.push_back('\n');
    std::size_t sent = 0;
    while (sent < payload.size()) {
        const int n = ::send(sock, payload.data() + sent, static_cast<int>(payload.size() - sent), 0);
        if (n <= 0) {
            ::closesocket(sock);
            return false;
        }
        sent += static_cast<std::size_t>(n);
    }

    if (replyOut) {
        std::string buf;
        char chunk[1024];
        while (buf.size() < 65536u) {
            const int n = ::recv(sock, chunk, static_cast<int>(sizeof chunk), 0);
            if (n <= 0) break;
            buf.append(chunk, static_cast<std::size_t>(n));
            if (buf.find('\n') != std::string::npos) break;
        }
        const std::size_t nl = buf.find('\n');
        *replyOut = (nl == std::string::npos) ? buf : buf.substr(0u, nl);
    }
    ::closesocket(sock);
    return true;
}

#endif // _WIN32

std::string sanitizeIpcSlug(const std::string& raw) {
    std::string out;
    out.reserve(20u);
    for (char ch : raw) {
        const unsigned char u = static_cast<unsigned char>(ch);
        if (std::isalnum(u)) {
            out.push_back(static_cast<char>(std::tolower(u)));
        } else if (ch == '_' || ch == '-') {
            out.push_back('-');
        }
        if (out.size() >= 18u) break;
    }
    return out.empty() ? std::string("scene") : out;
}

bool containsErrorToken(const std::string& text) {
    return text.find("Traceback (most recent call last)") != std::string::npos ||
           text.find("scenario_runner error:") != std::string::npos ||
           text.find("SyntaxError:") != std::string::npos ||
           text.find("ModuleNotFoundError:") != std::string::npos ||
           text.find("ImportError:") != std::string::npos;
}

std::uint16_t readControlPortFromStatusFile(const std::filesystem::path& statusPath) {
    std::error_code ec;
    if (statusPath.empty() || !std::filesystem::is_regular_file(statusPath, ec)) return 0u;
    try {
        std::ifstream in(statusPath, std::ios::binary);
        if (!in) return 0u;
        const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
        if (text.empty()) return 0u;
        const core::Json doc = core::Json::parse(text, statusPath.string());
        const double p = doc.number("control_port", 0.0);
        if (p >= 1.0 && p <= 65535.0) return static_cast<std::uint16_t>(p);
    } catch (...) {
    }
    return 0u;
}

} // namespace

struct LivePythonRunner::Impl {
#ifdef _WIN32
    HANDLE processHandle = nullptr;
    HANDLE jobHandle = nullptr;
    HANDLE pipeReadHandle = nullptr;
    HANDLE readerWinThreadHandle = nullptr;
#endif
    std::mutex pipeMutex;
    std::condition_variable readerStopCv;
    std::atomic<bool> stopReader{false};
    std::thread readerThread;
    mutable std::mutex consoleMutex;
    std::string consoleText;
    bool consoleIsError = false;
    std::uint64_t consoleRevision = 0;
    std::atomic<bool> started{false};
    std::atomic<bool> exitReported{false};
    mutable std::atomic<std::uint16_t> cachedControlPort{0u};

    void appendConsole(const char* data, std::size_t n) {
        if (!data || n == 0u) return;
        std::lock_guard<std::mutex> lk(consoleMutex);
        consoleText.append(data, n);
        if (consoleText.size() > kMaxConsoleBytes) {
            const std::size_t drop = consoleText.size() - kMaxConsoleBytes;
            const std::size_t nl = consoleText.find('\n', drop);
            consoleText.erase(0u, nl != std::string::npos ? nl + 1u : drop);
        }
        if (containsErrorToken(consoleText)) consoleIsError = true;
        ++consoleRevision;
    }

    void setConsoleNote(const std::string& msg, bool isErr) {
        std::lock_guard<std::mutex> lk(consoleMutex);
        if (!consoleText.empty() && consoleText.back() != '\n') consoleText.push_back('\n');
        consoleText += msg;
        if (!consoleText.empty() && consoleText.back() != '\n') consoleText.push_back('\n');
        if (isErr) consoleIsError = true;
        ++consoleRevision;
    }

    void resetConsole(const std::string& initialLine) {
        std::lock_guard<std::mutex> lk(consoleMutex);
        consoleText = initialLine;
        consoleIsError = false;
        ++consoleRevision;
    }
};

LivePythonRunner::LivePythonRunner() : impl_(std::make_unique<Impl>()) {}

LivePythonRunner::~LivePythonRunner() {
    stop(450);
}

std::filesystem::path LivePythonRunner::resolveRepoRoot(const std::filesystem::path& scenariosDir) {
    std::error_code ec;
    auto hasRunner = [&](const std::filesystem::path& root) {
        return !root.empty() &&
               std::filesystem::is_regular_file(root / "tools" / "arena" / "scenario_runner.py", ec);
    };

    std::vector<std::filesystem::path> candidates;
    if (!scenariosDir.empty()) {
        candidates.push_back(scenariosDir.parent_path());
        candidates.push_back(scenariosDir);
    }
    const auto cwd = std::filesystem::current_path(ec);
    if (!cwd.empty()) candidates.push_back(cwd);
    const auto exeDir = platform::executableDir();
    if (!exeDir.empty()) {
        candidates.push_back(exeDir.parent_path());
        candidates.push_back(exeDir.parent_path().parent_path());
        candidates.push_back(exeDir.parent_path().parent_path().parent_path());
    }
    for (const auto& c : candidates) {
        if (hasRunner(c)) {
            const auto canon = std::filesystem::weakly_canonical(c, ec);
            return canon.empty() ? c : canon;
        }
    }
    if (!scenariosDir.empty()) return scenariosDir.parent_path();
    return cwd;
}

std::filesystem::path LivePythonRunner::resolvePythonExecutable() {
    std::error_code ec;
    auto acceptFile = [&](const std::filesystem::path& p) -> bool {
        return !p.empty() && std::filesystem::is_regular_file(p, ec);
    };

    if (const char* envPy = std::getenv("FSIM_PYTHON_EXECUTABLE"); envPy && envPy[0]) {
        std::filesystem::path p(envPy);
        if (acceptFile(p)) return p;
    }
    // Standalone packaged portable Python runtime (<pkg>/runtime/python/python.exe) takes
    // precedence over build-host hints and host PATH so packaged binaries work with zero setup.
    const auto exeDir = platform::executableDir();
    if (!exeDir.empty()) {
        const std::filesystem::path bundled[] = {
            exeDir.parent_path() / "runtime" / "python" / "python.exe",
            exeDir.parent_path() / "python-runtime" / "python.exe",
        };
        for (const auto& bp : bundled) {
            if (acceptFile(bp)) return bp;
        }
    }
#ifdef FSIM_PYTHON_EXECUTABLE_HINT
    {
        std::filesystem::path hint(FSIM_PYTHON_EXECUTABLE_HINT);
        if (acceptFile(hint)) return hint;
    }
#endif
#ifdef _WIN32
    if (const std::wstring found = searchOnPathW(L"python.exe"); !found.empty()) {
        std::filesystem::path p(found);
        if (acceptFile(p)) return p;
    }
#endif
    const std::filesystem::path fallbacks[] = {
        std::filesystem::path("D:/ENV/python/3.13/python.exe"),
        std::filesystem::path("D:/ENV/msys64/ucrt64/bin/python.exe"),
        std::filesystem::path("python.exe"),
    };
    for (const auto& fb : fallbacks) {
        if (acceptFile(fb)) return fb;
    }
    return std::filesystem::path("python");
}

std::filesystem::path LivePythonRunner::resolveBuildPythonDir(const std::filesystem::path& repoRoot) {
    std::error_code ec;
    auto hasNative = [&](const std::filesystem::path& dir) {
        return !dir.empty() &&
               (std::filesystem::is_regular_file(dir / "fsim" / "_native.pyd", ec) ||
                std::filesystem::is_regular_file(dir / "fsim" / "_native.so", ec));
    };

    if (const char* envPyDir = std::getenv("FSIM_PYTHON_DIR"); envPyDir && envPyDir[0]) {
        std::filesystem::path p(envPyDir);
        if (hasNative(p)) return p;
    }
    const auto exeDir = platform::executableDir();
    if (!exeDir.empty()) {
        const auto besideExe = exeDir.parent_path() / "python";
        if (hasNative(besideExe)) return besideExe;
    }
    if (!repoRoot.empty()) {
        const auto relPy = repoRoot / "build" / "ucrt64-release" / "python";
        if (hasNative(relPy)) return relPy;
        const auto headPy = repoRoot / "build" / "ucrt64-headless" / "python";
        if (hasNative(headPy)) return headPy;
    }
    return {};
}

std::filesystem::path LivePythonRunner::resolveRunnerScript(const std::filesystem::path& repoRoot) {
    if (repoRoot.empty()) return {};
    return repoRoot / "tools" / "arena" / "scenario_runner.py";
}

std::vector<DetectedExternalEditor> LivePythonRunner::detectInstalledEditors() {
    std::vector<DetectedExternalEditor> out;
#ifdef _WIN32
    std::error_code ec;
    const std::wstring localAppData = envVarWide(L"LOCALAPPDATA");
    const std::wstring programFiles = envVarWide(L"ProgramFiles");
    const std::wstring programFilesX86 = envVarWide(L"ProgramFiles(x86)");

    auto addIfFound = [&](const char* id, const char* name, const char* defaultArgs,
                          const std::vector<std::wstring>& pathNames,
                          const std::vector<std::filesystem::path>& absCandidates) {
        std::wstring resolved;
        for (const auto& pn : pathNames) {
            resolved = searchOnPathW(pn.c_str());
            if (!resolved.empty()) break;
        }
        if (resolved.empty()) {
            for (const auto& c : absCandidates) {
                ec.clear();
                if (!c.empty() && std::filesystem::is_regular_file(c, ec)) {
                    resolved = c.wstring();
                    break;
                }
            }
        }
        if (!resolved.empty()) {
            out.push_back(DetectedExternalEditor{id, name, wideToUtf8(resolved), defaultArgs});
        }
    };

    const std::filesystem::path lad(localAppData);
    const std::filesystem::path pf(programFiles);
    const std::filesystem::path pf86(programFilesX86);

    addIfFound("vscode", "Visual Studio Code", "{dir} -g {file}:{line}",
               {L"code.cmd", L"code.exe"},
               {lad / L"Programs" / L"Microsoft VS Code" / L"Code.exe",
                pf / L"Microsoft VS Code" / L"Code.exe"});
    addIfFound("cursor", "Cursor", "{dir} -g {file}:{line}",
               {L"cursor.cmd", L"cursor.exe"},
               {lad / L"Programs" / L"cursor" / L"Cursor.exe"});
    addIfFound("antigravity", "Antigravity", "{dir} -g {file}:{line}",
               {L"antigravity.cmd", L"antigravity.exe"},
               {lad / L"Programs" / L"Antigravity" / L"Antigravity.exe"});
    addIfFound("windsurf", "Windsurf", "{dir} -g {file}:{line}",
               {L"windsurf.cmd", L"windsurf.exe"},
               {lad / L"Programs" / L"Windsurf" / L"Windsurf.exe"});

    // PyCharm (check PATH + JetBrains install folders)
    {
        std::vector<std::filesystem::path> pycCandidates;
        for (const auto& root : {pf / L"JetBrains", lad / L"Programs"}) {
            ec.clear();
            if (!root.empty() && std::filesystem::is_directory(root, ec)) {
                for (const auto& entry : std::filesystem::directory_iterator(root, ec)) {
                    if (ec) break;
                    const std::string fn = toLowerAsciiStr(entry.path().filename().string());
                    if (fn.find("pycharm") != std::string::npos) {
                        pycCandidates.push_back(entry.path() / L"bin" / L"pycharm64.exe");
                    }
                }
            }
        }
        addIfFound("pycharm", "PyCharm", "{dir} --line {line} {file}",
                   {L"pycharm64.exe", L"pycharm.cmd"}, pycCandidates);
    }

    addIfFound("sublime", "Sublime Text", "{dir} {file}:{line}",
               {L"subl.exe", L"sublime_text.exe"},
               {pf / L"Sublime Text" / L"sublime_text.exe",
                pf / L"Sublime Text 3" / L"sublime_text.exe"});
    addIfFound("zed", "Zed", "{dir} {file}:{line}",
               {L"zed.exe"},
               {lad / L"Programs" / L"Zed" / L"Zed.exe"});
    addIfFound("notepadpp", "Notepad++", "-n{line} {file}",
               {L"notepad++.exe"},
               {pf / L"Notepad++" / L"notepad++.exe",
                pf86 / L"Notepad++" / L"notepad++.exe"});
    addIfFound("notepad", "记事本 (Notepad)", "{file}",
               {L"notepad.exe"},
               {std::filesystem::path(L"C:\\Windows\\System32\\notepad.exe")});
#endif
    return out;
}

bool LivePythonRunner::browseExternalEditorExecutable(std::string& outPath) {
#ifdef _WIN32
    wchar_t fileBuf[2048] = {};
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = ::GetActiveWindow();
    ofn.lpstrFilter = L"可执行程序 (*.exe;*.cmd;*.bat)\0*.exe;*.cmd;*.bat\0所有文件 (*.*)\0*.*\0\0";
    ofn.lpstrFile = fileBuf;
    ofn.nMaxFile = static_cast<DWORD>(sizeof(fileBuf) / sizeof(fileBuf[0]));
    ofn.lpstrTitle = L"选择外部代码编辑器可执行文件";
    ofn.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
    if (::GetOpenFileNameW(&ofn)) {
        outPath = wideToUtf8(fileBuf);
        return !outPath.empty();
    }
    return false;
#else
    (void)outPath;
    return false;
#endif
}

bool LivePythonRunner::openExternalEditor(const std::filesystem::path& targetPath,
                                          std::string& launchedEditorOut,
                                          std::string& errorOut) {
    launchedEditorOut.clear();
    errorOut.clear();
    std::error_code ec;
    if (targetPath.empty() || !std::filesystem::exists(targetPath, ec)) {
        errorOut = "scenario path not found on disk: " + targetPath.string();
        return false;
    }
    const bool isDir = std::filesystem::is_directory(targetPath, ec);
    const std::filesystem::path dir = isDir ? targetPath : targetPath.parent_path();
    const std::filesystem::path file = isDir ? std::filesystem::path{} : targetPath;
    return openExternalEditorConfigured(dir, file, 1, "", "", launchedEditorOut, errorOut);
}

bool LivePythonRunner::openExternalEditorConfigured(const std::filesystem::path& targetDir,
                                                    const std::filesystem::path& activeFile,
                                                    int lineNumber,
                                                    const std::string& customEditorPath,
                                                    const std::string& customEditorArgs,
                                                    std::string& launchedEditorOut,
                                                    std::string& errorOut) {
    launchedEditorOut.clear();
    errorOut.clear();
    std::error_code ec;
    const bool hasDir = !targetDir.empty() && std::filesystem::is_directory(targetDir, ec);
    std::filesystem::path resolvedFile = activeFile;
    if (resolvedFile.empty() && hasDir) {
        const std::filesystem::path mainPy = targetDir / "main.py";
        const std::filesystem::path legacyPy = targetDir / "scenario.py";
        ec.clear();
        if (std::filesystem::is_regular_file(mainPy, ec)) resolvedFile = mainPy;
        else {
            ec.clear();
            if (std::filesystem::is_regular_file(legacyPy, ec)) resolvedFile = legacyPy;
        }
    }
    ec.clear();
    const bool hasFile = !resolvedFile.empty() && std::filesystem::is_regular_file(resolvedFile, ec);
    if (!hasDir && !hasFile) {
        errorOut = "scenario path not found on disk: " + (targetDir.empty() ? activeFile.string() : targetDir.string());
        return false;
    }

#ifdef _WIN32
    std::wstring exeW;
    std::string argsTemplate = customEditorArgs;
    if (!customEditorPath.empty()) {
        const std::wstring rawW = utf8ToWide(customEditorPath);
        const std::filesystem::path p(rawW);
        ec.clear();
        if (std::filesystem::is_regular_file(p, ec)) {
            exeW = p.wstring();
        } else {
            exeW = searchOnPathW(rawW.c_str());
        }
        if (exeW.empty()) {
            errorOut = "configured external editor not found: " + customEditorPath;
            return false;
        }
        launchedEditorOut = std::filesystem::path(exeW).stem().string();
        if (argsTemplate.empty()) {
            argsTemplate = inferDefaultArgsForExe(std::filesystem::path(exeW), hasDir, hasFile);
        }
    } else {
        const auto detected = detectInstalledEditors();
        if (detected.empty()) {
            errorOut = "no installed external editor found";
            return false;
        }
        const auto& chosen = detected.front();
        exeW = utf8ToWide(chosen.executablePath);
        launchedEditorOut = chosen.displayName;
        if (argsTemplate.empty()) {
            argsTemplate = chosen.defaultArgs;
        }
    }

    const std::wstring dirW = hasDir ? targetDir.wstring() : std::wstring{};
    const std::wstring fileW = hasFile ? resolvedFile.wstring() : std::wstring{};
    const auto argVec = expandArgTemplateW(argsTemplate, dirW, fileW, std::max(1, lineNumber));

    std::wstring argsJoined;
    for (std::size_t i = 0; i < argVec.size(); ++i) {
        if (i > 0u) argsJoined.push_back(L' ');
        argsJoined += quoteWinArg(argVec[i]);
    }

    const bool isBatch = endsWithIgnoreCaseW(exeW, L".cmd") || endsWithIgnoreCaseW(exeW, L".bat");
    DWORD flags = 0u;
    std::wstring cmdLine;
    if (isBatch) {
        cmdLine = L"cmd.exe /C " + quoteWinArg(exeW);
        if (!argsJoined.empty()) cmdLine += L" " + argsJoined;
        flags = CREATE_NO_WINDOW;
    } else {
        cmdLine = quoteWinArg(exeW);
        if (!argsJoined.empty()) cmdLine += L" " + argsJoined;
    }

    STARTUPINFOW si{};
    si.cb = sizeof(si);
    PROCESS_INFORMATION pi{};
    std::vector<wchar_t> mutableCmd(cmdLine.begin(), cmdLine.end());
    mutableCmd.push_back(L'\0');
    if (!::CreateProcessW(nullptr, mutableCmd.data(), nullptr, nullptr, FALSE, flags, nullptr, nullptr, &si, &pi)) {
        errorOut = "CreateProcessW failed launching external editor (Win32 error " + std::to_string(::GetLastError()) + ")";
        return false;
    }
    ::CloseHandle(pi.hThread);
    ::CloseHandle(pi.hProcess);
    return true;
#else
    (void)lineNumber;
    (void)customEditorPath;
    (void)customEditorArgs;
    errorOut = "external editor launcher is only implemented on Windows";
    return false;
#endif
}

bool LivePythonRunner::start(const LivePythonLaunchConfig& config, std::string& errorOut) {
    errorOut.clear();
    stop(600);

    std::error_code ec;
    const std::filesystem::path repoRoot =
        config.repoRoot.empty() ? resolveRepoRoot(config.scenariosDir) : config.repoRoot;
    const std::filesystem::path runnerScript =
        config.runnerScript.empty() ? resolveRunnerScript(repoRoot) : config.runnerScript;
    const std::filesystem::path pythonExe =
        config.pythonExecutable.empty() ? resolvePythonExecutable() : config.pythonExecutable;
    const std::filesystem::path buildPyDir =
        config.buildPythonDir.empty() ? resolveBuildPythonDir(repoRoot) : config.buildPythonDir;
    std::filesystem::path binDir =
        config.binDir.empty() ? platform::executableDir() : config.binDir;
    if (!buildPyDir.empty() &&
        (binDir.empty() || !std::filesystem::is_regular_file(binDir / "libfsim.dll", ec))) {
        const auto buildBin = buildPyDir.parent_path() / "bin";
        if (std::filesystem::is_regular_file(buildBin / "libfsim.dll", ec)) {
            binDir = buildBin;
        }
    }
    const std::filesystem::path scenariosDir =
        config.scenariosDir.empty() ? (repoRoot / "scenarios") : config.scenariosDir;

    if (!std::filesystem::is_regular_file(runnerScript, ec)) {
        errorOut = "live Python runner script not found: " + runnerScript.string();
        return false;
    }
    if (config.scenarioId.empty() && config.scriptPath.empty()) {
        errorOut = "no live scenario ID or script path specified";
        return false;
    }

    std::uint64_t actualSeed = 0u;
    if (config.seed >= 0) {
        actualSeed = static_cast<std::uint64_t>(config.seed);
    } else {
        std::random_device rd;
        const std::uint32_t hi = rd();
        const std::uint32_t lo = rd();
        actualSeed = static_cast<std::uint64_t>(((hi ^ (lo << 1u)) & 0x7FFFFFFFu) | 1u);
    }

    static std::atomic<std::uint32_t> sLaunchCounter{0u};
    const std::uint32_t seq = ++sLaunchCounter;
#ifdef _WIN32
    const unsigned long hostPid = static_cast<unsigned long>(::GetCurrentProcessId());
#else
    const unsigned long hostPid = 0ul;
#endif
    const std::string slug = sanitizeIpcSlug(config.scenarioId.empty() ? config.scriptPath.parent_path().filename().string()
                                                                       : config.scenarioId);
    char ipcBuf[64];
    std::snprintf(ipcBuf, sizeof ipcBuf, "fsim-live-%s-%lu-%u", slug.c_str(), hostPid, seq);

    const std::filesystem::path runTmpDir = std::filesystem::temp_directory_path(ec) / "fsim-live-runner";
    std::filesystem::create_directories(runTmpDir, ec);

    scenarioId_ = config.scenarioId;
    ipcName_ = ipcBuf;
    seed_ = actualSeed;
    recordingDerivedReplay_ = config.recordDerivedReplay;
    liveCarriersPath_ = runTmpDir / (ipcName_ + ".carriers.json");
    controlFilePath_ = runTmpDir / (ipcName_ + ".ctrl.jsonl");
    statusFilePath_ = runTmpDir / (ipcName_ + ".status.json");
    std::filesystem::remove(liveCarriersPath_, ec);
    std::filesystem::remove(controlFilePath_, ec);
    std::filesystem::remove(statusFilePath_, ec);

    impl_->cachedControlPort.store(0u, std::memory_order_relaxed);
    impl_->exitReported.store(false, std::memory_order_relaxed);
    impl_->resetConsole("[live-runner] 启动实时计算: " + scenarioId_ + " (seed=" + std::to_string(seed_) +
                        (recordingDerivedReplay_ ? ", 同步录制衍生回放" : "") + ")\n");

#ifdef _WIN32
    SECURITY_ATTRIBUTES sa{};
    sa.nLength = sizeof(sa);
    sa.bInheritHandle = TRUE;

    HANDLE pipeRead = nullptr;
    HANDLE pipeWrite = nullptr;
    if (!::CreatePipe(&pipeRead, &pipeWrite, &sa, 0)) {
        errorOut = "CreatePipe failed (Win32 error " + std::to_string(::GetLastError()) + ")";
        return false;
    }
    ::SetHandleInformation(pipeRead, HANDLE_FLAG_INHERIT, 0);

    HANDLE job = ::CreateJobObjectW(nullptr, nullptr);
    if (job) {
        JOBOBJECT_EXTENDED_LIMIT_INFORMATION jeli{};
        jeli.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
        ::SetInformationJobObject(job, JobObjectExtendedLimitInformation, &jeli, sizeof(jeli));
    }

    std::vector<std::wstring> args;
    args.push_back(pythonExe.wstring());
    args.push_back(L"-B");
    args.push_back(runnerScript.wstring());
    args.push_back(config.scenarioId.empty() ? config.scriptPath.wstring() : utf8ToWide(config.scenarioId));
    args.push_back(L"--scenarios-dir");
    args.push_back(scenariosDir.wstring());
    args.push_back(L"--realtime");
    args.push_back(L"--ipc-name");
    args.push_back(utf8ToWide(ipcName_));
    args.push_back(L"--live-carriers");
    args.push_back(liveCarriersPath_.wstring());
    args.push_back(L"--control-file");
    args.push_back(controlFilePath_.wstring());
    args.push_back(L"--control-port");
    args.push_back(L"0");
    args.push_back(L"--status-file");
    args.push_back(statusFilePath_.wstring());
    args.push_back(L"--seed");
    args.push_back(std::to_wstring(seed_));
    if (!buildPyDir.empty()) {
        args.push_back(L"--python-path");
        args.push_back(buildPyDir.wstring());
    }
    if (config.recordDerivedReplay) {
        args.push_back(L"--record");
    }
    if (!config.weather.empty()) {
        args.push_back(L"--weather");
        args.push_back(utf8ToWide(config.weather));
    }

    std::wstring cmdLine;
    for (std::size_t i = 0; i < args.size(); ++i) {
        if (i > 0u) cmdLine.push_back(L' ');
        cmdLine += quoteWinArg(args[i]);
    }

    std::vector<wchar_t> mutableCmd(cmdLine.begin(), cmdLine.end());
    mutableCmd.push_back(L'\0');
    std::vector<wchar_t> envBlock = buildChildEnvironmentBlock(buildPyDir, repoRoot / "python", binDir);
    const std::wstring cwdW = repoRoot.wstring();

    STARTUPINFOW si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdOutput = pipeWrite;
    si.hStdError = pipeWrite;
    si.hStdInput = ::GetStdHandle(STD_INPUT_HANDLE);

    PROCESS_INFORMATION pi{};
    const DWORD flags = CREATE_NO_WINDOW | CREATE_UNICODE_ENVIRONMENT | ABOVE_NORMAL_PRIORITY_CLASS;
    const BOOL ok = ::CreateProcessW(
        nullptr,
        mutableCmd.data(),
        nullptr,
        nullptr,
        TRUE,
        flags,
        envBlock.data(),
        cwdW.empty() ? nullptr : cwdW.c_str(),
        &si,
        &pi);

    ::CloseHandle(pipeWrite);

    if (!ok) {
        const DWORD lastErr = ::GetLastError();
        ::CloseHandle(pipeRead);
        if (job) ::CloseHandle(job);
        errorOut = "failed to spawn Python scenario runner '" + pythonExe.string() +
                   "' (Win32 error " + std::to_string(lastErr) + ")";
        impl_->setConsoleNote("[error] " + errorOut, true);
        return false;
    }

    disableWindowsPowerThrottling(pi.hProcess);
    if (job) {
        ::AssignProcessToJobObject(job, pi.hProcess);
    }
    ::CloseHandle(pi.hThread);

    impl_->processHandle = pi.hProcess;
    impl_->jobHandle = job;
    {
        std::lock_guard<std::mutex> lk(impl_->pipeMutex);
        impl_->pipeReadHandle = pipeRead;
        impl_->readerWinThreadHandle = nullptr;
    }
    impl_->stopReader.store(false, std::memory_order_release);
    impl_->started.store(true, std::memory_order_relaxed);

    impl_->readerThread = std::thread([implPtr = impl_.get(), pipe = pipeRead]() {
        HANDLE winThread = nullptr;
        ::DuplicateHandle(
            ::GetCurrentProcess(),
            ::GetCurrentThread(),
            ::GetCurrentProcess(),
            &winThread,
            THREAD_ALL_ACCESS,
            FALSE,
            0);
        {
            std::lock_guard<std::mutex> lk(implPtr->pipeMutex);
            implPtr->readerWinThreadHandle = winThread;
        }
        struct ThreadHandleGuard {
            LivePythonRunner::Impl* impl;
            ~ThreadHandleGuard() {
                HANDLE h = nullptr;
                {
                    std::lock_guard<std::mutex> lk(impl->pipeMutex);
                    h = impl->readerWinThreadHandle;
                    impl->readerWinThreadHandle = nullptr;
                }
                if (h) ::CloseHandle(h);
            }
        } threadGuard{implPtr};

        char buf[1024];
        while (!implPtr->stopReader.load(std::memory_order_acquire)) {
            DWORD avail = 0u;
            if (!::PeekNamedPipe(pipe, nullptr, 0u, nullptr, &avail, nullptr)) {
                break; // Pipe closed / broken
            }
            if (avail == 0u) {
                std::unique_lock<std::mutex> lk(implPtr->pipeMutex);
                implPtr->readerStopCv.wait_for(lk, std::chrono::milliseconds(15), [&] {
                    return implPtr->stopReader.load(std::memory_order_acquire);
                });
                continue;
            }
            const DWORD toRead = std::min<DWORD>(static_cast<DWORD>(sizeof buf), avail);
            DWORD bytesRead = 0u;
            if (!::ReadFile(pipe, buf, toRead, &bytesRead, nullptr) || bytesRead == 0u) {
                break;
            }
            implPtr->appendConsole(buf, static_cast<std::size_t>(bytesRead));
        }
    });

    LOG_INFO("app") << "live Python runner spawned: scenario='" << scenarioId_
                    << "' ipc='" << ipcName_ << "' seed=" << seed_
                    << " record=" << (recordingDerivedReplay_ ? "true" : "false")
                    << " python='" << pythonExe.string() << "'";
    return true;
#else
    errorOut = "LivePythonRunner is only implemented on Windows";
    return false;
#endif
}

void LivePythonRunner::stop(int gracefulTimeoutMs) {
#ifdef _WIN32
    const bool keepSyncWait = recordingDerivedReplay_;
    HANDLE procToReap = nullptr;
    HANDLE jobToReap = nullptr;
    if (impl_->processHandle) {
        // Send graceful stop command over both control-file and TCP so `--record` flushes cleanly.
        const bool wasAlive = (::WaitForSingleObject(impl_->processHandle, 0) == WAIT_TIMEOUT);
        if (wasAlive) {
            (void)sendControlJson(R"({"cmd":"stop"})", nullptr);
            const DWORD fullWaitMs = static_cast<DWORD>(std::clamp(gracefulTimeoutMs, 100, 3000));
            const DWORD syncWaitMs = keepSyncWait ? fullWaitMs : std::min<DWORD>(fullWaitMs, 40u);
            if (::WaitForSingleObject(impl_->processHandle, syncWaitMs) == WAIT_TIMEOUT) {
                if (keepSyncWait) {
                    if (impl_->jobHandle) {
                        ::TerminateJobObject(impl_->jobHandle, 1u);
                    } else {
                        ::TerminateProcess(impl_->processHandle, 1u);
                    }
                    ::WaitForSingleObject(impl_->processHandle, 500u);
                } else {
                    // Hand off slow World teardown to a background reaper so restarting a live
                    // scenario never freezes the Vulkan render loop for 400-900 ms.
                    procToReap = impl_->processHandle;
                    jobToReap = impl_->jobHandle;
                    impl_->processHandle = nullptr;
                    impl_->jobHandle = nullptr;
                    const DWORD remWaitMs = fullWaitMs > syncWaitMs ? (fullWaitMs - syncWaitMs) : 200u;
                    std::thread([procToReap, jobToReap, remWaitMs]() {
                        if (::WaitForSingleObject(procToReap, remWaitMs) == WAIT_TIMEOUT) {
                            if (jobToReap) ::TerminateJobObject(jobToReap, 1u);
                            else ::TerminateProcess(procToReap, 1u);
                            ::WaitForSingleObject(procToReap, 500u);
                        }
                        ::CloseHandle(procToReap);
                        if (jobToReap) ::CloseHandle(jobToReap);
                    }).detach();
                }
            }
        }
        if (impl_->processHandle) {
            ::CloseHandle(impl_->processHandle);
            impl_->processHandle = nullptr;
        }
    }
    if (impl_->jobHandle) {
        ::CloseHandle(impl_->jobHandle);
        impl_->jobHandle = nullptr;
    }

    // Wake the pipe reader thread and cancel any pending synchronous ReadFile before joining so
    // an inherited write-end handle can NEVER deadlock the Viewer frame loop on stop().
    impl_->stopReader.store(true, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lk(impl_->pipeMutex);
        impl_->readerStopCv.notify_all();
        if (impl_->pipeReadHandle) {
            ::CancelIoEx(impl_->pipeReadHandle, nullptr);
        }
        if (impl_->readerWinThreadHandle) {
            ::CancelSynchronousIo(impl_->readerWinThreadHandle);
        }
    }
    if (impl_->readerThread.joinable()) {
        impl_->readerThread.join();
    }
    {
        std::lock_guard<std::mutex> lk(impl_->pipeMutex);
        if (impl_->pipeReadHandle) {
            ::CloseHandle(impl_->pipeReadHandle);
            impl_->pipeReadHandle = nullptr;
        }
    }
#else
    (void)gracefulTimeoutMs;
#endif
    impl_->started.store(false, std::memory_order_relaxed);
    impl_->cachedControlPort.store(0u, std::memory_order_relaxed);

    std::error_code ec;
    if (!liveCarriersPath_.empty()) std::filesystem::remove(liveCarriersPath_, ec);
    if (!controlFilePath_.empty()) std::filesystem::remove(controlFilePath_, ec);
    if (!statusFilePath_.empty()) std::filesystem::remove(statusFilePath_, ec);
    liveCarriersPath_.clear();
    controlFilePath_.clear();
    statusFilePath_.clear();
    recordingDerivedReplay_ = false;
}

bool LivePythonRunner::isRunning() const {
#ifdef _WIN32
    if (!impl_->processHandle) return false;
    return ::WaitForSingleObject(impl_->processHandle, 0) == WAIT_TIMEOUT;
#else
    return false;
#endif
}

bool LivePythonRunner::checkExited(int* exitCodeOut) {
#ifdef _WIN32
    if (!impl_->started.load(std::memory_order_relaxed) || !impl_->processHandle) return false;
    if (impl_->exitReported.load(std::memory_order_relaxed)) return false;
    if (::WaitForSingleObject(impl_->processHandle, 0) != WAIT_OBJECT_0) return false;

    DWORD code = 0u;
    ::GetExitCodeProcess(impl_->processHandle, &code);
    if (exitCodeOut) *exitCodeOut = static_cast<int>(code);
    impl_->exitReported.store(true, std::memory_order_relaxed);
    if (code != 0u) {
        impl_->setConsoleNote("[live-runner] 进程已退出 (exit=" + std::to_string(code) + ")", true);
    }
    return true;
#else
    (void)exitCodeOut;
    return false;
#endif
}

std::uint16_t LivePythonRunner::controlPort() const {
    const std::uint16_t cached = impl_->cachedControlPort.load(std::memory_order_relaxed);
    if (cached != 0u) return cached;
    const std::uint16_t discovered = readControlPortFromStatusFile(statusFilePath_);
    if (discovered != 0u) {
        impl_->cachedControlPort.store(discovered, std::memory_order_relaxed);
    }
    return discovered;
}

bool LivePythonRunner::sendControlJson(const std::string& jsonLine, std::string* replyJsonOut) {
    if (!isRunning()) return false;
#ifdef _WIN32
    const std::uint16_t port = controlPort();
    if (port != 0u && sendTcpJsonLine(port, jsonLine, replyJsonOut)) {
        return true;
    }
#endif
    if (controlFilePath_.empty()) return false;
    try {
        std::ofstream out(controlFilePath_, std::ios::binary | std::ios::app);
        if (!out) return false;
        out << jsonLine;
        if (jsonLine.empty() || jsonLine.back() != '\n') out << '\n';
        out.flush();
        if (replyJsonOut) *replyJsonOut = R"({"ok":true,"queued":true})";
        return true;
    } catch (...) {
        return false;
    }
}

bool LivePythonRunner::pollConsole(std::uint64_t& seenRevision, std::string& textOut, bool& isErrorOut) const {
    std::lock_guard<std::mutex> lk(impl_->consoleMutex);
    if (impl_->consoleRevision == seenRevision) return false;
    seenRevision = impl_->consoleRevision;
    textOut = impl_->consoleText;
    isErrorOut = impl_->consoleIsError;
    return true;
}

void LivePythonRunner::consoleSnapshot(std::string& textOut, bool& isErrorOut) const {
    std::lock_guard<std::mutex> lk(impl_->consoleMutex);
    textOut = impl_->consoleText;
    isErrorOut = impl_->consoleIsError;
}

} // namespace fsim::app
