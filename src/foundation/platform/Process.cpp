#include "foundation/platform/Process.h"

#include <chrono>
#include <cstdio>
#include <thread>

#ifdef _WIN32
#    ifndef NOMINMAX
#        define NOMINMAX
#    endif
#    include <windows.h>
#    include <io.h>
#else
#    include <csignal>
#    include <spawn.h>
#    include <sys/wait.h>
#    include <unistd.h>
extern char** environ;
#endif

namespace fsim::platform {

namespace {

#ifdef _WIN32
/// One argument quoted as CommandLineToArgvW reads it back.
std::wstring quoted(const std::string& argument) {
    const std::wstring a = std::filesystem::path(argument).wstring();
    if (!a.empty() && a.find_first_of(L" \t\n\v\"") == std::wstring::npos) return a;
    std::wstring out = L"\"";
    for (auto it = a.begin();; ++it) {
        std::size_t backslashes = 0;
        while (it != a.end() && *it == L'\\') {
            ++it;
            ++backslashes;
        }
        if (it == a.end()) {
            out.append(backslashes * 2, L'\\');
            break;
        }
        if (*it == L'"')
            out.append(backslashes * 2 + 1, L'\\');
        else
            out.append(backslashes, L'\\');
        out.push_back(*it);
    }
    out.push_back(L'"');
    return out;
}

/// A standard stream's handle as the C runtime has it now, made inheritable so child logs follow parent logs.
HANDLE inheritable(FILE* stream) {
    const intptr_t h = _get_osfhandle(_fileno(stream));
    if (h == -1 || h == -2) return nullptr;
    const auto handle = reinterpret_cast<HANDLE>(h);
    SetHandleInformation(handle, HANDLE_FLAG_INHERIT, HANDLE_FLAG_INHERIT);
    return handle;
}
#endif

} // namespace

struct ChildProcess::Impl {
#ifdef _WIN32
    PROCESS_INFORMATION info{};
#else
    pid_t pid = 0;
#endif
    bool running = false;

    void release() noexcept {
#ifdef _WIN32
        if (info.hProcess) {
            CloseHandle(info.hProcess);
            info.hProcess = nullptr;
        }
        if (info.hThread) {
            CloseHandle(info.hThread);
            info.hThread = nullptr;
        }
#endif
    }

    bool start(const std::filesystem::path& program, const std::vector<std::string>& arguments) {
        release();
        running = false;
#ifdef _WIN32
        std::wstring command = quoted(program.string());
        for (const auto& a : arguments) command += L" " + quoted(a);
        STARTUPINFOW si{};
        si.cb = sizeof si;
        si.dwFlags = STARTF_USESTDHANDLES;
        si.hStdInput = nullptr;
        si.hStdOutput = inheritable(stdout);
        si.hStdError = inheritable(stderr);
        if (!CreateProcessW(program.wstring().c_str(), command.data(), nullptr, nullptr, TRUE, CREATE_NO_WINDOW,
                            nullptr, nullptr, &si, &info)) {
            info = {};
            return false;
        }
        CloseHandle(info.hThread);
        info.hThread = nullptr;
#else
        std::vector<std::string> args{program.string()};
        args.insert(args.end(), arguments.begin(), arguments.end());
        std::vector<char*> argv;
        argv.reserve(args.size() + 1);
        for (auto& a : args) argv.push_back(a.data());
        argv.push_back(nullptr);
        if (posix_spawn(&pid, args.front().c_str(), nullptr, nullptr, argv.data(), environ) != 0) {
            pid = 0;
            return false;
        }
#endif
        running = true;
        return true;
    }

    bool alive(int& exitCode) noexcept {
        if (!running) return false;
#ifdef _WIN32
        if (WaitForSingleObject(info.hProcess, 0) == WAIT_TIMEOUT) return true;
        DWORD code = 0;
        GetExitCodeProcess(info.hProcess, &code);
        exitCode = static_cast<int>(code);
#else
        int status = 0;
        if (waitpid(pid, &status, WNOHANG) == 0) return true;
        exitCode = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
#endif
        running = false;
        release();
        return false;
    }

    bool finish(double seconds) noexcept {
        if (!running) {
            release();
            return true;
        }
        bool exited = true;
#ifdef _WIN32
        const DWORD waitMs = seconds > 0.0 ? static_cast<DWORD>(seconds * 1000.0) : 0u;
        if (WaitForSingleObject(info.hProcess, waitMs) != WAIT_OBJECT_0) {
            TerminateProcess(info.hProcess, 1);
            WaitForSingleObject(info.hProcess, 2000);
            exited = false;
        }
#else
        int exitCode = 0;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
        while (alive(exitCode) && std::chrono::steady_clock::now() < deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        if (running) {
            kill(pid, SIGKILL);
            waitpid(pid, nullptr, 0);
            exited = false;
        }
#endif
        running = false;
        release();
        return exited;
    }

    ~Impl() { finish(0.0); }
};

ChildProcess::ChildProcess() : impl_(std::make_unique<Impl>()) {}
ChildProcess::~ChildProcess() = default;
ChildProcess::ChildProcess(ChildProcess&&) noexcept = default;
ChildProcess& ChildProcess::operator=(ChildProcess&&) noexcept = default;

bool ChildProcess::start(const std::filesystem::path& program, const std::vector<std::string>& arguments) {
    return impl_ && impl_->start(program, arguments);
}

bool ChildProcess::alive(int& exitCode) noexcept {
    return impl_ && impl_->alive(exitCode);
}

bool ChildProcess::finish(double seconds) noexcept {
    return !impl_ || impl_->finish(seconds);
}

void ChildProcess::release() noexcept {
    if (impl_) impl_->release();
}

} // namespace fsim::platform
