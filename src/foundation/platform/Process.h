#pragma once

// Operating-system child process launch and supervision (HC-27; design rule 5.2).
// Keeps all OS process headers (<windows.h>, <spawn.h>, <sys/wait.h>) inside foundation/platform.

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace fsim::platform {

/// Owned child process launched with inherited standard output/error and no console window on Windows.
class ChildProcess {
public:
    ChildProcess();
    ~ChildProcess();

    ChildProcess(const ChildProcess&) = delete;
    ChildProcess& operator=(const ChildProcess&) = delete;
    ChildProcess(ChildProcess&&) noexcept;
    ChildProcess& operator=(ChildProcess&&) noexcept;

    /// Launch `program` with `arguments`. Returns false on launch failure without leaking handles (HC-29).
    bool start(const std::filesystem::path& program, const std::vector<std::string>& arguments);

    /// True while the child is running; once it exits, writes `exitCode` and releases the OS handle.
    bool alive(int& exitCode) noexcept;

    /// Wait up to `seconds` for the child to exit cleanly, terminating it if still alive.
    /// Returns true if the child had already exited or exited within `seconds`, false if forcefully ended.
    bool finish(double seconds) noexcept;

    /// Release any held OS handle without waiting (HC-29).
    void release() noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace fsim::platform
