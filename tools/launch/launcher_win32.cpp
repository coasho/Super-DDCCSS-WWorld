// Super-DDCCSS-WWorld.exe - native zero-DLL root GUI launcher for standalone Windows packages.
// Prepends `<root>\bin` to PATH and forwards all command-line arguments directly to
// `<root>\bin\flightsim-viewer.exe` with no console flash.

#ifdef _WIN32

#ifndef UNICODE
#    define UNICODE
#endif
#ifndef _UNICODE
#    define _UNICODE
#endif
#ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#endif

#include <windows.h>

#include <cwchar>
#include <string>
#include <vector>

namespace {

/// Strip argv[0] from the raw Win32 command line, preserving all trailing arguments verbatim.
const wchar_t* skipArgv0(const wchar_t* cmdLine) noexcept {
    if (!cmdLine) return L"";
    const wchar_t* p = cmdLine;
    while (*p == L' ' || *p == L'\t') ++p;
    if (*p == L'"') {
        ++p;
        while (*p && *p != L'"') ++p;
        if (*p == L'"') ++p;
    } else {
        while (*p && *p != L' ' && *p != L'\t') ++p;
    }
    while (*p == L' ' || *p == L'\t') ++p;
    return p;
}

std::wstring moduleDirectory() {
    std::vector<wchar_t> buf(MAX_PATH, L'\0');
    for (;;) {
        const DWORD n = ::GetModuleFileNameW(nullptr, buf.data(), static_cast<DWORD>(buf.size()));
        if (n == 0) return L"";
        if (n < buf.size() - 1u) {
            std::wstring path(buf.data(), n);
            const std::size_t slash = path.find_last_of(L"\\/");
            return slash == std::wstring::npos ? L"" : path.substr(0, slash);
        }
        buf.resize(buf.size() * 2u, L'\0');
    }
}

void prependDirToPath(const std::wstring& dir) {
    if (dir.empty()) return;
    const DWORD need = ::GetEnvironmentVariableW(L"PATH", nullptr, 0);
    std::wstring cur;
    if (need > 0) {
        cur.resize(need, L'\0');
        const DWORD got = ::GetEnvironmentVariableW(L"PATH", cur.data(), need);
        cur.resize(got);
    }
    std::wstring updated = dir;
    if (!cur.empty()) {
        updated.push_back(L';');
        updated += cur;
    }
    ::SetEnvironmentVariableW(L"PATH", updated.c_str());
}

} // namespace

int WINAPI wWinMain(HINSTANCE, HINSTANCE, PWSTR, int nShowCmd) {
    const std::wstring rootDir = moduleDirectory();
    if (rootDir.empty()) {
        ::MessageBoxW(nullptr, L"无法获取程序安装目录。", L"Super-DDCCSS-WWorld", MB_OK | MB_ICONERROR);
        return 1;
    }

    const std::wstring binDir = rootDir + L"\\bin";
    const std::wstring viewerExe = binDir + L"\\flightsim-viewer.exe";
    const DWORD attrs = ::GetFileAttributesW(viewerExe.c_str());
    if (attrs == INVALID_FILE_ATTRIBUTES || (attrs & FILE_ATTRIBUTE_DIRECTORY) != 0) {
        const std::wstring msg =
            L"未找到主程序：\n" + viewerExe + L"\n\n请确认压缩包已完整解压且未单独移动 Super-DDCCSS-WWorld.exe。";
        ::MessageBoxW(nullptr, msg.c_str(), L"Super-DDCCSS-WWorld", MB_OK | MB_ICONERROR);
        return 1;
    }

    prependDirToPath(binDir);

    const wchar_t* restArgs = skipArgv0(::GetCommandLineW());
    std::wstring childCmd = L"\"" + viewerExe + L"\"";
    if (restArgs && *restArgs) {
        childCmd.push_back(L' ');
        childCmd += restArgs;
    }

    STARTUPINFOW si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESHOWWINDOW;
    si.wShowWindow = static_cast<WORD>(nShowCmd);
    PROCESS_INFORMATION pi{};

    std::vector<wchar_t> mutableCmd(childCmd.begin(), childCmd.end());
    mutableCmd.push_back(L'\0');

    if (!::CreateProcessW(viewerExe.c_str(), mutableCmd.data(), nullptr, nullptr, FALSE,
                          0, nullptr, rootDir.c_str(), &si, &pi)) {
        const DWORD err = ::GetLastError();
        const std::wstring msg =
            L"启动主程序失败（错误码 " + std::to_wstring(err) + L"）：\n" + viewerExe;
        ::MessageBoxW(nullptr, msg.c_str(), L"Super-DDCCSS-WWorld", MB_OK | MB_ICONERROR);
        return 1;
    }

    ::CloseHandle(pi.hThread);
    ::CloseHandle(pi.hProcess);
    return 0;
}

#else

int main() { return 0; }

#endif
