#include "foundation/platform/CrashHandler.h"

#include "foundation/platform/Paths.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <dbghelp.h>
#endif

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>

namespace fsim::platform {

namespace {

std::filesystem::path g_dumpDir;
bool g_installed = false;
#ifdef _WIN32
DWORD g_mainThreadId = 0;
std::atomic<bool> g_inCrashHandler{false};

// dbghelp is loaded lazily: the DLL ships with Windows and is not linked at build time.
using MiniDumpWriteDumpFn = BOOL(WINAPI*)(HANDLE, DWORD, HANDLE, MINIDUMP_TYPE, PMINIDUMP_EXCEPTION_INFORMATION,
                                          PMINIDUMP_USER_STREAM_INFORMATION, PMINIDUMP_CALLBACK_INFORMATION);
using SymSetOptionsFn = DWORD(WINAPI*)(DWORD);
using SymInitializeFn = BOOL(WINAPI*)(HANDLE, PCSTR, BOOL);
using SymCleanupFn = BOOL(WINAPI*)(HANDLE);
using StackWalk64Fn = BOOL(WINAPI*)(DWORD, HANDLE, HANDLE, LPSTACKFRAME64, PVOID, PREAD_PROCESS_MEMORY_ROUTINE64,
                                    PFUNCTION_TABLE_ACCESS_ROUTINE64, PGET_MODULE_BASE_ROUTINE64,
                                    PTRANSLATE_ADDRESS_ROUTINE64);
using SymFunctionTableAccess64Fn = PVOID(WINAPI*)(HANDLE, DWORD64);
using SymGetModuleBase64Fn = DWORD64(WINAPI*)(HANDLE, DWORD64);
using SymFromAddrFn = BOOL(WINAPI*)(HANDLE, DWORD64, PDWORD64, PSYMBOL_INFO);
using SymGetLineFromAddr64Fn = BOOL(WINAPI*)(HANDLE, DWORD64, PDWORD, PIMAGEHLP_LINE64);

template <typename Fn>
Fn loadProc(HMODULE mod, const char* name) noexcept {
    if (!mod) return nullptr;
    const FARPROC proc = GetProcAddress(mod, name);
    Fn fn = nullptr;
    static_assert(sizeof(proc) == sizeof(fn), "function pointer sizes");
    std::memcpy(&fn, &proc, sizeof(fn));
    return fn;
}

const char* exceptionCodeName(DWORD code) noexcept {
    switch (code) {
    case EXCEPTION_ACCESS_VIOLATION:         return "EXCEPTION_ACCESS_VIOLATION";
    case EXCEPTION_ARRAY_BOUNDS_EXCEEDED:    return "EXCEPTION_ARRAY_BOUNDS_EXCEEDED";
    case EXCEPTION_BREAKPOINT:               return "EXCEPTION_BREAKPOINT";
    case EXCEPTION_DATATYPE_MISALIGNMENT:    return "EXCEPTION_DATATYPE_MISALIGNMENT";
    case EXCEPTION_FLT_DENORMAL_OPERAND:     return "EXCEPTION_FLT_DENORMAL_OPERAND";
    case EXCEPTION_FLT_DIVIDE_BY_ZERO:       return "EXCEPTION_FLT_DIVIDE_BY_ZERO";
    case EXCEPTION_FLT_INEXACT_RESULT:       return "EXCEPTION_FLT_INEXACT_RESULT";
    case EXCEPTION_FLT_INVALID_OPERATION:    return "EXCEPTION_FLT_INVALID_OPERATION";
    case EXCEPTION_FLT_OVERFLOW:             return "EXCEPTION_FLT_OVERFLOW";
    case EXCEPTION_FLT_STACK_CHECK:          return "EXCEPTION_FLT_STACK_CHECK";
    case EXCEPTION_FLT_UNDERFLOW:            return "EXCEPTION_FLT_UNDERFLOW";
    case EXCEPTION_ILLEGAL_INSTRUCTION:      return "EXCEPTION_ILLEGAL_INSTRUCTION";
    case EXCEPTION_IN_PAGE_ERROR:            return "EXCEPTION_IN_PAGE_ERROR";
    case EXCEPTION_INT_DIVIDE_BY_ZERO:       return "EXCEPTION_INT_DIVIDE_BY_ZERO";
    case EXCEPTION_INT_OVERFLOW:             return "EXCEPTION_INT_OVERFLOW";
    case EXCEPTION_INVALID_DISPOSITION:      return "EXCEPTION_INVALID_DISPOSITION";
    case EXCEPTION_NONCONTINUABLE_EXCEPTION: return "EXCEPTION_NONCONTINUABLE_EXCEPTION";
    case EXCEPTION_PRIV_INSTRUCTION:         return "EXCEPTION_PRIV_INSTRUCTION";
    case EXCEPTION_STACK_OVERFLOW:           return "EXCEPTION_STACK_OVERFLOW";
    case 0xC0000374u:                        return "STATUS_HEAP_CORRUPTION";
    case 0xC0000409u:                        return "STATUS_STACK_BUFFER_OVERRUN";
    case 0xE06D7363u:                        return "CPP_MSVC_EXCEPTION";
    default:                                 return "UNKNOWN_EXCEPTION";
    }
}

void writeRawText(HANDLE file, const char* text) noexcept {
    if (file == INVALID_HANDLE_VALUE || !text) return;
    const DWORD len = static_cast<DWORD>(std::strlen(text));
    if (len == 0) return;
    DWORD written = 0;
    WriteFile(file, text, len, &written, nullptr);
}

void formatModuleAndRva(std::uintptr_t addr, char* outBuf, std::size_t outSize) noexcept {
    HMODULE mod = nullptr;
    if (GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                           reinterpret_cast<LPCSTR>(addr), &mod) && mod) {
        char modPath[MAX_PATH] = {};
        if (GetModuleFileNameA(mod, modPath, MAX_PATH) > 0) {
            const char* baseName = modPath;
            for (const char* p = modPath; *p; ++p) {
                if (*p == '\\' || *p == '/') baseName = p + 1;
            }
            const auto baseAddr = reinterpret_cast<std::uintptr_t>(mod);
            const auto rva = addr >= baseAddr ? (addr - baseAddr) : 0u;
            std::snprintf(outBuf, outSize, "%s+0x%llx (base=0x%016llx)",
                          baseName,
                          static_cast<unsigned long long>(rva),
                          static_cast<unsigned long long>(baseAddr));
            return;
        }
    }
    std::snprintf(outBuf, outSize, "<unknown-module>");
}

void writeTextCrashReport(const std::filesystem::path& reportPath,
                          EXCEPTION_POINTERS* info,
                          HMODULE dbghelp,
                          const char* localStamp,
                          const char* utcStamp,
                          const char* exePath) noexcept {
    HANDLE f = CreateFileW(reportPath.wstring().c_str(), GENERIC_WRITE, FILE_SHARE_READ, nullptr,
                           CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (f == INVALID_HANDLE_VALUE) return;

    const DWORD pid = GetCurrentProcessId();
    const DWORD tid = GetCurrentThreadId();
    const bool isMain = (g_mainThreadId != 0 && tid == g_mainThreadId);

    char line[1024];
    std::snprintf(line, sizeof line,
                  "=== Super-DDCCSS-WWorld Native Crash Report ===\n"
                  "UTC:           %s\n"
                  "Local:         %s\n"
                  "Executable:    %s\n"
                  "PID:           %lu\n"
                  "Crash TID:     %lu (mainThread=%s, mainTID=%lu)\n",
                  utcStamp, localStamp, exePath ? exePath : "",
                  static_cast<unsigned long>(pid),
                  static_cast<unsigned long>(tid),
                  isMain ? "YES" : "NO (background worker thread)",
                  static_cast<unsigned long>(g_mainThreadId));
    writeRawText(f, line);

    if (info && info->ExceptionRecord) {
        const EXCEPTION_RECORD* er = info->ExceptionRecord;
        const auto excAddr = reinterpret_cast<std::uintptr_t>(er->ExceptionAddress);
        char modInfo[384] = {};
        formatModuleAndRva(excAddr, modInfo, sizeof modInfo);
        std::snprintf(line, sizeof line,
                      "ExceptionCode: 0x%08lx (%s)\n"
                      "ExceptionAddr: 0x%016llx [%s]\n"
                      "ExceptionFlags:0x%08lx  NumParams=%lu\n",
                      static_cast<unsigned long>(er->ExceptionCode),
                      exceptionCodeName(er->ExceptionCode),
                      static_cast<unsigned long long>(excAddr),
                      modInfo,
                      static_cast<unsigned long>(er->ExceptionFlags),
                      static_cast<unsigned long>(er->NumberParameters));
        writeRawText(f, line);

        if ((er->ExceptionCode == EXCEPTION_ACCESS_VIOLATION || er->ExceptionCode == EXCEPTION_IN_PAGE_ERROR) &&
            er->NumberParameters >= 2) {
            const ULONG_PTR op = er->ExceptionInformation[0];
            const ULONG_PTR faultAddr = er->ExceptionInformation[1];
            const char* opName = (op == 0) ? "READ" : (op == 1 ? "WRITE" : (op == 8 ? "DEP_EXEC" : "OTHER"));
            std::snprintf(line, sizeof line,
                          "AccessFault:   %s at 0x%016llx\n",
                          opName, static_cast<unsigned long long>(faultAddr));
            writeRawText(f, line);
        }
    }

#if defined(_M_X64) || defined(__x86_64__)
    if (info && info->ContextRecord) {
        const CONTEXT* ctx = info->ContextRecord;
        std::snprintf(line, sizeof line,
                      "\n--- Registers (x86_64) ---\n"
                      "RIP=0x%016llx  RSP=0x%016llx  RBP=0x%016llx  EFLAGS=0x%08lx\n"
                      "RAX=0x%016llx  RBX=0x%016llx  RCX=0x%016llx  RDX=0x%016llx\n"
                      "RSI=0x%016llx  RDI=0x%016llx  R8 =0x%016llx  R9 =0x%016llx\n"
                      "R10=0x%016llx  R11=0x%016llx  R12=0x%016llx  R13=0x%016llx\n"
                      "R14=0x%016llx  R15=0x%016llx\n",
                      static_cast<unsigned long long>(ctx->Rip),
                      static_cast<unsigned long long>(ctx->Rsp),
                      static_cast<unsigned long long>(ctx->Rbp),
                      static_cast<unsigned long>(ctx->EFlags),
                      static_cast<unsigned long long>(ctx->Rax),
                      static_cast<unsigned long long>(ctx->Rbx),
                      static_cast<unsigned long long>(ctx->Rcx),
                      static_cast<unsigned long long>(ctx->Rdx),
                      static_cast<unsigned long long>(ctx->Rsi),
                      static_cast<unsigned long long>(ctx->Rdi),
                      static_cast<unsigned long long>(ctx->R8),
                      static_cast<unsigned long long>(ctx->R9),
                      static_cast<unsigned long long>(ctx->R10),
                      static_cast<unsigned long long>(ctx->R11),
                      static_cast<unsigned long long>(ctx->R12),
                      static_cast<unsigned long long>(ctx->R13),
                      static_cast<unsigned long long>(ctx->R14),
                      static_cast<unsigned long long>(ctx->R15));
        writeRawText(f, line);

        writeRawText(f, "\n--- Stack Trace (StackWalk64) ---\n");
        const auto symSetOptions = loadProc<SymSetOptionsFn>(dbghelp, "SymSetOptions");
        const auto symInit = loadProc<SymInitializeFn>(dbghelp, "SymInitialize");
        const auto symCleanup = loadProc<SymCleanupFn>(dbghelp, "SymCleanup");
        const auto stackWalk64 = loadProc<StackWalk64Fn>(dbghelp, "StackWalk64");
        const auto symFuncTable = loadProc<SymFunctionTableAccess64Fn>(dbghelp, "SymFunctionTableAccess64");
        const auto symModBase = loadProc<SymGetModuleBase64Fn>(dbghelp, "SymGetModuleBase64");
        const auto symFromAddr = loadProc<SymFromAddrFn>(dbghelp, "SymFromAddr");
        const auto symGetLine = loadProc<SymGetLineFromAddr64Fn>(dbghelp, "SymGetLineFromAddr64");

        HANDLE proc = GetCurrentProcess();
        HANDLE thread = GetCurrentThread();
        bool symsReady = false;
        if (symSetOptions && symInit) {
            symSetOptions(SYMOPT_UNDNAME | SYMOPT_DEFERRED_LOADS | SYMOPT_LOAD_LINES);
            symsReady = (symInit(proc, nullptr, TRUE) != FALSE);
        }

        if (stackWalk64 && symFuncTable && symModBase) {
            CONTEXT walkCtx = *ctx;
            STACKFRAME64 frame{};
            frame.AddrPC.Offset = walkCtx.Rip;
            frame.AddrPC.Mode = AddrModeFlat;
            frame.AddrFrame.Offset = walkCtx.Rbp;
            frame.AddrFrame.Mode = AddrModeFlat;
            frame.AddrStack.Offset = walkCtx.Rsp;
            frame.AddrStack.Mode = AddrModeFlat;

            for (int depth = 0; depth < 48; ++depth) {
                if (!stackWalk64(IMAGE_FILE_MACHINE_AMD64, proc, thread, &frame, &walkCtx,
                                 nullptr, symFuncTable, symModBase, nullptr)) {
                    break;
                }
                if (frame.AddrPC.Offset == 0) break;

                const auto pc = static_cast<std::uintptr_t>(frame.AddrPC.Offset);
                char modInfo[384] = {};
                formatModuleAndRva(pc, modInfo, sizeof modInfo);

                char symPart[384] = {};
                if (symsReady && symFromAddr) {
                    alignas(SYMBOL_INFO) unsigned char symBuf[sizeof(SYMBOL_INFO) + 256] = {};
                    auto* sym = reinterpret_cast<SYMBOL_INFO*>(symBuf);
                    sym->SizeOfStruct = sizeof(SYMBOL_INFO);
                    sym->MaxNameLen = 255;
                    DWORD64 disp = 0;
                    if (symFromAddr(proc, frame.AddrPC.Offset, &disp, sym)) {
                        IMAGEHLP_LINE64 lineInfo{};
                        lineInfo.SizeOfStruct = sizeof(lineInfo);
                        DWORD lineDisp = 0;
                        if (symGetLine && symGetLine(proc, frame.AddrPC.Offset, &lineDisp, &lineInfo) && lineInfo.FileName) {
                            std::snprintf(symPart, sizeof symPart, "  %s+0x%llx (%s:%lu)",
                                          sym->Name, static_cast<unsigned long long>(disp),
                                          lineInfo.FileName, static_cast<unsigned long>(lineInfo.LineNumber));
                        } else {
                            std::snprintf(symPart, sizeof symPart, "  %s+0x%llx",
                                          sym->Name, static_cast<unsigned long long>(disp));
                        }
                    }
                }
                std::snprintf(line, sizeof line, "  #%02d 0x%016llx  %s%s\n",
                              depth, static_cast<unsigned long long>(pc), modInfo, symPart);
                writeRawText(f, line);
                if (frame.AddrPC.Offset == frame.AddrReturn.Offset) break;
            }
        } else {
            void* frames[48] = {};
            const USHORT captured = CaptureStackBackTrace(0, 48, frames, nullptr);
            for (USHORT i = 0; i < captured; ++i) {
                const auto pc = reinterpret_cast<std::uintptr_t>(frames[i]);
                char modInfo[384] = {};
                formatModuleAndRva(pc, modInfo, sizeof modInfo);
                std::snprintf(line, sizeof line, "  #%02u 0x%016llx  %s\n",
                              static_cast<unsigned>(i), static_cast<unsigned long long>(pc), modInfo);
                writeRawText(f, line);
            }
        }
        if (symsReady && symCleanup) {
            symCleanup(proc);
        }
    }
#endif

    FlushFileBuffers(f);
    CloseHandle(f);
}

LONG WINAPI onUnhandledException(EXCEPTION_POINTERS* info) {
    // Prevent concurrent double-dumps if multiple threads fault simultaneously.
    bool expected = false;
    if (!g_inCrashHandler.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
        Sleep(250);
        return EXCEPTION_CONTINUE_SEARCH;
    }

    char localName[64] = {};
    char utcStr[64] = {};
    const std::time_t now = std::time(nullptr);
    std::tm tmLocal{};
    localtime_s(&tmLocal, &now);
    std::strftime(localName, sizeof localName, "%Y%m%d-%H%M%S", &tmLocal);
    std::tm tmUtc{};
    gmtime_s(&tmUtc, &now);
    std::strftime(utcStr, sizeof utcStr, "%Y-%m-%dT%H:%M:%SZ", &tmUtc);

    wchar_t moduleW[MAX_PATH] = {};
    GetModuleFileNameW(nullptr, moduleW, MAX_PATH);
    char moduleA[MAX_PATH] = {};
    GetModuleFileNameA(nullptr, moduleA, MAX_PATH);

    const std::string stem = std::filesystem::path(moduleW).stem().string() + "-" + localName;
    const std::filesystem::path dump = g_dumpDir / (stem + ".dmp");
    const std::filesystem::path report = g_dumpDir / (stem + ".crash.txt");

    std::error_code ec;
    std::filesystem::create_directories(g_dumpDir, ec);

    const DWORD code = info && info->ExceptionRecord ? info->ExceptionRecord->ExceptionCode : 0;
    std::fprintf(stderr, "\n*** crash: exception 0x%08lx (%s) tid=%lu main=%s",
                 static_cast<unsigned long>(code), exceptionCodeName(code),
                 static_cast<unsigned long>(GetCurrentThreadId()),
                 (g_mainThreadId != 0 && GetCurrentThreadId() == g_mainThreadId) ? "yes" : "no");

    HMODULE dbghelp = LoadLibraryW(L"dbghelp.dll");

    // 1. Always write the compact human-readable stack trace report first (< 4 KB, instant).
    writeTextCrashReport(report, info, dbghelp, localName, utcStr, moduleA);

    // 2. Write a compact minidump (MiniDumpNormal | MiniDumpWithThreadInfo: ~200-500 KB, < 100 ms)
    //    so all thread stacks, registers, modules, and exception context ALWAYS fit well inside
    //    the diagnostic auto-uploader limit instead of freezing threads for 7+ seconds on a 60 MB dump.
    if (dbghelp) {
        const auto write = loadProc<MiniDumpWriteDumpFn>(dbghelp, "MiniDumpWriteDump");
        if (write) {
            HANDLE file = CreateFileW(dump.wstring().c_str(), GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS,
                                      FILE_ATTRIBUTE_NORMAL, nullptr);
            if (file != INVALID_HANDLE_VALUE) {
                MINIDUMP_EXCEPTION_INFORMATION mei{};
                mei.ThreadId = GetCurrentThreadId();
                mei.ExceptionPointers = info;
                mei.ClientPointers = FALSE;
                const auto type = static_cast<MINIDUMP_TYPE>(MiniDumpNormal | MiniDumpWithThreadInfo);
                const BOOL ok = write(GetCurrentProcess(), GetCurrentProcessId(), file, type,
                                      info ? &mei : nullptr, nullptr, nullptr);
                CloseHandle(file);
                std::fprintf(stderr, "; minidump %s %s; report %s",
                             ok ? "written to" : "FAILED at", dump.string().c_str(), report.string().c_str());
            }
        }
    }
    std::fprintf(stderr, " ***\n");
    std::fflush(stderr);
    return EXCEPTION_CONTINUE_SEARCH; // let Windows finish (error reporting, debugger)
}
#endif

} // namespace

std::filesystem::path crashDumpDir() { return g_dumpDir.empty() ? logsDir() / "crash" : g_dumpDir; }

void installCrashHandler(const std::filesystem::path& dumpDir) {
    g_dumpDir = dumpDir.empty() ? logsDir() / "crash" : dumpDir;
#ifdef _WIN32
    if (g_mainThreadId == 0) g_mainThreadId = GetCurrentThreadId();
#endif
    if (g_installed) return;
    g_installed = true;
#ifdef _WIN32
    SetUnhandledExceptionFilter(onUnhandledException);
#endif
}

} // namespace fsim::platform
