#include "applications/viewer/ViewerControlServer.h"

#include "fsim/Carrier.h"
#include "foundation/core/Json.h"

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
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <set>
#include <sstream>
#include <string_view>
#include <thread>
#include <unordered_map>

namespace fsim::app {

namespace {

using core::Json;

constexpr const char* kServerName = "flightsim-viewer-mcp";
constexpr const char* kServerVersion = "2.0.0";
constexpr const char* kDefaultProtocolVersion = "2024-11-05";
constexpr std::size_t kMaxHttpHeaderBytes = 64u * 1024u;
constexpr std::size_t kMaxHttpBodyBytes = 4u * 1024u * 1024u;
constexpr std::size_t kMaxScriptBytes = 2u * 1024u * 1024u;
constexpr int kWorkerThreadCount = 4;

constexpr int kJsonRpcParseError = -32700;
constexpr int kJsonRpcInvalidRequest = -32600;
constexpr int kJsonRpcMethodNotFound = -32601;
constexpr int kJsonRpcInvalidParams = -32602;
constexpr int kJsonRpcInternalError = -32603;

#ifdef _WIN32
using SocketHandle = SOCKET;
constexpr SocketHandle kInvalidSocket = INVALID_SOCKET;

struct WinsockGuard {
    WinsockGuard() {
        WSADATA data{};
        WSAStartup(MAKEWORD(2, 2), &data);
    }
    ~WinsockGuard() { WSACleanup(); }
};

void ensureSocketsInitialized() {
    static WinsockGuard guard;
}

void closeSocketHandle(SocketHandle s) noexcept {
    if (s != kInvalidSocket) {
        ::closesocket(s);
    }
}

int lastSocketError() noexcept {
    return ::WSAGetLastError();
}

void setSocketTimeouts(SocketHandle s, int timeoutMs) noexcept {
    const DWORD tv = static_cast<DWORD>(timeoutMs);
    ::setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&tv), sizeof(tv));
    ::setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&tv), sizeof(tv));
    const int noDelay = 1;
    ::setsockopt(s, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&noDelay), sizeof(noDelay));
}
#else
using SocketHandle = int;
constexpr SocketHandle kInvalidSocket = -1;

void ensureSocketsInitialized() {}

void closeSocketHandle(SocketHandle s) noexcept {
    if (s != kInvalidSocket) {
        ::close(s);
    }
}

int lastSocketError() noexcept {
    return errno;
}

void setSocketTimeouts(SocketHandle s, int timeoutMs) noexcept {
    timeval tv{};
    tv.tv_sec = timeoutMs / 1000;
    tv.tv_usec = (timeoutMs % 1000) * 1000;
    ::setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    ::setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    const int noDelay = 1;
    ::setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &noDelay, sizeof(noDelay));
}
#endif

// -----------------------------------------------------------------------------
// String, path, and time helpers
// -----------------------------------------------------------------------------

std::string toLowerAscii(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    }
    return out;
}

std::string toUpperAscii(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        out.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
    }
    return out;
}

std::string trimAscii(std::string_view s) {
    std::size_t a = 0;
    std::size_t b = s.size();
    while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return std::string(s.substr(a, b - a));
}

bool containsRestrictedPathSegment(const std::filesystem::path& p) {
    for (const auto& part : p) {
        if (toLowerAscii(part.string()) == ".codex") return true;
    }
    return false;
}

bool readFileText(const std::filesystem::path& p, std::string& out, std::size_t maxBytes = kMaxScriptBytes) {
    std::ifstream ifs(p, std::ios::binary);
    if (!ifs) return false;
    ifs.seekg(0, std::ios::end);
    const std::streamoff sz = ifs.tellg();
    if (sz < 0 || static_cast<std::size_t>(sz) > maxBytes) return false;
    ifs.seekg(0, std::ios::beg);
    out.resize(static_cast<std::size_t>(sz));
    if (sz > 0) {
        ifs.read(out.data(), sz);
        if (!ifs) return false;
    }
    return true;
}

bool writeFileTextAtomic(const std::filesystem::path& target, const std::string& content, std::string* errOut) {
    if (containsRestrictedPathSegment(target)) {
        if (errOut) *errOut = "Refusing to write inside restricted .codex path";
        return false;
    }
    std::error_code ec;
    std::filesystem::create_directories(target.parent_path(), ec);
    if (ec) {
        if (errOut) *errOut = "Failed to create directory: " + ec.message();
        return false;
    }
    static std::atomic<std::uint64_t> tmpSeq{1};
    const auto seq = tmpSeq.fetch_add(1, std::memory_order_relaxed);
    std::filesystem::path tmp = target;
    tmp += ".tmp." + std::to_string(seq);
    {
        std::ofstream ofs(tmp, std::ios::binary | std::ios::trunc);
        if (!ofs) {
            if (errOut) *errOut = "Failed to open temporary file for writing";
            return false;
        }
        ofs.write(content.data(), static_cast<std::streamsize>(content.size()));
        ofs.flush();
        if (!ofs) {
            if (errOut) *errOut = "Failed writing file contents";
            ofs.close();
            std::filesystem::remove(tmp, ec);
            return false;
        }
    }
    std::filesystem::rename(tmp, target, ec);
    if (ec) {
        // Windows rename onto an existing file can fail; replace via copy + remove.
        ec.clear();
        std::filesystem::copy_file(tmp, target, std::filesystem::copy_options::overwrite_existing, ec);
        std::error_code rmEc;
        std::filesystem::remove(tmp, rmEc);
        if (ec) {
            if (errOut) *errOut = "Failed to commit file: " + ec.message();
            return false;
        }
    }
    return true;
}

std::string formatIso8601Utc(std::time_t tt) {
    std::tm utc{};
#ifdef _WIN32
    gmtime_s(&utc, &tt);
#else
    gmtime_r(&tt, &utc);
#endif
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02dZ",
                  utc.tm_year + 1900, utc.tm_mon + 1, utc.tm_mday,
                  utc.tm_hour, utc.tm_min, utc.tm_sec);
    return std::string(buf);
}

std::string fileMtimeIso8601Utc(const std::filesystem::path& p) {
    std::error_code ec;
    const auto ftime = std::filesystem::last_write_time(p, ec);
    if (ec) return formatIso8601Utc(std::time(nullptr));
    const auto sysNow = std::chrono::system_clock::now();
    const auto fileNow = std::filesystem::file_time_type::clock::now();
    const auto sysTime = std::chrono::time_point_cast<std::chrono::system_clock::duration>(
        ftime - fileNow + sysNow);
    return formatIso8601Utc(std::chrono::system_clock::to_time_t(sysTime));
}

std::string normalizePathString(const std::filesystem::path& p) {
    std::error_code ec;
    const auto abs = std::filesystem::weakly_canonical(p, ec);
    return (ec ? p : abs).generic_string();
}

std::string normalizeWeather(std::string_view raw) {
    const std::string w = toLowerAscii(trimAscii(raw));
    if (w == "clear" || w == "few" || w == "scattered" || w == "broken" || w == "overcast" || w == "rain") {
        return w;
    }
    return "few";
}

std::string normalizeViewMode(std::string_view raw) {
    const std::string v = toLowerAscii(trimAscii(raw));
    if (v == "tacview") return "tacview";
    return "realistic";
}

// -----------------------------------------------------------------------------
// Safe non-executing Python SCENARIO_META = { ... } literal parser
// -----------------------------------------------------------------------------

class PyLiteralParser {
public:
    explicit PyLiteralParser(std::string_view src, std::size_t startPos)
        : src_(src), pos_(startPos) {}

    bool parseValue(Json& out) {
        skipWsAndComments();
        if (eof()) return false;
        const char c = peek();
        if (c == '{') return parseDict(out);
        if (c == '[') return parseSequence(']', out);
        if (c == '(') return parseSequence(')', out);
        if (c == '\'' || c == '"' || ((c == 'r' || c == 'R' || c == 'u' || c == 'U') &&
                                      pos_ + 1 < src_.size() &&
                                      (src_[pos_ + 1] == '\'' || src_[pos_ + 1] == '"'))) {
            std::string s;
            if (!parseStringConcat(s)) return false;
            out = Json(std::move(s));
            return true;
        }
        if (c == '-' || c == '+' || (c >= '0' && c <= '9') || c == '.') {
            return parseNumber(out);
        }
        if (consumeWord("True")) { out = Json(true); return true; }
        if (consumeWord("False")) { out = Json(false); return true; }
        if (consumeWord("None")) { out = Json(nullptr); return true; }
        return false;
    }

private:
    std::string_view src_;
    std::size_t pos_ = 0;

    bool eof() const noexcept { return pos_ >= src_.size(); }
    char peek(std::size_t off = 0) const noexcept {
        return (pos_ + off < src_.size()) ? src_[pos_ + off] : '\0';
    }

    void skipWsAndComments() {
        for (;;) {
            while (!eof() && (peek() == ' ' || peek() == '\t' || peek() == '\r' || peek() == '\n' || peek() == '\\')) {
                ++pos_;
            }
            if (!eof() && peek() == '#') {
                while (!eof() && peek() != '\n') ++pos_;
            } else {
                break;
            }
        }
    }

    bool consumeWord(std::string_view w) {
        if (pos_ + w.size() > src_.size()) return false;
        if (src_.substr(pos_, w.size()) != w) return false;
        if (pos_ + w.size() < src_.size()) {
            const unsigned char next = static_cast<unsigned char>(src_[pos_ + w.size()]);
            if (std::isalnum(next) || next == '_') return false;
        }
        pos_ += w.size();
        return true;
    }

    static void appendUtf8(std::string& out, unsigned cp) {
        if (cp < 0x80) out.push_back(static_cast<char>(cp));
        else if (cp < 0x800) {
            out.push_back(static_cast<char>(0xC0 | (cp >> 6)));
            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
        } else if (cp < 0x10000) {
            out.push_back(static_cast<char>(0xE0 | (cp >> 12)));
            out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
        } else {
            out.push_back(static_cast<char>(0xF0 | (cp >> 18)));
            out.push_back(static_cast<char>(0x80 | ((cp >> 12) & 0x3F)));
            out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
        }
    }

    bool parseHex(std::size_t digits, unsigned& out) {
        if (pos_ + digits > src_.size()) return false;
        unsigned v = 0;
        for (std::size_t i = 0; i < digits; ++i) {
            const char c = src_[pos_++];
            v <<= 4;
            if (c >= '0' && c <= '9') v |= static_cast<unsigned>(c - '0');
            else if (c >= 'a' && c <= 'f') v |= static_cast<unsigned>(c - 'a' + 10);
            else if (c >= 'A' && c <= 'F') v |= static_cast<unsigned>(c - 'A' + 10);
            else return false;
        }
        out = v;
        return true;
    }

    bool parseSingleString(std::string& out) {
        bool raw = false;
        if (peek() == 'r' || peek() == 'R') { raw = true; ++pos_; }
        else if (peek() == 'u' || peek() == 'U') { ++pos_; }
        const char q = peek();
        if (q != '\'' && q != '"') return false;
        bool triple = (peek(1) == q && peek(2) == q);
        pos_ += triple ? 3 : 1;

        while (!eof()) {
            if (triple) {
                if (peek() == q && peek(1) == q && peek(2) == q) {
                    pos_ += 3;
                    return true;
                }
            } else {
                if (peek() == q) {
                    ++pos_;
                    return true;
                }
                if (peek() == '\n' || peek() == '\r') return false;
            }
            const char c = src_[pos_++];
            if (c == '\\' && !raw) {
                if (eof()) return false;
                const char e = src_[pos_++];
                switch (e) {
                case '\\': out.push_back('\\'); break;
                case '\'': out.push_back('\''); break;
                case '"': out.push_back('"'); break;
                case 'n': out.push_back('\n'); break;
                case 'r': out.push_back('\r'); break;
                case 't': out.push_back('\t'); break;
                case 'b': out.push_back('\b'); break;
                case 'f': out.push_back('\f'); break;
                case '\n': break;
                case 'x': {
                    unsigned v = 0;
                    if (!parseHex(2, v)) return false;
                    out.push_back(static_cast<char>(v));
                    break;
                }
                case 'u': {
                    unsigned cp = 0;
                    if (!parseHex(4, cp)) return false;
                    appendUtf8(out, cp);
                    break;
                }
                case 'U': {
                    unsigned cp = 0;
                    if (!parseHex(8, cp)) return false;
                    appendUtf8(out, cp);
                    break;
                }
                default:
                    out.push_back('\\');
                    out.push_back(e);
                    break;
                }
            } else {
                out.push_back(c);
            }
        }
        return false;
    }

    bool parseStringConcat(std::string& out) {
        if (!parseSingleString(out)) return false;
        for (;;) {
            const std::size_t saved = pos_;
            skipWsAndComments();
            const char c = peek();
            if (c == '\'' || c == '"' ||
                ((c == 'r' || c == 'R' || c == 'u' || c == 'U') &&
                 (peek(1) == '\'' || peek(1) == '"'))) {
                if (!parseSingleString(out)) return false;
            } else {
                pos_ = saved;
                break;
            }
        }
        return true;
    }

    bool parseNumber(Json& out) {
        std::string token;
        if (peek() == '+' || peek() == '-') {
            token.push_back(src_[pos_++]);
        }
        while (!eof()) {
            const char c = peek();
            if ((c >= '0' && c <= '9') || c == '.' || c == 'e' || c == 'E') {
                token.push_back(c);
                ++pos_;
            } else if ((c == '+' || c == '-') && !token.empty() &&
                       (token.back() == 'e' || token.back() == 'E')) {
                token.push_back(c);
                ++pos_;
            } else if (c == '_') {
                ++pos_;
            } else {
                break;
            }
        }
        if (token.empty()) return false;
        char* end = nullptr;
        const double v = std::strtod(token.c_str(), &end);
        if (!end || *end != '\0' || !std::isfinite(v)) return false;
        out = Json(v);
        return true;
    }

    bool parseSequence(char closeCh, Json& out) {
        ++pos_; // skip '[' or '('
        Json::Array arr;
        skipWsAndComments();
        if (peek() == closeCh) {
            ++pos_;
            out = Json(std::move(arr));
            return true;
        }
        bool sawComma = false;
        for (;;) {
            skipWsAndComments();
            Json item;
            if (!parseValue(item)) return false;
            arr.push_back(std::move(item));
            skipWsAndComments();
            if (peek() == ',') {
                sawComma = true;
                ++pos_;
                skipWsAndComments();
                if (peek() == closeCh) {
                    ++pos_;
                    break;
                }
                continue;
            }
            if (peek() == closeCh) {
                ++pos_;
                break;
            }
            return false;
        }
        // Parenthesized expression without comma `("a" "b")` collapses to its inner value;
        // a 1-tuple `("a",)` keeps array representation.
        if (closeCh == ')' && !sawComma && arr.size() == 1) {
            out = std::move(arr[0]);
            return true;
        }
        out = Json(std::move(arr));
        return true;
    }

    bool parseDict(Json& out) {
        ++pos_; // skip '{'
        Json::Object obj;
        skipWsAndComments();
        if (peek() == '}') {
            ++pos_;
            out = Json(std::move(obj));
            return true;
        }
        for (;;) {
            skipWsAndComments();
            std::string key;
            if (!parseStringConcat(key)) return false;
            skipWsAndComments();
            if (peek() != ':') return false;
            ++pos_;
            skipWsAndComments();
            Json val;
            if (!parseValue(val)) return false;
            obj.emplace_back(std::move(key), std::move(val));
            skipWsAndComments();
            if (peek() == ',') {
                ++pos_;
                skipWsAndComments();
                if (peek() == '}') {
                    ++pos_;
                    break;
                }
                continue;
            }
            if (peek() == '}') {
                ++pos_;
                break;
            }
            return false;
        }
        out = Json(std::move(obj));
        return true;
    }
};

/// Locate top-level `SCENARIO_META = {` outside comments and triple-quoted strings.
std::size_t findScenarioMetaBrace(std::string_view src) {
    std::size_t i = 0;
    const std::size_t n = src.size();
    if (n >= 3 && static_cast<unsigned char>(src[0]) == 0xEF &&
        static_cast<unsigned char>(src[1]) == 0xBB &&
        static_cast<unsigned char>(src[2]) == 0xBF) {
        i = 3;
    }
    bool atLineStart = true;

    while (i < n) {
        const char c = src[i];
        if (c == '\n') {
            atLineStart = true;
            ++i;
            continue;
        }
        if (c == '#') {
            while (i < n && src[i] != '\n') ++i;
            continue;
        }
        if (c == '\'' || c == '"') {
            const bool triple = (i + 2 < n && src[i + 1] == c && src[i + 2] == c);
            i += triple ? 3 : 1;
            while (i < n) {
                if (!triple && src[i] == '\\') {
                    i += 2;
                    continue;
                }
                if (triple && src[i] == c && i + 2 < n && src[i + 1] == c && src[i + 2] == c) {
                    i += 3;
                    break;
                }
                if (!triple && (src[i] == c || src[i] == '\n')) {
                    if (src[i] == c) ++i;
                    break;
                }
                ++i;
            }
            atLineStart = false;
            continue;
        }
        if (atLineStart && c != ' ' && c != '\t' && c != '\r') {
            constexpr std::string_view kKey = "SCENARIO_META";
            if (i + kKey.size() <= n && src.substr(i, kKey.size()) == kKey) {
                const bool boundaryOk = (i + kKey.size() == n) ||
                    (!std::isalnum(static_cast<unsigned char>(src[i + kKey.size()])) &&
                     src[i + kKey.size()] != '_');
                if (boundaryOk) {
                    std::size_t j = i + kKey.size();
                    // Allow optional type annotation `: dict[str, Any]` before `=`.
                    while (j < n && (src[j] == ' ' || src[j] == '\t')) ++j;
                    if (j < n && src[j] == ':') {
                        ++j;
                        while (j < n && src[j] != '=' && src[j] != '\n') ++j;
                    }
                    while (j < n && (src[j] == ' ' || src[j] == '\t')) ++j;
                    if (j < n && src[j] == '=') {
                        ++j;
                        while (j < n && (src[j] == ' ' || src[j] == '\t' || src[j] == '\r' || src[j] == '\n')) ++j;
                        if (j < n && src[j] == '{') return j;
                    }
                }
            }
            atLineStart = false;
        }
        ++i;
    }
    return std::string_view::npos;
}

// -----------------------------------------------------------------------------
// Python AST validation via fast subprocess (fallback to C++ structural check)
// -----------------------------------------------------------------------------

struct PythonValidationResult {
    bool ok = false;
    std::string error;
    std::string validator = "python_ast";
};

bool hasDefSetupStructural(std::string_view src) {
    std::size_t pos = 0;
    while (pos < src.size()) {
        std::size_t nl = src.find('\n', pos);
        if (nl == std::string_view::npos) nl = src.size();
        const std::string_view line = src.substr(pos, nl - pos);
        if (line.rfind("def setup(", 0) == 0 || line.rfind("def setup (", 0) == 0) {
            return true;
        }
        pos = (nl < src.size()) ? nl + 1 : src.size();
    }
    return false;
}

bool runSubprocessCapture(const std::string& exe,
                          const std::vector<std::string>& args,
                          int& exitCodeOut,
                          std::string& outputOut) {
    outputOut.clear();
    exitCodeOut = -1;
#ifdef _WIN32
    auto quoteArg = [](const std::string& a) {
        if (a.empty()) return std::string("\"\"");
        if (a.find_first_of(" \t\"") == std::string::npos) return a;
        std::string q = "\"";
        for (char c : a) {
            if (c == '"') q += "\\\"";
            else q.push_back(c);
        }
        q.push_back('"');
        return q;
    };

    std::string cmdLine = quoteArg(exe);
    for (const auto& a : args) {
        cmdLine.push_back(' ');
        cmdLine += quoteArg(a);
    }

    SECURITY_ATTRIBUTES sa{};
    sa.nLength = sizeof(sa);
    sa.bInheritHandle = TRUE;

    HANDLE readPipe = nullptr;
    HANDLE writePipe = nullptr;
    if (!::CreatePipe(&readPipe, &writePipe, &sa, 0)) {
        return false;
    }
    ::SetHandleInformation(readPipe, HANDLE_FLAG_INHERIT, 0);

    STARTUPINFOA si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdOutput = writePipe;
    si.hStdError = writePipe;
    si.hStdInput = nullptr;

    PROCESS_INFORMATION pi{};
    std::vector<char> mutableCmd(cmdLine.begin(), cmdLine.end());
    mutableCmd.push_back('\0');

    const BOOL ok = ::CreateProcessA(
        nullptr,
        mutableCmd.data(),
        nullptr,
        nullptr,
        TRUE,
        CREATE_NO_WINDOW,
        nullptr,
        nullptr,
        &si,
        &pi);

    ::CloseHandle(writePipe);
    if (!ok) {
        ::CloseHandle(readPipe);
        return false;
    }

    char buf[1024];
    DWORD nRead = 0;
    while (::ReadFile(readPipe, buf, sizeof(buf), &nRead, nullptr) && nRead > 0) {
        if (outputOut.size() < 16384u) {
            outputOut.append(buf, static_cast<std::size_t>(nRead));
        }
    }
    ::CloseHandle(readPipe);

    const DWORD waitRes = ::WaitForSingleObject(pi.hProcess, 4000);
    if (waitRes == WAIT_TIMEOUT) {
        ::TerminateProcess(pi.hProcess, 1);
        exitCodeOut = 124;
    } else {
        DWORD code = 1;
        ::GetExitCodeProcess(pi.hProcess, &code);
        exitCodeOut = static_cast<int>(code);
    }
    ::CloseHandle(pi.hThread);
    ::CloseHandle(pi.hProcess);
    return true;
#else
    int pipefd[2];
    if (::pipe(pipefd) != 0) return false;
    const pid_t pid = ::fork();
    if (pid < 0) {
        ::close(pipefd[0]);
        ::close(pipefd[1]);
        return false;
    }
    if (pid == 0) {
        ::close(pipefd[0]);
        ::dup2(pipefd[1], STDOUT_FILENO);
        ::dup2(pipefd[1], STDERR_FILENO);
        ::close(pipefd[1]);
        std::vector<char*> argv;
        argv.push_back(const_cast<char*>(exe.c_str()));
        for (const auto& a : args) argv.push_back(const_cast<char*>(a.c_str()));
        argv.push_back(nullptr);
        ::execvp(exe.c_str(), argv.data());
        ::_exit(127);
    }
    ::close(pipefd[1]);
    char buf[1024];
    ssize_t n = 0;
    while ((n = ::read(pipefd[0], buf, sizeof(buf))) > 0) {
        if (outputOut.size() < 16384u) {
            outputOut.append(buf, static_cast<std::size_t>(n));
        }
    }
    ::close(pipefd[0]);
    int status = 0;
    ::waitpid(pid, &status, 0);
    if (WIFEXITED(status)) exitCodeOut = WEXITSTATUS(status);
    else exitCodeOut = 1;
    return exitCodeOut != 127;
#endif
}

PythonValidationResult validatePythonScenarioSource(const std::string& pythonCode,
                                                    const std::string& preferredPythonExe) {
    PythonValidationResult res;
    if (pythonCode.empty()) {
        res.error = "python_code must not be empty";
        return res;
    }
    if (pythonCode.size() > kMaxScriptBytes) {
        res.error = "python_code exceeds maximum allowed size (2 MiB)";
        return res;
    }
    if (pythonCode.find('\0') != std::string::npos) {
        res.error = "python_code must not contain NUL bytes";
        return res;
    }

    // Write candidate script to a temporary file and validate with Python's authoritative ast.parse.
    std::filesystem::path tmpDir;
    if (const char* envTmp = std::getenv("TMP"); envTmp && *envTmp) {
        tmpDir = std::filesystem::path(envTmp);
    } else if (const char* envTemp = std::getenv("TEMP"); envTemp && *envTemp) {
        tmpDir = std::filesystem::path(envTemp);
    } else {
        std::error_code ec;
        tmpDir = std::filesystem::temp_directory_path(ec);
    }

    static std::atomic<std::uint64_t> checkSeq{1};
    const auto seq = checkSeq.fetch_add(1, std::memory_order_relaxed);
    const std::filesystem::path tmpFile = tmpDir / ("fsim_mcp_syntax_" + std::to_string(seq) + ".py");

    std::string writeErr;
    if (writeFileTextAtomic(tmpFile, pythonCode, &writeErr)) {
        struct TmpCleanup {
            std::filesystem::path p;
            ~TmpCleanup() {
                std::error_code ec;
                std::filesystem::remove(p, ec);
            }
        } cleanup{tmpFile};

        const std::string checker =
            "import ast, sys\n"
            "p = sys.argv[1]\n"
            "src = open(p, 'r', encoding='utf-8').read()\n"
            "try:\n"
            "    tree = ast.parse(src, filename='scenario.py')\n"
            "except SyntaxError as e:\n"
            "    print(f'SyntaxError at line {e.lineno}, col {e.offset}: {e.msg}')\n"
            "    sys.exit(2)\n"
            "has_setup = any(isinstance(n, ast.FunctionDef) and n.name == 'setup' for n in tree.body)\n"
            "if not has_setup:\n"
            "    print('Missing required top-level function: def setup(sim):')\n"
            "    sys.exit(3)\n"
            "for n in tree.body:\n"
            "    if isinstance(n, ast.Assign):\n"
            "        for t in n.targets:\n"
            "            if isinstance(t, ast.Name) and t.id == 'SCENARIO_META':\n"
            "                try:\n"
            "                    val = ast.literal_eval(n.value)\n"
            "                except Exception as ex:\n"
            "                    print(f'SCENARIO_META must be a static literal dict: {ex}')\n"
            "                    sys.exit(4)\n"
            "                if not isinstance(val, dict):\n"
            "                    print('SCENARIO_META must evaluate to a dict')\n"
            "                    sys.exit(4)\n"
            "print('OK')\n";

        std::vector<std::string> candidates;
        if (!preferredPythonExe.empty()) candidates.push_back(preferredPythonExe);
        if (const char* envPy = std::getenv("FSIM_PYTHON"); envPy && *envPy) candidates.emplace_back(envPy);
        candidates.emplace_back("python");
        candidates.emplace_back("python3");

        for (const auto& exe : candidates) {
            int code = -1;
            std::string out;
            if (runSubprocessCapture(exe, {"-S", "-c", checker, tmpFile.string()}, code, out)) {
                res.validator = "python_ast";
                if (code == 0) {
                    res.ok = true;
                    return res;
                }
                res.ok = false;
                res.error = trimAscii(out).empty() ? "Python AST validation failed" : trimAscii(out);
                return res;
            }
        }
    }

    // Fallback when no Python interpreter is reachable on the host.
    res.validator = "builtin_structural";
    if (!hasDefSetupStructural(pythonCode)) {
        res.ok = false;
        res.error = "Missing required top-level function: def setup(sim):";
        return res;
    }
    const std::size_t metaBrace = findScenarioMetaBrace(pythonCode);
    if (metaBrace != std::string_view::npos) {
        PyLiteralParser parser(pythonCode, metaBrace);
        Json parsed;
        if (!parser.parseValue(parsed) || !parsed.isObject()) {
            res.ok = false;
            res.error = "SCENARIO_META must be a static Python dict literal";
            return res;
        }
    }
    res.ok = true;
    return res;
}

PythonValidationResult validatePythonModuleSyntax(const std::string& pythonCode,
                                                  const std::string& filenameHint,
                                                  const std::string& preferredPythonExe) {
    PythonValidationResult res;
    if (pythonCode.size() > kMaxScriptBytes) {
        res.error = "file content exceeds maximum allowed size (2 MiB)";
        return res;
    }
    if (pythonCode.find('\0') != std::string::npos) {
        res.error = "file content must not contain NUL bytes";
        return res;
    }

    std::filesystem::path tmpDir;
    if (const char* envTmp = std::getenv("TMP"); envTmp && *envTmp) {
        tmpDir = std::filesystem::path(envTmp);
    } else if (const char* envTemp = std::getenv("TEMP"); envTemp && *envTemp) {
        tmpDir = std::filesystem::path(envTemp);
    } else {
        std::error_code ec;
        tmpDir = std::filesystem::temp_directory_path(ec);
    }

    static std::atomic<std::uint64_t> modCheckSeq{1};
    const auto seq = modCheckSeq.fetch_add(1, std::memory_order_relaxed);
    const std::filesystem::path tmpFile = tmpDir / ("fsim_mcp_modsyntax_" + std::to_string(seq) + ".py");

    std::string writeErr;
    if (writeFileTextAtomic(tmpFile, pythonCode, &writeErr)) {
        struct TmpCleanup {
            std::filesystem::path p;
            ~TmpCleanup() {
                std::error_code ec;
                std::filesystem::remove(p, ec);
            }
        } cleanup{tmpFile};

        const std::string checker =
            "import ast, sys\n"
            "p = sys.argv[1]\n"
            "fn = sys.argv[2] if len(sys.argv) > 2 else 'module.py'\n"
            "src = open(p, 'r', encoding='utf-8').read()\n"
            "try:\n"
            "    ast.parse(src, filename=fn)\n"
            "except SyntaxError as e:\n"
            "    print(f'SyntaxError in {fn} at line {e.lineno}, col {e.offset}: {e.msg}')\n"
            "    sys.exit(2)\n"
            "print('OK')\n";

        std::vector<std::string> candidates;
        if (!preferredPythonExe.empty()) candidates.push_back(preferredPythonExe);
        if (const char* envPy = std::getenv("FSIM_PYTHON"); envPy && *envPy) candidates.emplace_back(envPy);
        candidates.emplace_back("python");
        candidates.emplace_back("python3");

        for (const auto& exe : candidates) {
            int code = -1;
            std::string out;
            if (runSubprocessCapture(exe, {"-S", "-c", checker, tmpFile.string(), filenameHint}, code, out)) {
                res.validator = "python_ast";
                if (code == 0) {
                    res.ok = true;
                    return res;
                }
                res.ok = false;
                res.error = trimAscii(out).empty() ? "Python AST syntax validation failed" : trimAscii(out);
                return res;
            }
        }
    }

    res.validator = "builtin_structural";
    res.ok = true;
    return res;
}

bool endsWithPy(std::string_view p) noexcept {
    if (p.size() < 3u) return false;
    const std::size_t n = p.size();
    return p[n - 3u] == '.' &&
           (p[n - 2u] == 'p' || p[n - 2u] == 'P') &&
           (p[n - 1u] == 'y' || p[n - 1u] == 'Y');
}

// -----------------------------------------------------------------------------
// Static factual platform & carrier tables (synchronized 1:1 with AerialRefuel.cpp & Carrier.h)
// -----------------------------------------------------------------------------

struct PlatformFact {
    const char* id;
    const char* primaryRole;
    const char* refuelHardware; // "boom" | "drogue" | "none"
};

constexpr std::array<PlatformFact, 35> kPlatformFacts = {{
    {"a10c",       "attack",             "boom"},
    {"b52h",       "bomber",             "boom"},
    {"c130j",      "airlift",            "none"},
    {"c172",       "civil",              "none"},
    {"c17a",       "airlift",            "boom"},
    {"cf2",        "uav_rotorcraft",     "none"},
    {"e3g",        "awacs",              "boom"},
    {"e7a",        "awacs",              "boom"},
    {"ea18g",      "electronic_warfare", "drogue"},
    {"ec130h",     "electronic_warfare", "boom"},
    {"f15c",       "fighter",            "boom"},
    {"f16c",       "fighter",            "boom"},
    {"f22a",       "fighter",            "boom"},
    {"f35a",       "fighter",            "boom"},
    {"fa18c",      "fighter",            "drogue"},
    {"gripen",     "fighter",            "drogue"},
    {"h6k",        "bomber",             "none"},
    {"iris",       "uav_rotorcraft",     "none"},
    {"j10a",       "fighter",            "drogue"},
    {"j20a",       "fighter",            "drogue"},
    {"kc135r",     "tanker",             "none"},
    {"kc46a",      "tanker",             "boom"},
    {"mig29a",     "fighter",            "none"},
    {"mirage2000", "fighter",            "drogue"},
    {"rafale",     "fighter",            "drogue"},
    {"rc135w",     "isr_recon",          "boom"},
    {"rq4b",       "uav_isr",            "none"},
    {"skua",       "uav",                "none"},
    {"su25",       "attack",             "none"},
    {"su27s",      "fighter",            "none"},
    {"su57",       "fighter",            "drogue"},
    {"typhoon",    "fighter",            "drogue"},
    {"u2s",        "isr_recon",          "none"},
    {"uh1h",       "rotorcraft",         "none"},
    {"uh60",       "rotorcraft",         "none"},
}};

const PlatformFact* lookupPlatformFact(std::string_view id) noexcept {
    for (const auto& f : kPlatformFacts) {
        if (id == f.id) return &f;
    }
    return nullptr;
}

void parseAircraftCarrierXmlMeta(const std::filesystem::path& xmlPath,
                                 int& outCode,
                                 std::string& outClass,
                                 std::string& outNote) {
    outCode = 1;
    outClass = "land";
    outNote.clear();
    std::string text;
    if (!readFileText(xmlPath, text, 512u * 1024u)) return;

    // Extract <property value="2">fsim/applicability/carrier</property>
    const std::size_t propPos = text.find("fsim/applicability/carrier");
    if (propPos != std::string::npos) {
        // Check if this occurrence is inside a <reference ... title="..."/> first.
        const std::size_t refOpen = text.rfind('<', propPos);
        if (refOpen != std::string::npos) {
            const std::size_t refClose = text.find('>', propPos);
            if (refClose != std::string::npos) {
                const std::string_view tag(text.data() + refOpen, refClose - refOpen + 1);
                if (tag.find("<reference") != std::string_view::npos) {
                    const std::size_t tPos = tag.find("title=\"");
                    if (tPos != std::string_view::npos) {
                        const std::size_t tStart = tPos + 7;
                        const std::size_t tEnd = tag.find('"', tStart);
                        if (tEnd != std::string_view::npos) {
                            outNote = std::string(tag.substr(tStart, tEnd - tStart));
                        }
                    }
                }
            }
        }
        // Scan all occurrences for <property value="N">...fsim/applicability/carrier
        std::size_t search = 0;
        while ((search = text.find("fsim/applicability/carrier", search)) != std::string::npos) {
            const std::size_t lt = text.rfind('<', search);
            if (lt != std::string::npos) {
                const std::string_view hdr(text.data() + lt, search - lt);
                if (hdr.find("<property") != std::string_view::npos) {
                    const std::size_t vPos = hdr.find("value=\"");
                    if (vPos != std::string_view::npos) {
                        const std::size_t vStart = vPos + 7;
                        const std::size_t vEnd = hdr.find('"', vStart);
                        if (vEnd != std::string_view::npos) {
                            outCode = std::atoi(std::string(hdr.substr(vStart, vEnd - vStart)).c_str());
                            break;
                        }
                    }
                }
            }
            search += 26;
        }
    }

    if (outCode == 2) outClass = "catobar";
    else if (outCode == 3) outClass = "vtol_deck";
    else {
        outCode = 1;
        outClass = "land";
    }
}

Json buildCarrierCatalogJson(const std::string& navyFilter, const std::string& launchFilter) {
    struct CarrierDescriptor {
        const char* id;
        const char* name;
        const char* navy;
        const char* className;
        effects::CarrierClass cls;
        std::array<const char*, 4> aliases;
        const char* summary;
    };

    constexpr std::array<CarrierDescriptor, 6> kCarriers = {{
        {"CV-16", "PLAN Liaoning (CV-16)", "PLAN", "Type 001", effects::CarrierClass::Type001LiaoningCv16,
         {"CV-16", "liaoning", "type001", "001"},
         "STOBAR 14.0 deg curved bow ski-jump, 3 launch spots (C1/C2 105 m, C3 195 m), 4 arresting wires, 2 starboard elevators"},
        {"CV-17", "PLAN Shandong (CV-17)", "PLAN", "Type 002", effects::CarrierClass::Type002ShandongCv17,
         {"CV-17", "shandong", "type002", "002"},
         "STOBAR 12.0 deg optimized bow ski-jump, 3 launch spots (C1/C2 105 m, C3 195 m), 4 arresting wires, 2 starboard elevators"},
        {"CV-18", "PLAN Fujian (CV-18)", "PLAN", "Type 003", effects::CarrierClass::Type003FujianCv18,
         {"CV-18", "fujian", "type003", "003"},
         "CATOBAR flat deck, 3 EMALS catapults (2 bow + 1 waist, 96.0 m stroke, 120 MJ), 4 EM arresting wires, 2 starboard elevators"},
        {"CVN-68", "USS Nimitz (CVN-68..CVN-75)", "USN", "Nimitz-class (early/mid)", effects::CarrierClass::NimitzCvn68,
         {"CVN-68", "nimitz", "cvn72", "cvn75"},
         "CATOBAR flat deck, 4 C-13 steam catapults (94.5 m stroke, 95 MJ), 4 Mk 7 arresting wires, 4 deck-edge elevators"},
        {"CVN-76", "USS Ronald Reagan (CVN-76/77)", "USN", "Nimitz-class (modernized)", effects::CarrierClass::NimitzReaganCvn76,
         {"CVN-76", "reagan", "bush", "cvn77"},
         "CATOBAR flat deck, 4 C-13-2 steam catapults (94.5 m stroke, 95 MJ), 3 Mk 7 arresting wires, 4 deck-edge elevators"},
        {"CVN-78", "USS Gerald R. Ford (CVN-78/79)", "USN", "Gerald R. Ford-class", effects::CarrierClass::FordCvn78,
         {"CVN-78", "ford", "kennedy", "cvn79"},
         "CATOBAR flat deck, 4 EMALS catapults (91.4 m stroke, 122 MJ), 3 AAG arresting wires, 3 deck-edge elevators"},
    }};

    const std::string nf = toLowerAscii(trimAscii(navyFilter));
    const std::string lf = toLowerAscii(trimAscii(launchFilter));

    Json::Array rows;
    for (const auto& c : kCarriers) {
        const effects::CarrierGeometry g = effects::makeCarrierGeometry(c.cls);
        std::string launchStr = "steam_catapult";
        if (g.launchSystem == effects::LaunchSystemKind::EmalsCatapult) launchStr = "emals";
        else if (g.launchSystem == effects::LaunchSystemKind::StobarSkiJump) launchStr = "stobar_ski_jump";

        if (!nf.empty() && toLowerAscii(c.navy) != nf) continue;
        if (!lf.empty() && launchStr != lf) continue;

        Json aliasArr = Json::Array{};
        for (const char* a : c.aliases) aliasArr.push(Json(a));

        Json row;
        row.set("id", c.id)
            .set("name", c.name)
            .set("navy", c.navy)
            .set("class_name", c.className)
            .set("launch_system", launchStr)
            .set("length_m", g.lengthM)
            .set("waterline_length_m", g.waterlineLengthM)
            .set("flight_deck_width_m", g.flightDeckWidthM)
            .set("deck_height_msl_m", g.deckHeightMslM)
            .set("angled_deck_deg", g.angledDeckDeg)
            .set("catapult_count", static_cast<int>(g.catapultCount))
            .set("catapult_stroke_m", g.catapultStrokeM)
            .set("max_launch_energy_mj", g.maxLaunchEnergyJ * 1e-6)
            .set("stobar_spot_count", static_cast<int>(g.stobarSpotCount))
            .set("ski_jump_exit_angle_deg", g.skiJumpExitAngleDeg)
            .set("wire_count", static_cast<int>(g.wireCount))
            .set("elevator_count", static_cast<int>(g.elevatorCount))
            .set("jbd_count", static_cast<int>(g.jbdCount))
            .set("glideslope_deg", g.glideslopeDeg)
            .set("aliases", std::move(aliasArr))
            .set("summary", c.summary);
        rows.push_back(std::move(row));
    }

    Json out;
    out.set("count", static_cast<int>(rows.size()));
    out.set("total_presets", static_cast<int>(kCarriers.size()));
    out.set("carriers", Json(std::move(rows)));
    return out;
}

Json buildPythonApiGuideJson(const std::string& topicRaw) {
    const std::string topic = toLowerAscii(trimAscii(topicRaw));
    const bool all = topic.empty() || topic == "all";

    const std::string exampleScript =
R"PY("""Example Live Scenario: PLAN CV-18 Fujian EMALS sortie with real-time command hooks."""

SCENARIO_META = {
    "title": "福建舰电磁弹射实时演练 (CV-18 EMALS)",
    "description": "实时 6-DOF 物理推演：CV-18 福建舰顶风航行，编队按随机海风与实时指令起降。",
    "tags": ["carrier", "plan", "cv18", "live"],
    "origin_lat": 22.0,
    "origin_lon": 115.0,
    "local_solar_hour": 14.2,
    "weather": "few",
    "sea_state": 3,
    "default_view": "realistic",
}


def setup(sim):
    """Build live carriers, aircraft, datalinks, and initial behaviors using sim.rng for seed variance."""
    wind_ms = 6.0 + sim.rng.uniform(-1.5, 2.5)
    sim.set_environment(weather=SCENARIO_META["weather"], sea_state=SCENARIO_META["sea_state"], wind_speed_ms=wind_ms)

    sim.add_carrier(
        "CV-18",
        lat=22.0,
        lon=115.0,
        heading_deg=35.0,
        speed_ms=13.0,
        sea_state=SCENARIO_META["sea_state"],
    )
    sim.add_aircraft(
        callsign="shark-1",
        aircraft_type="jsbsim:fa18c",
        side="blue",
        lat=22.001,
        lon=115.001,
        alt_m=30.0,
        heading_deg=35.0,
        airspeed_ms=72.0,
        loadout="air superiority",
    )
    sim.submit_behavior("shark-1", "carrier_case1", carrier="CV-18")


def on_step(sim, t, dt):
    """Optional closed-loop tick callback executed during live 1x simulation."""
    pass


def on_command(sim, cmd):
    """Optional live runtime command hook invoked by live_sim_control(action='send_scenario_command')."""
    if cmd.get("command") == "launch_alert":
        sim.submit_behavior(cmd.get("entity", "shark-1"), "bvr_patrol")
        return {"accepted": True, "action": "launch_alert"}
    return {"accepted": False, "reason": "unknown command"}
)PY";

    Json guide;
    guide.set("sdk_module", "fsim.live_scenario");
    guide.set("layout_contract",
              "Multi-file project directory scenarios/<scenario_id>/ with entry script main.py (preferred) or "
              "scenario.py (legacy fallback), arbitrary Python submodules/data files (e.g. carriers/fleet.py, "
              "agents/airwing.py, weather.py, params.json), and strictly derived child runs under runs/<run_id>.fsrec");

    Json rules = Json::Array{};
    rules.push("Every live scenario is a multi-file project directory scenarios/<scenario_id>/ with entry script main.py (preferred) or scenario.py (legacy fallback).");
    rules.push("Submodules inside scenarios/<scenario_id>/ (e.g. carriers/fleet.py, agents/airwing.py, weather.py) are directly importable via standard Python imports.");
    rules.push("Creating a scenario without python_code initializes a blank empty-Earth main.py (0 entities -> full 3-D WGS-84 Earth view).");
    rules.push("Use scenario_list_files / scenario_read_file / scenario_write_file / scenario_delete_file for multi-file project editing (runs/ and .codex are strictly protected).");
    rules.push("Replays exist ONLY as child runs under scenarios/<scenario_id>/runs/*.fsrec; never create or reference standalone orphan replays.");
    rules.push("Top-level SCENARIO_META must be a static Python dict literal (parseable via ast.literal_eval without importing/executing the script).");
    rules.push("Top-level def setup(sim): is required; def on_step(sim, t, dt): and def on_command(sim, cmd): are optional.");
    rules.push("Use sim.rng (seeded from sim.seed) for physical wind/tactical variance so live runs are genuinely dynamic while recorded seeds are reproducible.");
    rules.push("Factual refueling pairing: USAF Flying Boom receivers (f15c, f16c, f22a, f35a, a10c, b52h, c17a, e3g, e7a, ec130h, kc46a, rc135w) pair with KC-135R/KC-46A boom; Probe-and-Drogue receivers (fa18c, ea18g, j10a, j20a, su57, rafale, typhoon, gripen, mirage2000) pair with KC-46A drogue; others have no refueling hardware.");
    guide.set("rules", std::move(rules));

    if (all || topic == "lifecycle") {
        Json metaFields;
        metaFields.set("title", "str — Human-readable scenario title (zh-CN or English)");
        metaFields.set("description", "str — Concise operational summary");
        metaFields.set("tags", "list[str] — Discovery tags (e.g. ['carrier', 'bvr', 'refuel'])");
        metaFields.set("origin_lat", "float — Geographic origin latitude (deg)");
        metaFields.set("origin_lon", "float — Geographic origin longitude (deg)");
        metaFields.set("local_solar_hour", "float — Local solar time 0..24 (default 14.2)");
        metaFields.set("weather", "str — 'clear' | 'few' | 'scattered' | 'broken' | 'overcast' | 'rain'");
        metaFields.set("sea_state", "int — NATO/Douglas sea state 0..6");
        metaFields.set("default_view", "str — 'realistic' | 'tacview'");
        guide.set("scenario_meta_fields", std::move(metaFields));

        Json hooks;
        hooks.set("setup(sim)", "Required. Spawns carriers, aircraft, datalinks, C2 roles, and initial behaviors.");
        hooks.set("on_step(sim, t, dt)", "Optional. Runs closed-loop logic at simulation time t (seconds) with step dt.");
        hooks.set("on_command(sim, cmd)", "Optional. Handles interactive commands forwarded from MCP live_sim_control or UI.");
        guide.set("hooks", std::move(hooks));
    }

    if (all || topic == "carriers" || topic == "aircraft" || topic == "behaviors" || topic == "commands") {
        Json simMethods;
        simMethods.set("sim.seed", "int — Active run seed (reproducible when specified, fresh random when omitted).");
        simMethods.set("sim.rng", "random.Random — Seeded per-run RNG for gusts, tactics, and spawn jitter.");
        simMethods.set("sim.set_environment(weather, sea_state, wind_speed_ms, wind_from_deg)", "Configure atmospheric and sea-surface state.");
        simMethods.set("sim.add_carrier(preset, lat, lon, heading_deg, speed_ms, sea_state)", "Spawn dynamic 6-DOF carrier: CV-16, CV-17, CV-18, CVN-68, CVN-76, CVN-78.");
        simMethods.set("sim.add_aircraft(callsign, aircraft_type, side, lat, lon, alt_m, heading_deg, airspeed_ms, fuel_fraction=0.8, loadout=None, behavior=None)", "Spawn any of the 35 JSBSim aircraft (call catalog_platforms first).");
        simMethods.set("sim.submit_behavior(callsign, behavior, **kwargs)", "Assign closed-loop behavior: bvr_patrol, awacs_orbit, tanker_orbit, carrier_case1, dogfight, none.");
        simMethods.set("sim.add_datalink(name, members, ...)", "Bind Link-16 / tactical datalink network across platforms.");
        simMethods.set("sim.bind_c2_role(callsign, role, strike_policy=...)", "Configure Agent/C2 role (ADMIN, QB, AVC, LRE, OBSERVER).");
        guide.set("sim_api", std::move(simMethods));
    }

    if (all || topic == "example") {
        guide.set("example_scenario_py", exampleScript);
    }

    return guide;
}

// -----------------------------------------------------------------------------
// Serialization helpers for snapshots and filesystem scenario entries
// -----------------------------------------------------------------------------

Json childRunToJson(const std::string& scenarioId, const ChildReplayRunInfo& r) {
    Json j;
    j.set("run_id", r.runId)
        .set("scenario_id", scenarioId)
        .set("created_at", r.createdAt)
        .set("seed", static_cast<double>(r.seed))
        .set("duration_s", r.durationS)
        .set("fsrec_path", r.fsrecPath);
    if (!r.scriptSha256.empty()) {
        j.set("script_sha256", r.scriptSha256);
    }
    return j;
}

Json scenarioSummaryToJson(const LiveScenarioSnapshot& s) {
    Json tags = Json::Array{};
    for (const auto& t : s.tags) tags.push(Json(t));

    Json files = Json::Array{};
    for (const auto& f : s.files) files.push(Json(f));

    Json j;
    j.set("id", s.id)
        .set("title", s.title.empty() ? s.id : s.title)
        .set("description", s.description)
        .set("tags", std::move(tags))
        .set("entry_file", s.entryFile.empty() ? "main.py" : s.entryFile)
        .set("files", std::move(files))
        .set("script_path", s.scriptPath)
        .set("origin_lat", s.originLatDeg)
        .set("origin_lon", s.originLonDeg)
        .set("local_solar_hour", s.localSolarHour)
        .set("weather", s.weather)
        .set("sea_state", s.seaState)
        .set("default_view", s.defaultView)
        .set("derived_run_count", static_cast<int>(s.derivedRuns.size()))
        .set("is_currently_running", s.isCurrentlyRunning);
    return j;
}

Json liveStatusToJson(const LiveRunStatusSnapshot& st) {
    Json ents = Json::Array{};
    for (const auto& e : st.entities) ents.push(Json(e));

    Json j;
    j.set("mode", st.mode)
        .set("active_scenario_id", st.activeScenarioId)
        .set("active_scenario_title", st.activeScenarioTitle)
        .set("active_child_run_id", st.activeChildRunId)
        .set("active_fsrec_path", st.activeFsrecPath)
        .set("recording_derived_replay", st.recordingDerivedReplay)
        .set("paused", st.paused)
        .set("seed", static_cast<double>(st.seed))
        .set("sim_time_s", st.simTimeS)
        .set("replay_duration_s", st.replayDurationS)
        .set("view_mode", st.viewMode)
        .set("weather", st.weather)
        .set("sea_state", st.seaState)
        .set("local_solar_hour", st.localSolarHour)
        .set("follow_slot", st.followSlot)
        .set("follow_entity", st.followEntityName)
        .set("entity_count", static_cast<int>(st.entityCount))
        .set("carrier_count", static_cast<int>(st.carrierCount))
        .set("entities", std::move(ents))
        .set("last_console_output", st.lastConsoleOutput)
        .set("last_console_is_error", st.lastConsoleIsError);
    return j;
}

// -----------------------------------------------------------------------------
// HTTP request / response types & framing
// -----------------------------------------------------------------------------

struct HttpRequest {
    std::string method;
    std::string target;
    std::string path;
    std::string query;
    std::unordered_map<std::string, std::string> headers;
    std::string body;
};

struct HttpResponse {
    int statusCode = 200;
    std::string statusText = "OK";
    std::string contentType = "application/json; charset=utf-8";
    std::vector<std::pair<std::string, std::string>> extraHeaders;
    std::string body;
};

bool sendAllBytes(SocketHandle s, const char* data, std::size_t len) {
    std::size_t sent = 0;
    while (sent < len) {
#ifdef _WIN32
        const int n = ::send(s, data + sent, static_cast<int>(std::min<std::size_t>(len - sent, 65536u)), 0);
#else
        const ssize_t n = ::send(s, data + sent, std::min<std::size_t>(len - sent, 65536u), MSG_NOSIGNAL);
#endif
        if (n <= 0) return false;
        sent += static_cast<std::size_t>(n);
    }
    return true;
}

bool decodeChunkedBody(const std::string& raw, std::string& decodedOut) {
    decodedOut.clear();
    std::size_t pos = 0;
    while (pos < raw.size()) {
        const std::size_t lineEnd = raw.find("\r\n", pos);
        if (lineEnd == std::string::npos) return false;
        std::string sizeToken = trimAscii(raw.substr(pos, lineEnd - pos));
        const std::size_t semi = sizeToken.find(';');
        if (semi != std::string::npos) sizeToken.resize(semi);
        if (sizeToken.empty()) return false;
        char* endPtr = nullptr;
        const unsigned long chunkSize = std::strtoul(sizeToken.c_str(), &endPtr, 16);
        if (!endPtr || *endPtr != '\0') return false;
        pos = lineEnd + 2;
        if (chunkSize == 0) {
            return true;
        }
        if (decodedOut.size() + chunkSize > kMaxHttpBodyBytes) return false;
        if (pos + chunkSize + 2 > raw.size()) return false;
        decodedOut.append(raw, pos, static_cast<std::size_t>(chunkSize));
        pos += static_cast<std::size_t>(chunkSize);
        if (raw[pos] != '\r' || raw[pos + 1] != '\n') return false;
        pos += 2;
    }
    return false;
}

bool readHttpRequest(SocketHandle s, HttpRequest& reqOut) {
    std::string buf;
    buf.reserve(4096);
    char tmp[4096];
    std::size_t headerEnd = std::string::npos;

    while (headerEnd == std::string::npos) {
        const auto n = ::recv(s, tmp, sizeof(tmp), 0);
        if (n <= 0) return false;
        buf.append(tmp, static_cast<std::size_t>(n));
        if (buf.size() > kMaxHttpHeaderBytes + kMaxHttpBodyBytes) return false;
        headerEnd = buf.find("\r\n\r\n");
        if (headerEnd == std::string::npos && buf.size() > kMaxHttpHeaderBytes) return false;
    }

    const std::string headerBlock = buf.substr(0, headerEnd);
    std::string bodyBuf = buf.substr(headerEnd + 4);

    // Parse request line
    const std::size_t firstCrlf = headerBlock.find("\r\n");
    const std::string reqLine = (firstCrlf == std::string::npos) ? headerBlock : headerBlock.substr(0, firstCrlf);
    const std::size_t sp1 = reqLine.find(' ');
    const std::size_t sp2 = (sp1 == std::string::npos) ? std::string::npos : reqLine.find(' ', sp1 + 1);
    if (sp1 == std::string::npos || sp2 == std::string::npos) return false;

    reqOut.method = toUpperAscii(reqLine.substr(0, sp1));
    reqOut.target = reqLine.substr(sp1 + 1, sp2 - sp1 - 1);
    const std::size_t qPos = reqOut.target.find('?');
    if (qPos == std::string::npos) {
        reqOut.path = reqOut.target;
        reqOut.query.clear();
    } else {
        reqOut.path = reqOut.target.substr(0, qPos);
        reqOut.query = reqOut.target.substr(qPos + 1);
    }

    // Parse headers
    reqOut.headers.clear();
    if (firstCrlf != std::string::npos) {
        std::size_t pos = firstCrlf + 2;
        while (pos < headerBlock.size()) {
            std::size_t next = headerBlock.find("\r\n", pos);
            if (next == std::string::npos) next = headerBlock.size();
            const std::string_view line(headerBlock.data() + pos, next - pos);
            const std::size_t colon = line.find(':');
            if (colon != std::string_view::npos) {
                reqOut.headers[toLowerAscii(trimAscii(line.substr(0, colon)))] = trimAscii(line.substr(colon + 1));
            }
            pos = next + 2;
        }
    }

    // Read body according to Transfer-Encoding or Content-Length
    const auto teIt = reqOut.headers.find("transfer-encoding");
    if (teIt != reqOut.headers.end() && toLowerAscii(teIt->second).find("chunked") != std::string::npos) {
        while (bodyBuf.find("0\r\n\r\n") == std::string::npos && bodyBuf.size() <= kMaxHttpBodyBytes) {
            const auto n = ::recv(s, tmp, sizeof(tmp), 0);
            if (n <= 0) break;
            bodyBuf.append(tmp, static_cast<std::size_t>(n));
        }
        if (!decodeChunkedBody(bodyBuf, reqOut.body)) return false;
        return true;
    }

    std::size_t contentLen = 0;
    const auto clIt = reqOut.headers.find("content-length");
    if (clIt != reqOut.headers.end()) {
        char* endPtr = nullptr;
        const unsigned long long parsed = std::strtoull(clIt->second.c_str(), &endPtr, 10);
        if (!endPtr || *endPtr != '\0' || parsed > kMaxHttpBodyBytes) return false;
        contentLen = static_cast<std::size_t>(parsed);
    }

    while (bodyBuf.size() < contentLen) {
        const auto n = ::recv(s, tmp, sizeof(tmp), 0);
        if (n <= 0) return false;
        bodyBuf.append(tmp, static_cast<std::size_t>(n));
    }
    reqOut.body = bodyBuf.substr(0, contentLen);
    return true;
}

void writeHttpResponse(SocketHandle s, const HttpResponse& resp) {
    std::ostringstream oss;
    oss << "HTTP/1.1 " << resp.statusCode << ' ' << resp.statusText << "\r\n";
    if (!resp.contentType.empty()) {
        oss << "Content-Type: " << resp.contentType << "\r\n";
    }
    oss << "Content-Length: " << resp.body.size() << "\r\n";
    oss << "Connection: close\r\n";
    oss << "Access-Control-Allow-Origin: *\r\n";
    oss << "Access-Control-Allow-Methods: GET, POST, DELETE, OPTIONS\r\n";
    oss << "Access-Control-Allow-Headers: Content-Type, Accept, Mcp-Session-Id, MCP-Protocol-Version\r\n";
    oss << "Access-Control-Expose-Headers: Mcp-Session-Id\r\n";
    for (const auto& [k, v] : resp.extraHeaders) {
        oss << k << ": " << v << "\r\n";
    }
    oss << "\r\n";
    const std::string header = oss.str();
    sendAllBytes(s, header.data(), header.size());
    if (!resp.body.empty()) {
        sendAllBytes(s, resp.body.data(), resp.body.size());
    }
}

// -----------------------------------------------------------------------------
// MCP Tool Schema Definitions (12 live-scenario & built-in viewer control tools)
// -----------------------------------------------------------------------------

Json makeProp(std::string type, std::string desc) {
    Json p;
    p.set("type", std::move(type)).set("description", std::move(desc));
    return p;
}

Json makeEnumProp(std::string type, std::initializer_list<const char*> values, std::string desc) {
    Json arr = Json::Array{};
    for (const char* v : values) arr.push(Json(v));
    Json p;
    p.set("type", std::move(type)).set("enum", std::move(arr)).set("description", std::move(desc));
    return p;
}

Json makeToolDef(const char* name,
                 const char* description,
                 Json properties,
                 std::initializer_list<const char*> required = {}) {
    Json schema;
    schema.set("type", "object");
    schema.set("properties", std::move(properties));
    if (required.size() > 0) {
        Json req = Json::Array{};
        for (const char* r : required) req.push(Json(r));
        schema.set("required", std::move(req));
    }
    schema.set("additionalProperties", false);

    Json def;
    def.set("name", name)
        .set("description", description)
        .set("inputSchema", std::move(schema));
    return def;
}

Json buildMcpToolDefinitions() {
    Json tools = Json::Array{};

    // 1. scenario_list
    {
        Json props = Json::Object{};
        props.set("tag", makeProp("string", "Optional tag filter (case-insensitive)."));
        props.set("search", makeProp("string", "Optional substring filter matching scenario id, title, description, or tags."));
        tools.push(makeToolDef(
            "scenario_list",
            "List all executable Python Live Scenarios (scenarios/<id>/scenario.py) with metadata, derived child replay count, and live running flag. Never exposes standalone orphan replays.",
            std::move(props)));
    }

    // 2. scenario_get
    {
        Json props = Json::Object{};
        props.set("scenario_id", makeProp("string", "Live Scenario identifier (directory slug under scenarios/)."));
        tools.push(makeToolDef(
            "scenario_get",
            "Get full metadata, complete Python source code of scenarios/<scenario_id>/scenario.py, and its strictly nested child derived_runs list.",
            std::move(props),
            {"scenario_id"}));
    }

    // 3. scenario_create
    {
        Json props = Json::Object{};
        props.set("id", makeProp("string", "Unique Live Scenario slug ([A-Za-z0-9][A-Za-z0-9_-]{0,63})."));
        props.set("python_code", makeProp("string", "Optional Python source code for scenarios/<id>/main.py (omit to create a blank empty-Earth main.py project with def setup(sim): pass)."));
        props.set("code", makeProp("string", "Optional alias for python_code."));
        props.set("title", makeProp("string", "Optional human-readable title used when creating a blank empty-Earth scenario without python_code."));
        props.set("description", makeProp("string", "Optional description used when creating a blank empty-Earth scenario without python_code."));
        props.set("files", makeProp("object", "Optional map of relative POSIX paths (e.g. {'carriers/fleet.py': '...', 'params.json': '...'}) to UTF-8 content written atomically into the project."));
        props.set("overwrite", makeProp("boolean", "Allow overwriting an existing scenario_id (default: false)."));
        props.set("run_immediately", makeProp("boolean", "Immediately start 1x real-time calculation after creation (default: false)."));
        props.set("seed", makeProp("integer", "Optional deterministic seed when run_immediately is true."));
        props.set("record_derived_replay", makeProp("boolean", "Record a child derived replay under scenarios/<id>/runs/ when run_immediately is true (default: false)."));
        props.set("view_mode", makeEnumProp("string", {"realistic", "tacview"}, "Optional Viewer observation mode when run_immediately is true."));
        tools.push(makeToolDef(
            "scenario_create",
            "Create a Live Scenario project directory scenarios/<id>/ (defaulting to main.py; omitting python_code creates a blank empty-Earth project; optional files dict writes multi-file projects atomically), immediately refresh the open Viewer, and optionally start 1x real-time calculation.",
            std::move(props),
            {"id"}));
    }

    // 4. scenario_update
    {
        Json props = Json::Object{};
        props.set("scenario_id", makeProp("string", "Existing Live Scenario identifier."));
        props.set("python_code", makeProp("string", "Updated Python source code for scenarios/<scenario_id>/scenario.py (syntax-validated before writing)."));
        props.set("restart_live", makeProp("boolean", "Immediately restart live 1x calculation after saving (default: false)."));
        props.set("seed", makeProp("integer", "Optional deterministic seed when restart_live is true."));
        props.set("record_derived_replay", makeProp("boolean", "Record a derived child replay when restart_live is true (default: false)."));
        props.set("view_mode", makeEnumProp("string", {"realistic", "tacview"}, "Optional Viewer observation mode when restart_live is true."));
        tools.push(makeToolDef(
            "scenario_update",
            "Syntax-validate and update scenarios/<scenario_id>/scenario.py, notify the open Viewer to reload the editor buffer and scenario list, and optionally restart real-time calculation.",
            std::move(props),
            {"scenario_id", "python_code"}));
    }

    // 5. scenario_delete
    {
        Json props = Json::Object{};
        props.set("scenario_id", makeProp("string", "Live Scenario identifier to delete along with all of its derived child runs/."));
        tools.push(makeToolDef(
            "scenario_delete",
            "Delete scenarios/<scenario_id>/ completely (including its derived child runs/ so zero orphan replays remain) and immediately notify the open Viewer.",
            std::move(props),
            {"scenario_id"}));
    }

    // 6. scenario_run_live
    {
        Json props = Json::Object{};
        props.set("scenario_id", makeProp("string", "Live Scenario identifier to start in 1x real-time calculation."));
        props.set("seed", makeProp("integer", "Optional integer seed; omit for fresh random seed variance."));
        props.set("record_derived_replay", makeProp("boolean", "When true, record a derived child replay strictly inside scenarios/<scenario_id>/runs/ (default: false)."));
        props.set("view_mode", makeEnumProp("string", {"realistic", "tacview"}, "Observation mode ('realistic' default or 'tacview')."));
        tools.push(makeToolDef(
            "scenario_run_live",
            "Command the open Viewer to immediately start 1x real-time calculation of scenarios/<scenario_id>/scenario.py with optional seed and derived child replay recording.",
            std::move(props),
            {"scenario_id"}));
    }

    // 7. live_sim_control
    {
        Json props = Json::Object{};
        props.set("action", makeEnumProp(
            "string",
            {"status", "pause", "resume", "step", "stop", "restart_new_seed",
             "follow_entity", "set_view_mode", "set_environment", "send_scenario_command"},
            "Live simulation or Viewer control action."));
        props.set("params", makeProp(
            "object",
            "Optional action parameters (e.g. {steps:1}, {seed:42}, {entity:'viper-1'|slot:0}, {view_mode:'tacview'}, {weather:'few',sea_state:3,local_solar_hour:14.2}, {command:'launch_alert',entity:'shark-1',args:{}})."));
        tools.push(makeToolDef(
            "live_sim_control",
            "Inspect live status or control the currently running real-time simulation and Viewer (pause/resume/step/stop/restart_new_seed/follow_entity/set_view_mode/set_environment/send_scenario_command).",
            std::move(props),
            {"action"}));
    }

    // 8. scenario_replay_child_run
    {
        Json props = Json::Object{};
        props.set("scenario_id", makeProp("string", "Parent Live Scenario identifier."));
        props.set("run_id", makeProp("string", "Derived child replay run_id strictly located under scenarios/<scenario_id>/runs/."));
        props.set("view_mode", makeEnumProp("string", {"realistic", "tacview"}, "Optional Viewer observation mode."));
        tools.push(makeToolDef(
            "scenario_replay_child_run",
            "Play back a specific derived child replay run_id strictly belonging to scenario_id in the open Viewer.",
            std::move(props),
            {"scenario_id", "run_id"}));
    }

    // 9. scenario_delete_child_run
    {
        Json props = Json::Object{};
        props.set("scenario_id", makeProp("string", "Parent Live Scenario identifier."));
        props.set("run_id", makeProp("string", "Derived child replay run_id to delete from scenarios/<scenario_id>/runs/."));
        tools.push(makeToolDef(
            "scenario_delete_child_run",
            "Delete a specific derived child replay run_id (and its companion sidecars) belonging to scenario_id and refresh the Viewer.",
            std::move(props),
            {"scenario_id", "run_id"}));
    }

    // 10. catalog_platforms
    {
        Json props = Json::Object{};
        props.set("role", makeProp("string", "Optional role filter (e.g. fighter, tanker, awacs, carrier_catobar, bomber, airlift, electronic_warfare, isr_recon, rotorcraft, uav)."));
        props.set("carrier_capable", makeProp("boolean", "Optional filter for carrier-capable aircraft (CATOBAR or deck VTOL)."));
        props.set("tanker_capable", makeProp("boolean", "Optional filter for aerial refueling tankers (KC-135R, KC-46A)."));
        props.set("refuel_hardware", makeEnumProp("string", {"boom", "drogue", "none"}, "Optional filter by factual receiver aerial refueling hardware."));
        props.set("include_details", makeProp("boolean", "Include per-payload card details and loadouts (default: true)."));
        tools.push(makeToolDef(
            "catalog_platforms",
            "Dynamically inspect aircraft/* for all 35+ aircraft IDs, roles, carrier applicability, factual aerial refueling hardware (boom/drogue/none), tanker capabilities, payloads, and loadouts.",
            std::move(props)));
    }

    // 11. catalog_carriers
    {
        Json props = Json::Object{};
        props.set("navy", makeEnumProp("string", {"USN", "PLAN"}, "Optional navy filter ('USN' or 'PLAN')."));
        props.set("launch_system", makeEnumProp("string", {"steam_catapult", "emals", "stobar_ski_jump"}, "Optional launch system filter."));
        tools.push(makeToolDef(
            "catalog_carriers",
            "Inspect all 6 operational USN & PLAN aircraft carrier presets (CV-16, CV-17, CV-18, CVN-68, CVN-76, CVN-78) with exact deck geometry, EMALS/steam/ski-jump launch specs, and arresting wires.",
            std::move(props)));
    }

    // 12. get_python_api_guide
    {
        Json props = Json::Object{};
        props.set("topic", makeEnumProp(
            "string",
            {"all", "lifecycle", "carriers", "aircraft", "behaviors", "commands", "example"},
            "Section of the fsim.live_scenario Python authoring reference to return (default: 'all')."));
        tools.push(makeToolDef(
            "get_python_api_guide",
            "Return the complete fsim.live_scenario Python API cheatsheet, factual refueling/carrier rules, and runnable scenario template so AI agents write valid live scenarios on the first try.",
            std::move(props)));
    }

    // 13. scenario_list_files
    {
        Json props = Json::Object{};
        props.set("scenario_id", makeProp("string", "Live Scenario identifier (directory slug under scenarios/)."));
        tools.push(makeToolDef(
            "scenario_list_files",
            "List all project files inside scenarios/<scenario_id>/ (sorted relative POSIX paths, entry script first; excludes runs/, __pycache__, dotfiles, and .codex).",
            std::move(props),
            {"scenario_id"}));
    }

    // 14. scenario_read_file
    {
        Json props = Json::Object{};
        props.set("scenario_id", makeProp("string", "Live Scenario identifier."));
        props.set("path", makeProp("string", "Relative POSIX path inside scenarios/<scenario_id>/ (e.g. 'main.py', 'carriers/fleet.py', 'params.json')."));
        tools.push(makeToolDef(
            "scenario_read_file",
            "Read UTF-8 source/data content of a file inside scenarios/<scenario_id>/ (rejects path traversal, runs/, and .codex).",
            std::move(props),
            {"scenario_id", "path"}));
    }

    // 15. scenario_write_file
    {
        Json props = Json::Object{};
        props.set("scenario_id", makeProp("string", "Existing Live Scenario identifier."));
        props.set("path", makeProp("string", "Safe relative POSIX path inside scenarios/<scenario_id>/ (e.g. 'carriers/fleet.py', 'params.json')."));
        props.set("content", makeProp("string", "UTF-8 file content to write atomically (Python files are AST syntax-validated; entry scripts also validate SCENARIO_META and def setup)."));
        props.set("restart_live", makeProp("boolean", "Immediately restart live 1x calculation after saving (default: false)."));
        props.set("seed", makeProp("integer", "Optional deterministic seed when restart_live is true."));
        props.set("record_derived_replay", makeProp("boolean", "Record a derived child replay when restart_live is true (default: false)."));
        props.set("view_mode", makeEnumProp("string", {"realistic", "tacview"}, "Optional Viewer observation mode when restart_live is true."));
        tools.push(makeToolDef(
            "scenario_write_file",
            "Create or update a file inside a multi-file scenario project scenarios/<scenario_id>/ with path safety and Python AST validation, and refresh the open Viewer.",
            std::move(props),
            {"scenario_id", "path", "content"}));
    }

    // 16. scenario_delete_file
    {
        Json props = Json::Object{};
        props.set("scenario_id", makeProp("string", "Existing Live Scenario identifier."));
        props.set("path", makeProp("string", "Relative POSIX path of the non-entry file to delete inside scenarios/<scenario_id>/."));
        tools.push(makeToolDef(
            "scenario_delete_file",
            "Delete a non-entry file inside scenarios/<scenario_id>/ (refuses deleting the entry script or anything inside runs/) and refresh the open Viewer.",
            std::move(props),
            {"scenario_id", "path"}));
    }

    return tools;
}

} // namespace

// -----------------------------------------------------------------------------
// Public helper functions
// -----------------------------------------------------------------------------

const char* viewerCommandKindName(ViewerCommandKind kind) noexcept {
    switch (kind) {
    case ViewerCommandKind::None: return "None";
    case ViewerCommandKind::ReloadScenarioRegistry: return "ReloadScenarioRegistry";
    case ViewerCommandKind::RunLiveScenario: return "RunLiveScenario";
    case ViewerCommandKind::ReplayChildRun: return "ReplayChildRun";
    case ViewerCommandKind::StopSession: return "StopSession";
    case ViewerCommandKind::PauseResume: return "PauseResume";
    case ViewerCommandKind::StepFrame: return "StepFrame";
    case ViewerCommandKind::RestartNewSeed: return "RestartNewSeed";
    case ViewerCommandKind::FollowEntity: return "FollowEntity";
    case ViewerCommandKind::SetViewMode: return "SetViewMode";
    case ViewerCommandKind::SetEnvironment: return "SetEnvironment";
    case ViewerCommandKind::ForwardScenarioCommand: return "ForwardScenarioCommand";
    }
    return "Unknown";
}

std::uint16_t ViewerControlServer::resolveConfiguredPort(std::uint16_t defaultPort) noexcept {
    const char* envVal = std::getenv("FSIM_MCP_PORT");
    if (!envVal || !*envVal) return defaultPort;
    char* endPtr = nullptr;
    const long parsed = std::strtol(envVal, &endPtr, 10);
    if (!endPtr || *endPtr != '\0' || parsed < 1 || parsed > 65535) return defaultPort;
    return static_cast<std::uint16_t>(parsed);
}

bool ViewerControlServer::isValidScenarioId(const std::string& id) noexcept {
    if (id.empty() || id.size() > 64u) return false;
    if (!std::isalnum(static_cast<unsigned char>(id[0]))) return false;
    for (char c : id) {
        const unsigned char uc = static_cast<unsigned char>(c);
        if (!std::isalnum(uc) && c != '_' && c != '-') return false;
    }
    const std::string low = toLowerAscii(id);
    if (low == "runs" || low == "con" || low == "prn" || low == "aux" || low == "nul") return false;
    if (low.size() == 4 && (low.rfind("com", 0) == 0 || low.rfind("lpt", 0) == 0) &&
        std::isdigit(static_cast<unsigned char>(low[3])) && low[3] != '0') {
        return false;
    }
    return true;
}

bool ViewerControlServer::isValidRunId(const std::string& runId) noexcept {
    if (runId.empty() || runId.size() > 96u) return false;
    if (!std::isalnum(static_cast<unsigned char>(runId[0]))) return false;
    if (runId.find("..") != std::string::npos) return false;
    for (char c : runId) {
        const unsigned char uc = static_cast<unsigned char>(c);
        if (!std::isalnum(uc) && c != '_' && c != '-' && c != '.') return false;
    }
    return true;
}

std::filesystem::path ViewerControlServer::resolveEntryScript(const std::filesystem::path& projectDir) {
    std::error_code ec;
    if (projectDir.empty() || containsRestrictedPathSegment(projectDir) ||
        !std::filesystem::is_directory(projectDir, ec)) {
        return {};
    }
    const std::filesystem::path mainPy = projectDir / "main.py";
    if (std::filesystem::is_regular_file(mainPy, ec)) {
        return mainPy;
    }
    ec.clear();
    const std::filesystem::path legacyPy = projectDir / "scenario.py";
    if (std::filesystem::is_regular_file(legacyPy, ec)) {
        return legacyPy;
    }
    return {};
}

bool ViewerControlServer::isSafeProjectRelativePath(const std::string& rawPath,
                                                    std::string& normalizedPosixOut,
                                                    std::string* reasonOut) {
    normalizedPosixOut.clear();
    auto fail = [&](const std::string& msg) {
        if (reasonOut) *reasonOut = msg;
        return false;
    };

    const std::string trimmed = trimAscii(rawPath);
    if (trimmed.empty()) return fail("project file path must not be empty");
    if (trimmed.size() > 256u) return fail("project file path exceeds maximum length (256)");
    if (trimmed.find('\0') != std::string::npos) return fail("project file path must not contain NUL bytes");
    if (trimmed[0] == '/' || trimmed[0] == '\\') return fail("absolute project file path is forbidden");
    if (trimmed.find(':') != std::string::npos) return fail("drive-qualified or colon path is forbidden");

    std::string posix = trimmed;
    std::replace(posix.begin(), posix.end(), '\\', '/');

    std::vector<std::string> segments;
    std::size_t start = 0;
    while (start <= posix.size()) {
        const std::size_t slash = posix.find('/', start);
        const std::string seg = (slash == std::string::npos)
            ? posix.substr(start)
            : posix.substr(start, slash - start);
        if (seg.empty()) return fail("empty path segment or trailing slash is forbidden");
        if (seg == "." || seg == "..") return fail("path traversal segment is forbidden");
        const std::string low = toLowerAscii(seg);
        if (low == ".codex") return fail("access to restricted .codex directory is forbidden");
        if (seg[0] == '.') return fail("hidden file or directory segment is forbidden");
        if (low == "__pycache__") return fail("__pycache__ path is forbidden");

        for (char c : seg) {
            const unsigned char uc = static_cast<unsigned char>(c);
            if (uc < 0x20u || c == '<' || c == '>' || c == ':' || c == '"' || c == '|' || c == '?' || c == '*') {
                return fail("invalid character in project file path");
            }
        }
        const std::size_t dot = low.find('.');
        const std::string stem = (dot == std::string::npos) ? low : low.substr(0, dot);
        if (stem == "con" || stem == "prn" || stem == "aux" || stem == "nul") {
            return fail("reserved filename is forbidden");
        }
        if (stem.size() == 4u && (stem.rfind("com", 0) == 0 || stem.rfind("lpt", 0) == 0) &&
            std::isdigit(static_cast<unsigned char>(stem[3])) && stem[3] != '0') {
            return fail("reserved device filename is forbidden");
        }
        segments.push_back(seg);
        if (slash == std::string::npos) break;
        start = slash + 1u;
    }

    if (segments.empty()) return fail("project file path must not be empty");
    if (toLowerAscii(segments[0]) == "runs") {
        return fail("direct project file access inside runs/ is forbidden");
    }

    for (std::size_t i = 0; i < segments.size(); ++i) {
        if (i > 0u) normalizedPosixOut.push_back('/');
        normalizedPosixOut += segments[i];
    }
    return true;
}

std::vector<std::string> ViewerControlServer::listProjectFiles(const std::filesystem::path& projectDir) {
    std::vector<std::string> files;
    std::error_code ec;
    if (projectDir.empty() || containsRestrictedPathSegment(projectDir) ||
        !std::filesystem::is_directory(projectDir, ec)) {
        return files;
    }

    const auto entryPath = resolveEntryScript(projectDir);
    const std::string entryName = entryPath.empty() ? std::string{} : entryPath.filename().string();

    const std::filesystem::path canonRoot = std::filesystem::weakly_canonical(projectDir, ec);
    const std::filesystem::path root = ec ? projectDir : canonRoot;
    ec.clear();

    try {
        std::filesystem::recursive_directory_iterator it(
            root, std::filesystem::directory_options::skip_permission_denied, ec);
        std::filesystem::recursive_directory_iterator end;
        while (!ec && it != end) {
            try {
                const auto& p = it->path();
                const std::string fname = p.filename().string();
                const std::string low = toLowerAscii(fname);
                if (fname.empty() || fname[0] == '.' || low == "runs" || low == "__pycache__" || low == ".codex") {
                    if (it->is_directory(ec)) {
                        it.disable_recursion_pending();
                    }
                    ec.clear();
                    it.increment(ec);
                    continue;
                }
                if (it->is_regular_file(ec)) {
                    const std::filesystem::path rel = std::filesystem::relative(p, root, ec);
                    if (!ec && !rel.empty()) {
                        const std::string relStr = rel.generic_string();
                        std::string norm;
                        if (isSafeProjectRelativePath(relStr, norm, nullptr)) {
                            files.push_back(std::move(norm));
                        }
                    }
                }
                ec.clear();
            } catch (...) {
                ec.clear();
            }
            it.increment(ec);
        }
    } catch (...) {
    }

    std::sort(files.begin(), files.end());
    files.erase(std::unique(files.begin(), files.end()), files.end());
    if (!entryName.empty()) {
        auto pos = std::find(files.begin(), files.end(), entryName);
        if (pos != files.end() && pos != files.begin()) {
            std::string first = std::move(*pos);
            files.erase(pos);
            files.insert(files.begin(), std::move(first));
        }
    }
    return files;
}

std::string ViewerControlServer::makeBlankScenarioSource(const std::string& scenarioId,
                                                         const std::string& title,
                                                         const std::string& description) {
    const std::string cleanTitle = trimAscii(title).empty() ? scenarioId : trimAscii(title);
    const std::string cleanDesc = trimAscii(description);
    std::ostringstream oss;
    oss << "\"\"\"Live Scenario project entry point.\"\"\"\n\n"
        << "SCENARIO_META = {\n"
        << "    \"title\": " << Json(cleanTitle).dump() << ",\n"
        << "    \"description\": " << Json(cleanDesc).dump() << ",\n"
        << "    \"tags\": [\"live\"],\n"
        << "    \"origin_lat\": 22.0,\n"
        << "    \"origin_lon\": 112.0,\n"
        << "    \"local_solar_hour\": 14.2,\n"
        << "    \"weather\": \"few\",\n"
        << "    \"sea_state\": 3,\n"
        << "    \"default_view\": \"realistic\",\n"
        << "    \"duration_s\": 240.0,\n"
        << "}\n\n\n"
        << "def setup(sim):\n"
        << "    pass\n\n\n"
        << "def on_step(sim, t, dt):\n"
        << "    pass\n";
    return oss.str();
}

bool ViewerControlServer::parseScenarioMetaFromSource(const std::string& pythonSource,
                                                      const std::string& fallbackId,
                                                      LiveScenarioSnapshot& outMeta) {
    outMeta.id = fallbackId;
    outMeta.title = fallbackId;
    outMeta.description.clear();
    outMeta.tags.clear();
    outMeta.originLatDeg = 37.6;
    outMeta.originLonDeg = -122.4;
    outMeta.localSolarHour = 14.2;
    outMeta.weather = "few";
    outMeta.seaState = 3;
    outMeta.defaultView = "realistic";

    const std::size_t bracePos = findScenarioMetaBrace(pythonSource);
    if (bracePos == std::string_view::npos) return false;

    PyLiteralParser parser(pythonSource, bracePos);
    Json meta;
    if (!parser.parseValue(meta) || !meta.isObject()) return false;

    try {
        outMeta.title = meta.string("title", outMeta.title);
        if (outMeta.title.empty()) outMeta.title = fallbackId;
        if (meta.has("description")) outMeta.description = meta.string("description", "");
        else if (meta.has("summary")) outMeta.description = meta.string("summary", "");

        if (const Json* tagsVal = meta.find("tags"); tagsVal && tagsVal->isArray()) {
            for (const auto& t : tagsVal->asArray()) {
                if (t.isString() && !t.asString().empty()) {
                    outMeta.tags.push_back(t.asString());
                }
            }
        }
        outMeta.originLatDeg = meta.number("origin_lat", outMeta.originLatDeg);
        outMeta.originLonDeg = meta.number("origin_lon", outMeta.originLonDeg);
        outMeta.localSolarHour = meta.number("local_solar_hour", outMeta.localSolarHour);
        outMeta.weather = normalizeWeather(meta.string("weather", outMeta.weather));
        outMeta.seaState = std::clamp(static_cast<int>(std::lround(meta.number("sea_state", outMeta.seaState))), 0, 6);
        outMeta.defaultView = normalizeViewMode(meta.string("default_view", outMeta.defaultView));
    } catch (...) {
        return false;
    }
    return true;
}

std::vector<LiveScenarioSnapshot> ViewerControlServer::scanScenariosDirectory(
    const std::filesystem::path& scenariosDir,
    const std::string& activeScenarioId) {
    std::vector<LiveScenarioSnapshot> results;
    std::error_code ec;
    if (scenariosDir.empty() || containsRestrictedPathSegment(scenariosDir) ||
        !std::filesystem::is_directory(scenariosDir, ec)) {
        return results;
    }

    for (const auto& entry : std::filesystem::directory_iterator(scenariosDir, ec)) {
        try {
            if (!entry.is_directory(ec)) continue;
            const std::string id = entry.path().filename().string();
            if (!isValidScenarioId(id)) continue;

            const std::filesystem::path scriptPath = resolveEntryScript(entry.path());
            if (scriptPath.empty() || !std::filesystem::is_regular_file(scriptPath, ec)) continue;

            LiveScenarioSnapshot item;
            std::string src;
            if (readFileText(scriptPath, src)) {
                parseScenarioMetaFromSource(src, id, item);
            } else {
                item.id = id;
                item.title = id;
            }
            item.scriptPath = normalizePathString(scriptPath);
            item.entryFile = scriptPath.filename().string();
            item.files = listProjectFiles(entry.path());
            item.isCurrentlyRunning = (!activeScenarioId.empty() && id == activeScenarioId);

            // Strictly scan derived child replays ONLY inside scenarios/<id>/runs/*.fsrec.
            const std::filesystem::path runsDir = entry.path() / "runs";
            if (std::filesystem::is_directory(runsDir, ec)) {
                for (const auto& runEntry : std::filesystem::directory_iterator(runsDir, ec)) {
                    if (!runEntry.is_regular_file(ec)) continue;
                    const auto& fsrecPath = runEntry.path();
                    if (toLowerAscii(fsrecPath.extension().string()) != ".fsrec") continue;
                    const std::string stem = fsrecPath.stem().string();
                    if (!isValidRunId(stem)) continue;

                    ChildReplayRunInfo run;
                    run.runId = stem;
                    run.fsrecPath = normalizePathString(fsrecPath);
                    run.createdAt = fileMtimeIso8601Utc(fsrecPath);
                    run.seed = 0;
                    run.durationS = 0.0;

                    // Companion metadata written by scenario_runner.py: <run_id>.run.json
                    std::filesystem::path metaPath = runsDir / (stem + ".run.json");
                    if (!std::filesystem::is_regular_file(metaPath, ec)) {
                        metaPath = std::filesystem::path(fsrecPath.string() + ".run.json");
                    }
                    std::string metaText;
                    if (std::filesystem::is_regular_file(metaPath, ec) && readFileText(metaPath, metaText, 128u * 1024u)) {
                        try {
                            const Json mj = Json::parse(metaText, metaPath.filename().string());
                            if (mj.isObject()) {
                                const std::string declaredId = mj.string("run_id", stem);
                                if (isValidRunId(declaredId)) run.runId = declaredId;
                                run.createdAt = mj.string("created_at", run.createdAt);
                                run.seed = static_cast<std::uint64_t>(std::max(0.0, mj.number("seed", 0.0)));
                                run.durationS = std::max(0.0, mj.number("duration_s", 0.0));
                                run.scriptSha256 = mj.string("script_sha256", "");
                            }
                        } catch (...) {
                        }
                    }
                    item.derivedRuns.push_back(std::move(run));
                }
                std::sort(item.derivedRuns.begin(), item.derivedRuns.end(),
                          [](const ChildReplayRunInfo& a, const ChildReplayRunInfo& b) {
                              if (a.createdAt != b.createdAt) return a.createdAt > b.createdAt;
                              return a.runId > b.runId;
                          });
            }

            results.push_back(std::move(item));
        } catch (...) {
            ec.clear();
        }
    }

    std::sort(results.begin(), results.end(),
              [](const LiveScenarioSnapshot& a, const LiveScenarioSnapshot& b) {
                  return a.id < b.id;
              });
    return results;
}

// -----------------------------------------------------------------------------
// ViewerControlServer::Impl
// -----------------------------------------------------------------------------

struct ViewerControlServer::Impl {
    struct CommandSlot {
        std::mutex mu;
        std::condition_variable cv;
        bool completed = false;
        bool ok = false;
        std::string resultJson;
        std::string errorMessage;
    };

    ViewerControlConfig config;
    std::filesystem::path scenariosDir;
    std::filesystem::path aircraftDir;
    std::filesystem::path assetsDir;
    std::string sessionId = "fsim-viewer-session-1";

    std::atomic<bool> running{false};
    std::atomic<bool> stopRequested{false};
    std::atomic<std::uint16_t> boundPort{0};
    SocketHandle listenSock = kInvalidSocket;

    std::thread acceptThread;
    std::vector<std::thread> workerThreads;
    std::mutex sockQueueMu;
    std::condition_variable sockQueueCv;
    std::deque<SocketHandle> sockQueue;

    mutable std::mutex stateMu;
    std::vector<LiveScenarioSnapshot> cachedScenarios;
    LiveRunStatusSnapshot liveStatus;

    mutable std::mutex cmdMu;
    std::uint64_t nextCommandId = 1;
    std::deque<ViewerControlCommand> pendingCommands;
    std::unordered_map<std::uint64_t, std::shared_ptr<CommandSlot>> awaitingSlots;
    std::atomic<bool> consumerSeen{false};

    std::string baseUrl() const {
        return "http://" + config.bindAddress + ":" + std::to_string(boundPort.load(std::memory_order_relaxed));
    }

    std::string endpointUrl() const {
        return baseUrl() + "/mcp";
    }

    // Enqueue command for main.cpp and synchronously wait for completeCommand() up to timeoutMs.
    bool dispatchToViewer(ViewerControlCommand cmd,
                          int timeoutMs,
                          Json& resultOut,
                          std::string& errorOut,
                          bool& timedOutOut) {
        timedOutOut = false;
        auto slot = std::make_shared<CommandSlot>();
        {
            std::lock_guard<std::mutex> lock(cmdMu);
            cmd.commandId = nextCommandId++;
            awaitingSlots[cmd.commandId] = slot;
            pendingCommands.push_back(cmd);
        }

        std::unique_lock<std::mutex> sl(slot->mu);
        const bool done = slot->cv.wait_for(
            sl,
            std::chrono::milliseconds(std::max(10, timeoutMs)),
            [&] { return slot->completed || stopRequested.load(std::memory_order_relaxed); });

        {
            std::lock_guard<std::mutex> lock(cmdMu);
            awaitingSlots.erase(cmd.commandId);
        }

        if (!done || !slot->completed) {
            timedOutOut = !stopRequested.load(std::memory_order_relaxed);
            errorOut = timedOutOut
                ? ("Viewer frame loop did not acknowledge command " + std::string(viewerCommandKindName(cmd.kind)) +
                   " within " + std::to_string(timeoutMs) + " ms")
                : "ViewerControlServer stopped while awaiting command";
            return false;
        }

        if (!slot->ok) {
            errorOut = slot->errorMessage.empty() ? "Viewer rejected command" : slot->errorMessage;
            return false;
        }

        if (slot->resultJson.empty()) {
            resultOut = Json::Object{};
            return true;
        }
        try {
            resultOut = Json::parse(slot->resultJson, "viewer-command-result");
        } catch (...) {
            Json wrapped;
            wrapped.set("ok", true).set("raw", slot->resultJson);
            resultOut = std::move(wrapped);
        }
        return true;
    }

    bool notifyRegistryReload(const std::string& scenarioId) {
        ViewerControlCommand cmd;
        cmd.kind = ViewerCommandKind::ReloadScenarioRegistry;
        cmd.scenarioId = scenarioId;
        cmd.action = "reload";
        const int budget = consumerSeen.load(std::memory_order_relaxed)
            ? std::max(50, config.notifyTimeoutMs)
            : std::min(std::max(50, config.notifyTimeoutMs), 250);
        Json ignored;
        std::string ignoredErr;
        bool timedOut = false;
        return dispatchToViewer(std::move(cmd), budget, ignored, ignoredErr, timedOut);
    }

    LiveRunStatusSnapshot getStatusCopy() const {
        std::lock_guard<std::mutex> lock(stateMu);
        return liveStatus;
    }

    std::vector<LiveScenarioSnapshot> currentScenarios() const {
        const auto st = getStatusCopy();
        const std::string runningId = (st.mode == "live") ? st.activeScenarioId : std::string{};
        auto scanned = ViewerControlServer::scanScenariosDirectory(scenariosDir, runningId);
        if (!scanned.empty()) return scanned;

        std::lock_guard<std::mutex> lock(stateMu);
        auto copy = cachedScenarios;
        for (auto& s : copy) {
            s.isCurrentlyRunning = (!runningId.empty() && s.id == runningId);
        }
        return copy;
    }

    // ------------------------------------------------------------------
    // Dynamic platform catalog (aircraft/* + assets/payloads/*)
    // ------------------------------------------------------------------

    Json buildPlatformCatalog(const Json& args) const {
        const std::string roleFilter = toLowerAscii(trimAscii(args.string("role", "")));
        const bool hasCarrierFilter = args.has("carrier_capable") && !args.child("carrier_capable").isNull();
        const bool carrierFilter = hasCarrierFilter ? args.boolean("carrier_capable", false) : false;
        const bool hasTankerFilter = args.has("tanker_capable") && !args.child("tanker_capable").isNull();
        const bool tankerFilter = hasTankerFilter ? args.boolean("tanker_capable", false) : false;
        const std::string refuelFilter = toLowerAscii(trimAscii(args.string("refuel_hardware", "")));
        const bool includeDetails = args.boolean("include_details", true);

        // Load payload cards from assets/payloads/*.json
        std::unordered_map<std::string, Json> payloadCards;
        std::error_code ec;
        const std::filesystem::path payloadsDir = assetsDir / "payloads";
        if (std::filesystem::is_directory(payloadsDir, ec)) {
            for (const auto& entry : std::filesystem::directory_iterator(payloadsDir, ec)) {
                if (!entry.is_regular_file(ec) || entry.path().extension() != ".json") continue;
                std::string text;
                if (!readFileText(entry.path(), text, 256u * 1024u)) continue;
                try {
                    payloadCards[entry.path().stem().string()] = Json::parse(text, entry.path().filename().string());
                } catch (...) {
                }
            }
        }

        std::vector<std::filesystem::path> acDirs;
        if (std::filesystem::is_directory(aircraftDir, ec)) {
            for (const auto& entry : std::filesystem::directory_iterator(aircraftDir, ec)) {
                if (!entry.is_directory(ec)) continue;
                if (std::filesystem::is_regular_file(entry.path() / "payloads.json", ec)) {
                    acDirs.push_back(entry.path());
                }
            }
        }
        std::sort(acDirs.begin(), acDirs.end(),
                  [](const std::filesystem::path& a, const std::filesystem::path& b) {
                      return a.filename().string() < b.filename().string();
                  });

        Json matched = Json::Array{};
        int totalCatalog = 0;

        for (const auto& acDir : acDirs) {
            const std::string acId = acDir.filename().string();
            std::string fitText;
            if (!readFileText(acDir / "payloads.json", fitText, 512u * 1024u)) continue;
            Json fit;
            try {
                fit = Json::parse(fitText, acId + "/payloads.json");
            } catch (...) {
                continue;
            }
            ++totalCatalog;

            int carrierCode = 1;
            std::string carrierClass = "land";
            std::string carrierNote;
            parseAircraftCarrierXmlMeta(acDir / (acId + ".xml"), carrierCode, carrierClass, carrierNote);
            const bool carrierCapable = (carrierCode == 2 || carrierCode == 3);

            std::set<std::string> families;
            std::vector<std::string> tankerMethods;
            Json payloadRows = Json::Array{};

            if (const Json* plist = fit.find("payloads"); plist && plist->isArray()) {
                for (const auto& p : plist->asArray()) {
                    if (!p.isObject()) continue;
                    const std::string cardId = p.string("card", "");
                    std::string family;
                    std::string designation = cardId;
                    if (auto it = payloadCards.find(cardId); it != payloadCards.end() && it->second.isObject()) {
                        family = it->second.string("family", "");
                        designation = it->second.string("designation", cardId);
                        if (family == "refuel") {
                            const Json& params = it->second.child("parameters");
                            const std::string lowCard = toLowerAscii(cardId);
                            const bool hasBoom = params.has("boom_max_rate_kg_s") ||
                                                 params.has("boom_min_length_m") ||
                                                 lowCard.find("boom") != std::string::npos ||
                                                 (params.has("boom_capable") && params.child("boom_capable").boolean("value", false));
                            const bool hasDrogue = params.has("drogue_max_rate_kg_s") ||
                                                   params.has("drogue_hose_length_m") ||
                                                   lowCard.find("drogue") != std::string::npos ||
                                                   (params.has("drogue_capable") && params.child("drogue_capable").boolean("value", false));
                            if (hasBoom && std::find(tankerMethods.begin(), tankerMethods.end(), "boom") == tankerMethods.end()) {
                                tankerMethods.emplace_back("boom");
                            }
                            if (hasDrogue && std::find(tankerMethods.begin(), tankerMethods.end(), "drogue") == tankerMethods.end()) {
                                tankerMethods.emplace_back("drogue");
                            }
                        }
                    }
                    if (!family.empty()) families.insert(family);
                    Json row;
                    row.set("name", p.string("name", ""))
                        .set("card", cardId)
                        .set("family", family.empty() ? "unknown" : family)
                        .set("designation", designation);
                    if (p.has("count")) row.set("count", static_cast<int>(p.number("count", 1.0)));
                    payloadRows.push(std::move(row));
                }
            }

            std::set<std::string> allStores;
            Json loadoutsArr = Json::Array{};
            if (const Json* llist = fit.find("loadouts"); llist && llist->isArray()) {
                for (const auto& lo : llist->asArray()) {
                    if (!lo.isObject()) continue;
                    std::set<std::string> loStores;
                    int stationCount = 0;
                    if (const Json* st = lo.find("stations"); st && st->isArray()) {
                        stationCount = static_cast<int>(st->asArray().size());
                        for (const auto& s : st->asArray()) {
                            if (s.isObject()) {
                                const std::string storeId = s.string("store", "");
                                if (!storeId.empty()) {
                                    loStores.insert(storeId);
                                    allStores.insert(storeId);
                                }
                            }
                        }
                    }
                    Json storeJson = Json::Array{};
                    for (const auto& s : loStores) storeJson.push(Json(s));
                    Json loObj;
                    loObj.set("name", lo.string("name", ""))
                        .set("station_count", stationCount)
                        .set("stores", std::move(storeJson));
                    loadoutsArr.push(std::move(loObj));
                }
            }

            const PlatformFact* fact = lookupPlatformFact(acId);
            const std::string primaryRole = fact ? fact->primaryRole : "aircraft";
            const std::string refuelHw = fact ? fact->refuelHardware : "none";
            const bool tankerCapable = families.count("refuel") > 0;
            const bool awacsRelay = families.count("comm_relay") > 0;
            const bool airdropCapable = families.count("cargo_delivery") > 0;
            const bool ewCapable = families.count("electronic_attack") > 0;

            std::vector<std::string> roles = {primaryRole};
            if (carrierCode == 2) roles.emplace_back("carrier_catobar");
            else if (carrierCode == 3) roles.emplace_back("carrier_vtol_deck");
            if (tankerCapable && primaryRole != "tanker") roles.emplace_back("tanker");
            if (awacsRelay) roles.emplace_back("awacs_relay");
            if (airdropCapable) roles.emplace_back("airdrop");
            if (ewCapable && primaryRole != "electronic_warfare") roles.emplace_back("electronic_warfare");

            // Apply filters
            if (!roleFilter.empty()) {
                std::string haystack = primaryRole;
                for (const auto& r : roles) { haystack.push_back(' '); haystack += r; }
                for (const auto& f : families) { haystack.push_back(' '); haystack += f; }
                if (toLowerAscii(haystack).find(roleFilter) == std::string::npos) continue;
            }
            if (hasCarrierFilter && carrierCapable != carrierFilter) continue;
            if (hasTankerFilter && tankerCapable != tankerFilter) continue;
            if (!refuelFilter.empty() && refuelHw != refuelFilter) continue;

            Json rolesJson = Json::Array{};
            for (const auto& r : roles) rolesJson.push(Json(r));
            Json famJson = Json::Array{};
            for (const auto& f : families) famJson.push(Json(f));
            Json storesJson = Json::Array{};
            for (const auto& s : allStores) storesJson.push(Json(s));
            Json tmJson = Json::Array{};
            for (const auto& m : tankerMethods) tmJson.push(Json(m));

            Json row;
            row.set("id", acId)
                .set("type", "jsbsim:" + acId)
                .set("primary_role", primaryRole)
                .set("roles", std::move(rolesJson))
                .set("carrier_capable", carrierCapable)
                .set("carrier_class", carrierClass)
                .set("carrier_applicability_code", carrierCode)
                .set("carrier_note", carrierNote)
                .set("refuel_hardware", refuelHw)
                .set("tanker_capable", tankerCapable)
                .set("tanker_methods", std::move(tmJson))
                .set("awacs_relay", awacsRelay)
                .set("airdrop_capable", airdropCapable)
                .set("ew_capable", ewCapable)
                .set("payload_families", std::move(famJson))
                .set("stores", std::move(storesJson))
                .set("has_3d_model", std::filesystem::is_regular_file(acDir / (acId + ".glb"), ec))
                .set("note", fit.string("note", ""));
            if (includeDetails) {
                row.set("payloads", std::move(payloadRows));
                row.set("loadouts", std::move(loadoutsArr));
            }
            matched.push(std::move(row));
        }

        Json out;
        out.set("count", static_cast<int>(matched.asArray().size()));
        out.set("total_catalog", totalCatalog);
        out.set("platforms", std::move(matched));
        return out;
    }

    // ------------------------------------------------------------------
    // MCP tool execution handlers
    // ------------------------------------------------------------------

    Json toolScenarioList(const Json& args) {
        const std::string tagFilter = toLowerAscii(trimAscii(args.string("tag", "")));
        const std::string searchFilter = toLowerAscii(trimAscii(args.string("search", "")));

        const auto st = getStatusCopy();
        const auto all = currentScenarios();
        Json rows = Json::Array{};
        for (const auto& s : all) {
            if (!tagFilter.empty()) {
                bool matchedTag = false;
                for (const auto& t : s.tags) {
                    if (toLowerAscii(t) == tagFilter) { matchedTag = true; break; }
                }
                if (!matchedTag) continue;
            }
            if (!searchFilter.empty()) {
                std::string hay = toLowerAscii(s.id + " " + s.title + " " + s.description);
                for (const auto& t : s.tags) { hay.push_back(' '); hay += toLowerAscii(t); }
                if (hay.find(searchFilter) == std::string::npos) continue;
            }
            rows.push(scenarioSummaryToJson(s));
        }

        Json out;
        out.set("count", static_cast<int>(rows.asArray().size()))
            .set("scenarios_dir", normalizePathString(scenariosDir))
            .set("viewer_online", true)
            .set("active_scenario_id", st.mode == "live" ? st.activeScenarioId : "")
            .set("scenarios", std::move(rows));
        return out;
    }

    Json toolScenarioGet(const Json& args) {
        const std::string id = trimAscii(args.has("scenario_id") ? args.string("scenario_id", "") : args.string("id", ""));
        if (!ViewerControlServer::isValidScenarioId(id)) {
            throw std::runtime_error("Invalid scenario_id: '" + id + "'");
        }
        const std::filesystem::path dirPath = scenariosDir / id;
        const std::filesystem::path scriptPath = ViewerControlServer::resolveEntryScript(dirPath);
        std::string pythonCode;
        if (scriptPath.empty() || !readFileText(scriptPath, pythonCode)) {
            throw std::runtime_error("Live Scenario not found: '" + id + "'");
        }

        const auto st = getStatusCopy();
        const auto all = currentScenarios();
        LiveScenarioSnapshot snap;
        bool found = false;
        for (const auto& s : all) {
            if (s.id == id) { snap = s; found = true; break; }
        }
        if (!found) {
            ViewerControlServer::parseScenarioMetaFromSource(pythonCode, id, snap);
            snap.scriptPath = normalizePathString(scriptPath);
            snap.entryFile = scriptPath.filename().string();
            snap.files = ViewerControlServer::listProjectFiles(dirPath);
            snap.isCurrentlyRunning = (st.mode == "live" && st.activeScenarioId == id);
        }

        Json runsArr = Json::Array{};
        for (const auto& r : snap.derivedRuns) {
            runsArr.push(childRunToJson(id, r));
        }
        Json filesArr = Json::Array{};
        for (const auto& f : snap.files) {
            filesArr.push(Json(f));
        }

        Json out;
        out.set("scenario_id", id)
            .set("entry_file", snap.entryFile)
            .set("files", std::move(filesArr))
            .set("script_path", snap.scriptPath)
            .set("is_currently_running", snap.isCurrentlyRunning)
            .set("metadata", scenarioSummaryToJson(snap))
            .set("python_code", pythonCode)
            .set("derived_run_count", static_cast<int>(snap.derivedRuns.size()))
            .set("derived_runs", std::move(runsArr));
        return out;
    }

    Json toolScenarioRunLive(const Json& args) {
        const std::string id = trimAscii(args.has("scenario_id") ? args.string("scenario_id", "") : args.string("id", ""));
        if (!ViewerControlServer::isValidScenarioId(id)) {
            throw std::runtime_error("Invalid scenario_id: '" + id + "'");
        }
        const std::filesystem::path scriptPath = ViewerControlServer::resolveEntryScript(scenariosDir / id);
        std::string pythonCode;
        if (scriptPath.empty() || !readFileText(scriptPath, pythonCode)) {
            throw std::runtime_error("Live Scenario not found: '" + id + "'");
        }
        const auto valid = validatePythonScenarioSource(pythonCode, config.pythonExecutable);
        if (!valid.ok) {
            throw std::runtime_error("Scenario '" + id + "' failed Python syntax check: " + valid.error);
        }

        ViewerControlCommand cmd;
        cmd.kind = ViewerCommandKind::RunLiveScenario;
        cmd.scenarioId = id;
        cmd.action = "run_live";
        if (args.has("seed") && !args.child("seed").isNull()) {
            cmd.seed = static_cast<std::int64_t>(std::llround(args.number("seed", -1.0)));
        }
        cmd.recordDerivedReplay = args.boolean("record_derived_replay", false);
        if (args.has("view_mode") && !args.child("view_mode").isNull()) {
            const std::string vm = toLowerAscii(trimAscii(args.string("view_mode", "")));
            if (vm != "realistic" && vm != "tacview") {
                throw std::runtime_error("view_mode must be 'realistic' or 'tacview'");
            }
            cmd.viewMode = vm;
        }
        cmd.paramsJson = args.dump();

        Json ack;
        std::string err;
        bool timedOut = false;
        if (!dispatchToViewer(std::move(cmd), config.commandTimeoutMs, ack, err, timedOut)) {
            throw std::runtime_error(err);
        }

        Json out;
        out.set("started", true)
            .set("scenario_id", id)
            .set("entry_file", scriptPath.filename().string())
            .set("record_derived_replay", cmd.recordDerivedReplay)
            .set("viewer_response", std::move(ack))
            .set("live_status", liveStatusToJson(getStatusCopy()));
        return out;
    }

    Json toolScenarioCreate(const Json& args) {
        const std::string id = trimAscii(args.has("id") ? args.string("id", "") : args.string("scenario_id", ""));
        if (!ViewerControlServer::isValidScenarioId(id)) {
            throw std::runtime_error("Invalid scenario id (must match [A-Za-z0-9][A-Za-z0-9_-]{0,63}): '" + id + "'");
        }

        const bool hasPythonCode = args.has("python_code") && !args.child("python_code").isNull();
        const bool hasCodeAlias = args.has("code") && !args.child("code").isNull();
        std::string pythonCode = hasPythonCode
            ? args.string("python_code", "")
            : (hasCodeAlias ? args.string("code", "") : std::string{});
        const bool codeWasExplicit = hasPythonCode || hasCodeAlias;
        const std::string title = args.has("title") && !args.child("title").isNull() ? args.string("title", "") : std::string{};
        const std::string description =
            args.has("description") && !args.child("description").isNull() ? args.string("description", "") : std::string{};
        const bool overwrite = args.boolean("overwrite", false);
        const bool runImmediately = args.boolean("run_immediately", false);

        const std::filesystem::path dirPath = scenariosDir / id;
        const std::filesystem::path existingEntry = ViewerControlServer::resolveEntryScript(dirPath);
        if (!overwrite && !existingEntry.empty()) {
            throw std::runtime_error("Live Scenario '" + id + "' already exists (use scenario_update or overwrite=true)");
        }

        std::string chosenEntry = "main.py";
        std::string entryFromFiles;
        bool hasEntryFromFiles = false;
        std::vector<std::pair<std::string, std::string>> validatedExtras;

        if (args.has("files") && !args.child("files").isNull()) {
            const Json& filesObj = args.child("files");
            if (!filesObj.isObject()) {
                throw std::runtime_error("files must be an object mapping relative path -> UTF-8 string content");
            }
            for (const auto& [rawRel, val] : filesObj.asObject()) {
                if (!val.isString()) {
                    throw std::runtime_error("files['" + rawRel + "'] content must be a string");
                }
                std::string normRel;
                std::string pathErr;
                if (!ViewerControlServer::isSafeProjectRelativePath(rawRel, normRel, &pathErr)) {
                    throw std::runtime_error("Invalid project file path '" + rawRel + "': " + pathErr);
                }
                const std::string& content = val.asString();
                if (content.size() > kMaxScriptBytes) {
                    throw std::runtime_error("File '" + normRel + "' exceeds maximum allowed size (2 MiB)");
                }
                if (content.find('\0') != std::string::npos) {
                    throw std::runtime_error("File '" + normRel + "' must not contain NUL bytes");
                }
                if (normRel == "main.py") {
                    chosenEntry = "main.py";
                    entryFromFiles = content;
                    hasEntryFromFiles = true;
                    continue;
                }
                if (normRel == "scenario.py" && !codeWasExplicit && !hasEntryFromFiles) {
                    chosenEntry = "scenario.py";
                    entryFromFiles = content;
                    hasEntryFromFiles = true;
                    continue;
                }
                if (endsWithPy(normRel)) {
                    const auto modVal = validatePythonModuleSyntax(content, normRel, config.pythonExecutable);
                    if (!modVal.ok) {
                        throw std::runtime_error("Python syntax validation failed for '" + normRel + "': " + modVal.error);
                    }
                }
                validatedExtras.emplace_back(std::move(normRel), content);
            }
        }

        if (!codeWasExplicit) {
            if (hasEntryFromFiles) {
                pythonCode = entryFromFiles;
            } else {
                pythonCode = ViewerControlServer::makeBlankScenarioSource(id, title, description);
            }
        }

        const auto valid = validatePythonScenarioSource(pythonCode, config.pythonExecutable);
        if (!valid.ok) {
            throw std::runtime_error("Python syntax validation failed: " + valid.error);
        }

        const std::filesystem::path scriptPath = dirPath / chosenEntry;
        std::string writeErr;
        if (!writeFileTextAtomic(scriptPath, pythonCode, &writeErr)) {
            throw std::runtime_error(writeErr);
        }
        std::error_code ec;
        if (overwrite && !existingEntry.empty() && existingEntry.filename().string() != chosenEntry) {
            std::filesystem::remove(existingEntry, ec);
            ec.clear();
        }
        for (const auto& [normRel, content] : validatedExtras) {
            const std::filesystem::path target = dirPath / std::filesystem::path(normRel);
            if (!writeFileTextAtomic(target, content, &writeErr)) {
                throw std::runtime_error("Failed writing project file '" + normRel + "': " + writeErr);
            }
        }
        std::filesystem::create_directories(dirPath / "runs", ec);

        const bool notified = notifyRegistryReload(id);

        LiveScenarioSnapshot snap;
        ViewerControlServer::parseScenarioMetaFromSource(pythonCode, id, snap);
        snap.scriptPath = normalizePathString(scriptPath);
        snap.entryFile = chosenEntry;
        snap.files = ViewerControlServer::listProjectFiles(dirPath);

        Json filesArr = Json::Array{};
        for (const auto& f : snap.files) filesArr.push(Json(f));

        Json out;
        out.set("created", true)
            .set("scenario_id", id)
            .set("entry_file", chosenEntry)
            .set("files", std::move(filesArr))
            .set("script_path", snap.scriptPath)
            .set("syntax_validator", valid.validator)
            .set("metadata", scenarioSummaryToJson(snap))
            .set("viewer_notified", notified);

        if (runImmediately) {
            Json runArgs;
            runArgs.set("scenario_id", id);
            if (args.has("seed") && !args.child("seed").isNull()) runArgs.set("seed", args.child("seed"));
            if (args.has("record_derived_replay")) runArgs.set("record_derived_replay", args.child("record_derived_replay"));
            if (args.has("view_mode") && !args.child("view_mode").isNull()) runArgs.set("view_mode", args.child("view_mode"));
            out.set("run_result", toolScenarioRunLive(runArgs));
        }
        return out;
    }

    Json toolScenarioUpdate(const Json& args) {
        const std::string id = trimAscii(args.has("scenario_id") ? args.string("scenario_id", "") : args.string("id", ""));
        if (!ViewerControlServer::isValidScenarioId(id)) {
            throw std::runtime_error("Invalid scenario_id: '" + id + "'");
        }
        const std::filesystem::path dirPath = scenariosDir / id;
        const std::filesystem::path scriptPath = ViewerControlServer::resolveEntryScript(dirPath);
        std::error_code ec;
        if (scriptPath.empty() || !std::filesystem::is_regular_file(scriptPath, ec)) {
            throw std::runtime_error("Live Scenario not found: '" + id + "'");
        }

        const std::string pythonCode = args.string("python_code", "");
        const auto valid = validatePythonScenarioSource(pythonCode, config.pythonExecutable);
        if (!valid.ok) {
            throw std::runtime_error("Python syntax validation failed (existing script preserved): " + valid.error);
        }

        std::string writeErr;
        if (!writeFileTextAtomic(scriptPath, pythonCode, &writeErr)) {
            throw std::runtime_error(writeErr);
        }

        const bool notified = notifyRegistryReload(id);

        LiveScenarioSnapshot snap;
        ViewerControlServer::parseScenarioMetaFromSource(pythonCode, id, snap);
        snap.scriptPath = normalizePathString(scriptPath);
        snap.entryFile = scriptPath.filename().string();
        snap.files = ViewerControlServer::listProjectFiles(dirPath);

        Json out;
        out.set("updated", true)
            .set("scenario_id", id)
            .set("entry_file", snap.entryFile)
            .set("script_path", snap.scriptPath)
            .set("syntax_validator", valid.validator)
            .set("metadata", scenarioSummaryToJson(snap))
            .set("viewer_notified", notified);

        if (args.boolean("restart_live", false)) {
            Json runArgs;
            runArgs.set("scenario_id", id);
            if (args.has("seed") && !args.child("seed").isNull()) runArgs.set("seed", args.child("seed"));
            if (args.has("record_derived_replay")) runArgs.set("record_derived_replay", args.child("record_derived_replay"));
            if (args.has("view_mode") && !args.child("view_mode").isNull()) runArgs.set("view_mode", args.child("view_mode"));
            out.set("run_result", toolScenarioRunLive(runArgs));
        }
        return out;
    }

    Json toolScenarioDelete(const Json& args) {
        const std::string id = trimAscii(args.has("scenario_id") ? args.string("scenario_id", "") : args.string("id", ""));
        if (!ViewerControlServer::isValidScenarioId(id)) {
            throw std::runtime_error("Invalid scenario_id: '" + id + "'");
        }
        const std::filesystem::path dirPath = scenariosDir / id;
        const std::filesystem::path scriptPath = ViewerControlServer::resolveEntryScript(dirPath);
        std::error_code ec;
        if (scriptPath.empty() || !std::filesystem::is_regular_file(scriptPath, ec)) {
            throw std::runtime_error("Live Scenario not found: '" + id + "'");
        }

        // Count derived runs being removed together with the parent scenario.
        int deletedRuns = 0;
        const std::filesystem::path runsDir = dirPath / "runs";
        if (std::filesystem::is_directory(runsDir, ec)) {
            for (const auto& entry : std::filesystem::directory_iterator(runsDir, ec)) {
                if (entry.is_regular_file(ec) && toLowerAscii(entry.path().extension().string()) == ".fsrec") {
                    ++deletedRuns;
                }
            }
        }

        // Stop active session if this scenario (or one of its derived child runs) is currently open.
        const auto st = getStatusCopy();
        if (st.activeScenarioId == id && st.mode != "idle") {
            ViewerControlCommand stopCmd;
            stopCmd.kind = ViewerCommandKind::StopSession;
            stopCmd.scenarioId = id;
            stopCmd.action = "stop";
            Json ignored;
            std::string ignoredErr;
            bool timedOut = false;
            dispatchToViewer(std::move(stopCmd), config.notifyTimeoutMs, ignored, ignoredErr, timedOut);
        }

        if (containsRestrictedPathSegment(dirPath)) {
            throw std::runtime_error("Refusing to delete restricted path");
        }
        std::filesystem::remove_all(dirPath, ec);
        if (ec) {
            throw std::runtime_error("Failed to delete scenario directory: " + ec.message());
        }

        const bool notified = notifyRegistryReload(id);

        Json out;
        out.set("deleted", true)
            .set("scenario_id", id)
            .set("deleted_child_runs", deletedRuns)
            .set("viewer_notified", notified);
        return out;
    }

    Json toolLiveSimControl(const Json& args) {
        const std::string action = toLowerAscii(trimAscii(args.string("action", "")));
        const Json& params = (args.has("params") && args.child("params").isObject())
            ? args.child("params")
            : Json(Json::Object{});

        if (action == "status") {
            Json out;
            out.set("viewer_online", true)
                .set("mcp_endpoint", endpointUrl())
                .set("live_status", liveStatusToJson(getStatusCopy()));
            return out;
        }

        ViewerControlCommand cmd;
        cmd.action = action;
        cmd.paramsJson = params.dump();

        if (action == "pause" || action == "resume") {
            cmd.kind = ViewerCommandKind::PauseResume;
        } else if (action == "step") {
            cmd.kind = ViewerCommandKind::StepFrame;
            cmd.stepCount = std::max(1, static_cast<int>(std::lround(params.number("steps", 1.0))));
        } else if (action == "stop") {
            cmd.kind = ViewerCommandKind::StopSession;
        } else if (action == "restart_new_seed") {
            cmd.kind = ViewerCommandKind::RestartNewSeed;
            if (params.has("seed") && !params.child("seed").isNull()) {
                cmd.seed = static_cast<std::int64_t>(std::llround(params.number("seed", -1.0)));
            }
            cmd.recordDerivedReplay = params.boolean("record_derived_replay", false);
        } else if (action == "follow_entity") {
            cmd.kind = ViewerCommandKind::FollowEntity;
            if (params.has("slot") && !params.child("slot").isNull()) {
                cmd.followSlot = static_cast<int>(std::lround(params.number("slot", -1.0)));
            }
            if (params.has("entity") && !params.child("entity").isNull()) {
                cmd.followEntity = params.string("entity", "");
            } else if (params.has("callsign") && !params.child("callsign").isNull()) {
                cmd.followEntity = params.string("callsign", "");
            }
            if (cmd.followSlot < 0 && cmd.followEntity.empty()) {
                throw std::runtime_error("follow_entity requires params.entity (callsign) or params.slot (>= 0)");
            }
        } else if (action == "set_view_mode") {
            cmd.kind = ViewerCommandKind::SetViewMode;
            const std::string vm = toLowerAscii(trimAscii(params.string("view_mode", params.string("mode", ""))));
            if (vm != "realistic" && vm != "tacview") {
                throw std::runtime_error("set_view_mode requires params.view_mode ('realistic' or 'tacview')");
            }
            cmd.viewMode = vm;
        } else if (action == "set_environment") {
            cmd.kind = ViewerCommandKind::SetEnvironment;
            if (params.has("weather") && !params.child("weather").isNull()) {
                const std::string w = toLowerAscii(trimAscii(params.string("weather", "")));
                if (w != "clear" && w != "few" && w != "scattered" && w != "broken" && w != "overcast" && w != "rain") {
                    throw std::runtime_error("Invalid weather preset: '" + w + "'");
                }
                cmd.weather = w;
            }
            if (params.has("sea_state") && !params.child("sea_state").isNull()) {
                cmd.seaState = std::clamp(static_cast<int>(std::lround(params.number("sea_state", 3.0))), 0, 6);
            }
            if (params.has("local_solar_hour") && !params.child("local_solar_hour").isNull()) {
                const double hr = params.number("local_solar_hour", -1.0);
                if (!std::isfinite(hr) || hr < 0.0 || hr > 24.0) {
                    throw std::runtime_error("local_solar_hour must be in [0, 24]");
                }
                cmd.localSolarHour = hr;
            }
        } else if (action == "send_scenario_command") {
            cmd.kind = ViewerCommandKind::ForwardScenarioCommand;
            cmd.scenarioCommand = trimAscii(params.string("command", params.string("name", "")));
            cmd.targetEntity = trimAscii(params.string("entity", params.string("callsign", "")));
            if (cmd.scenarioCommand.empty()) {
                throw std::runtime_error("send_scenario_command requires params.command");
            }
        } else {
            throw std::runtime_error("Unknown live_sim_control action: '" + action + "'");
        }

        Json ack;
        std::string err;
        bool timedOut = false;
        if (!dispatchToViewer(std::move(cmd), config.commandTimeoutMs, ack, err, timedOut)) {
            throw std::runtime_error(err);
        }

        Json out;
        out.set("ok", true)
            .set("action", action)
            .set("viewer_response", std::move(ack))
            .set("live_status", liveStatusToJson(getStatusCopy()));
        return out;
    }

    Json toolScenarioReplayChildRun(const Json& args) {
        const std::string scenarioId = trimAscii(args.string("scenario_id", ""));
        const std::string runId = trimAscii(args.string("run_id", ""));
        if (!ViewerControlServer::isValidScenarioId(scenarioId)) {
            throw std::runtime_error("Invalid scenario_id: '" + scenarioId + "'");
        }
        if (!ViewerControlServer::isValidRunId(runId)) {
            throw std::runtime_error("Invalid run_id: '" + runId + "'");
        }

        const std::filesystem::path scriptPath = ViewerControlServer::resolveEntryScript(scenariosDir / scenarioId);
        const std::filesystem::path fsrecPath = scenariosDir / scenarioId / "runs" / (runId + ".fsrec");
        std::error_code ec;
        if (scriptPath.empty() || !std::filesystem::is_regular_file(scriptPath, ec)) {
            throw std::runtime_error("Parent Live Scenario not found (orphan replays are forbidden): '" + scenarioId + "'");
        }
        if (!std::filesystem::is_regular_file(fsrecPath, ec)) {
            throw std::runtime_error("Derived child run '" + runId + "' not found under scenario '" + scenarioId + "'");
        }

        ViewerControlCommand cmd;
        cmd.kind = ViewerCommandKind::ReplayChildRun;
        cmd.scenarioId = scenarioId;
        cmd.childRunId = runId;
        cmd.fsrecPath = normalizePathString(fsrecPath);
        cmd.action = "replay_child_run";
        if (args.has("view_mode") && !args.child("view_mode").isNull()) {
            const std::string vm = toLowerAscii(trimAscii(args.string("view_mode", "")));
            if (vm != "realistic" && vm != "tacview") {
                throw std::runtime_error("view_mode must be 'realistic' or 'tacview'");
            }
            cmd.viewMode = vm;
        }
        cmd.paramsJson = args.dump();

        Json ack;
        std::string err;
        bool timedOut = false;
        if (!dispatchToViewer(std::move(cmd), config.commandTimeoutMs, ack, err, timedOut)) {
            throw std::runtime_error(err);
        }

        Json out;
        out.set("replaying", true)
            .set("scenario_id", scenarioId)
            .set("run_id", runId)
            .set("fsrec_path", cmd.fsrecPath)
            .set("viewer_response", std::move(ack))
            .set("live_status", liveStatusToJson(getStatusCopy()));
        return out;
    }

    Json toolScenarioDeleteChildRun(const Json& args) {
        const std::string scenarioId = trimAscii(args.string("scenario_id", ""));
        const std::string runId = trimAscii(args.string("run_id", ""));
        if (!ViewerControlServer::isValidScenarioId(scenarioId)) {
            throw std::runtime_error("Invalid scenario_id: '" + scenarioId + "'");
        }
        if (!ViewerControlServer::isValidRunId(runId)) {
            throw std::runtime_error("Invalid run_id: '" + runId + "'");
        }

        const std::filesystem::path scriptPath = ViewerControlServer::resolveEntryScript(scenariosDir / scenarioId);
        const std::filesystem::path runsDir = scenariosDir / scenarioId / "runs";
        const std::filesystem::path fsrecPath = runsDir / (runId + ".fsrec");
        std::error_code ec;
        if (scriptPath.empty() || !std::filesystem::is_regular_file(scriptPath, ec)) {
            throw std::runtime_error("Parent Live Scenario not found: '" + scenarioId + "'");
        }
        if (!std::filesystem::is_regular_file(fsrecPath, ec)) {
            throw std::runtime_error("Derived child run '" + runId + "' not found under scenario '" + scenarioId + "'");
        }

        // Stop viewer if currently playing this exact child run.
        const auto st = getStatusCopy();
        if (st.mode == "child_replay" && st.activeScenarioId == scenarioId && st.activeChildRunId == runId) {
            ViewerControlCommand stopCmd;
            stopCmd.kind = ViewerCommandKind::StopSession;
            stopCmd.scenarioId = scenarioId;
            stopCmd.childRunId = runId;
            stopCmd.action = "stop";
            Json ignored;
            std::string ignoredErr;
            bool timedOut = false;
            dispatchToViewer(std::move(stopCmd), config.notifyTimeoutMs, ignored, ignoredErr, timedOut);
        }

        // Remove .fsrec and all companion sidecars inside scenarios/<id>/runs/.
        const std::vector<std::filesystem::path> filesToRemove = {
            fsrecPath,
            runsDir / (runId + ".run.json"),
            std::filesystem::path(fsrecPath.string() + ".run.json"),
            runsDir / (runId + ".carriers.json"),
            std::filesystem::path(fsrecPath.string() + ".carriers.json"),
            runsDir / (runId + ".tact"),
            std::filesystem::path(fsrecPath.string() + ".tact"),
            runsDir / (runId + ".vfx"),
            std::filesystem::path(fsrecPath.string() + ".vfx"),
            runsDir / (runId + ".debris"),
            std::filesystem::path(fsrecPath.string() + ".debris"),
            runsDir / (runId + ".debrief.json"),
            std::filesystem::path(fsrecPath.string() + ".debrief.json"),
            runsDir / (runId + ".wdiag"),
            std::filesystem::path(fsrecPath.string() + ".wdiag"),
        };
        int removedFiles = 0;
        for (const auto& f : filesToRemove) {
            ec.clear();
            if (std::filesystem::remove(f, ec)) ++removedFiles;
        }

        const bool notified = notifyRegistryReload(scenarioId);

        Json out;
        out.set("deleted", true)
            .set("scenario_id", scenarioId)
            .set("run_id", runId)
            .set("removed_files", removedFiles)
            .set("viewer_notified", notified);
        return out;
    }

    Json toolScenarioListFiles(const Json& args) {
        const std::string id = trimAscii(args.has("scenario_id") ? args.string("scenario_id", "") : args.string("id", ""));
        if (!ViewerControlServer::isValidScenarioId(id)) {
            throw std::runtime_error("Invalid scenario_id: '" + id + "'");
        }
        const std::filesystem::path dirPath = scenariosDir / id;
        const std::filesystem::path entryPath = ViewerControlServer::resolveEntryScript(dirPath);
        if (entryPath.empty()) {
            throw std::runtime_error("Live Scenario not found: '" + id + "'");
        }
        const auto files = ViewerControlServer::listProjectFiles(dirPath);
        Json filesArr = Json::Array{};
        for (const auto& f : files) filesArr.push(Json(f));

        Json out;
        out.set("scenario_id", id)
            .set("entry_file", entryPath.filename().string())
            .set("count", static_cast<int>(files.size()))
            .set("files", std::move(filesArr));
        return out;
    }

    Json toolScenarioReadFile(const Json& args) {
        const std::string id = trimAscii(args.has("scenario_id") ? args.string("scenario_id", "") : args.string("id", ""));
        if (!ViewerControlServer::isValidScenarioId(id)) {
            throw std::runtime_error("Invalid scenario_id: '" + id + "'");
        }
        const std::filesystem::path dirPath = scenariosDir / id;
        const std::filesystem::path entryPath = ViewerControlServer::resolveEntryScript(dirPath);
        if (entryPath.empty()) {
            throw std::runtime_error("Live Scenario not found: '" + id + "'");
        }
        const std::string rawPath = args.string("path", "");
        std::string normRel;
        std::string pathErr;
        if (!ViewerControlServer::isSafeProjectRelativePath(rawPath, normRel, &pathErr)) {
            throw std::runtime_error("Invalid project file path '" + rawPath + "': " + pathErr);
        }
        const std::filesystem::path target = dirPath / std::filesystem::path(normRel);
        std::error_code ec;
        if (containsRestrictedPathSegment(target) || !std::filesystem::is_regular_file(target, ec)) {
            throw std::runtime_error("Project file '" + normRel + "' not found in scenario '" + id + "'");
        }
        std::string content;
        if (!readFileText(target, content)) {
            throw std::runtime_error("Failed to read project file '" + normRel + "'");
        }

        Json out;
        out.set("scenario_id", id)
            .set("path", normRel)
            .set("file_path", normalizePathString(target))
            .set("is_entry", normRel == entryPath.filename().string())
            .set("content", content)
            .set("size_bytes", static_cast<int>(content.size()));
        return out;
    }

    Json toolScenarioWriteFile(const Json& args) {
        const std::string id = trimAscii(args.has("scenario_id") ? args.string("scenario_id", "") : args.string("id", ""));
        if (!ViewerControlServer::isValidScenarioId(id)) {
            throw std::runtime_error("Invalid scenario_id: '" + id + "'");
        }
        const std::filesystem::path dirPath = scenariosDir / id;
        const std::filesystem::path entryPath = ViewerControlServer::resolveEntryScript(dirPath);
        if (entryPath.empty()) {
            throw std::runtime_error("Live Scenario not found: '" + id + "'");
        }
        const std::string rawPath = args.string("path", "");
        std::string normRel;
        std::string pathErr;
        if (!ViewerControlServer::isSafeProjectRelativePath(rawPath, normRel, &pathErr)) {
            throw std::runtime_error("Invalid project file path '" + rawPath + "': " + pathErr);
        }
        if (!args.has("content") || !args.child("content").isString()) {
            throw std::runtime_error("content must be a UTF-8 string");
        }
        const std::string content = args.string("content", "");
        if (content.size() > kMaxScriptBytes) {
            throw std::runtime_error("File content exceeds maximum allowed size (2 MiB)");
        }
        if (content.find('\0') != std::string::npos) {
            throw std::runtime_error("File content must not contain NUL bytes");
        }

        const bool isEntry = (normRel == entryPath.filename().string());
        std::string validator = "none";
        if (endsWithPy(normRel)) {
            const auto vres = isEntry
                ? validatePythonScenarioSource(content, config.pythonExecutable)
                : validatePythonModuleSyntax(content, normRel, config.pythonExecutable);
            if (!vres.ok) {
                throw std::runtime_error("Python syntax validation failed for '" + normRel + "': " + vres.error);
            }
            validator = vres.validator;
        }

        const std::filesystem::path target = dirPath / std::filesystem::path(normRel);
        std::string writeErr;
        if (!writeFileTextAtomic(target, content, &writeErr)) {
            throw std::runtime_error(writeErr);
        }

        const bool notified = notifyRegistryReload(id);
        const auto files = ViewerControlServer::listProjectFiles(dirPath);
        Json filesArr = Json::Array{};
        for (const auto& f : files) filesArr.push(Json(f));

        Json out;
        out.set("written", true)
            .set("scenario_id", id)
            .set("path", normRel)
            .set("file_path", normalizePathString(target))
            .set("is_entry", isEntry)
            .set("size_bytes", static_cast<int>(content.size()))
            .set("syntax_validator", validator)
            .set("files", std::move(filesArr))
            .set("viewer_notified", notified);

        if (args.boolean("restart_live", false)) {
            Json runArgs;
            runArgs.set("scenario_id", id);
            if (args.has("seed") && !args.child("seed").isNull()) runArgs.set("seed", args.child("seed"));
            if (args.has("record_derived_replay")) runArgs.set("record_derived_replay", args.child("record_derived_replay"));
            if (args.has("view_mode") && !args.child("view_mode").isNull()) runArgs.set("view_mode", args.child("view_mode"));
            out.set("run_result", toolScenarioRunLive(runArgs));
        }
        return out;
    }

    Json toolScenarioDeleteFile(const Json& args) {
        const std::string id = trimAscii(args.has("scenario_id") ? args.string("scenario_id", "") : args.string("id", ""));
        if (!ViewerControlServer::isValidScenarioId(id)) {
            throw std::runtime_error("Invalid scenario_id: '" + id + "'");
        }
        const std::filesystem::path dirPath = scenariosDir / id;
        const std::filesystem::path entryPath = ViewerControlServer::resolveEntryScript(dirPath);
        if (entryPath.empty()) {
            throw std::runtime_error("Live Scenario not found: '" + id + "'");
        }
        const std::string rawPath = args.string("path", "");
        std::string normRel;
        std::string pathErr;
        if (!ViewerControlServer::isSafeProjectRelativePath(rawPath, normRel, &pathErr)) {
            throw std::runtime_error("Invalid project file path '" + rawPath + "': " + pathErr);
        }
        if (normRel == entryPath.filename().string()) {
            throw std::runtime_error("Refusing to delete scenario entry script: '" + normRel + "'");
        }

        const std::filesystem::path target = dirPath / std::filesystem::path(normRel);
        std::error_code ec;
        if (containsRestrictedPathSegment(target) || !std::filesystem::is_regular_file(target, ec)) {
            throw std::runtime_error("Project file '" + normRel + "' not found in scenario '" + id + "'");
        }
        if (!std::filesystem::remove(target, ec) || ec) {
            throw std::runtime_error("Failed to delete project file '" + normRel + "': " + ec.message());
        }

        // Remove empty intermediate subdirectories strictly inside dirPath.
        const std::filesystem::path canonRoot = std::filesystem::weakly_canonical(dirPath, ec);
        if (!ec) {
            std::filesystem::path parent = target.parent_path();
            while (!parent.empty()) {
                std::error_code cmpEc;
                const std::filesystem::path canonParent = std::filesystem::weakly_canonical(parent, cmpEc);
                if (cmpEc || canonParent == canonRoot) break;
                if (!std::filesystem::remove(parent, cmpEc) || cmpEc) break;
                parent = parent.parent_path();
            }
        }

        const bool notified = notifyRegistryReload(id);
        const auto files = ViewerControlServer::listProjectFiles(dirPath);
        Json filesArr = Json::Array{};
        for (const auto& f : files) filesArr.push(Json(f));

        Json out;
        out.set("deleted", true)
            .set("scenario_id", id)
            .set("path", normRel)
            .set("files", std::move(filesArr))
            .set("viewer_notified", notified);
        return out;
    }

    Json dispatchTool(const std::string& name, const Json& args) {
        if (name == "scenario_list") return toolScenarioList(args);
        if (name == "scenario_get") return toolScenarioGet(args);
        if (name == "scenario_create") return toolScenarioCreate(args);
        if (name == "scenario_update") return toolScenarioUpdate(args);
        if (name == "scenario_delete") return toolScenarioDelete(args);
        if (name == "scenario_list_files") return toolScenarioListFiles(args);
        if (name == "scenario_read_file") return toolScenarioReadFile(args);
        if (name == "scenario_write_file") return toolScenarioWriteFile(args);
        if (name == "scenario_delete_file") return toolScenarioDeleteFile(args);
        if (name == "scenario_run_live") return toolScenarioRunLive(args);
        if (name == "live_sim_control") return toolLiveSimControl(args);
        if (name == "scenario_replay_child_run") return toolScenarioReplayChildRun(args);
        if (name == "scenario_delete_child_run") return toolScenarioDeleteChildRun(args);
        if (name == "catalog_platforms") return buildPlatformCatalog(args);
        if (name == "catalog_carriers") {
            return buildCarrierCatalogJson(args.string("navy", ""), args.string("launch_system", ""));
        }
        if (name == "get_python_api_guide") {
            return buildPythonApiGuideJson(args.string("topic", "all"));
        }
        throw std::out_of_range("Unknown tool: " + name);
    }

    // ------------------------------------------------------------------
    // JSON-RPC 2.0 MCP message handler
    // ------------------------------------------------------------------

    static Json makeJsonRpcError(const Json& id, int code, const std::string& msg) {
        Json err;
        err.set("code", code).set("message", msg);
        Json resp;
        resp.set("jsonrpc", "2.0").set("id", id).set("error", std::move(err));
        return resp;
    }

    bool handleJsonRpcObject(const Json& msg, Json& replyOut) {
        Json reqId = Json(nullptr);
        try {
            if (!msg.isObject()) {
                replyOut = makeJsonRpcError(Json(nullptr), kJsonRpcInvalidRequest, "Invalid JSON-RPC 2.0 request");
                return true;
            }
            const bool hasId = msg.has("id");
            if (hasId) reqId = msg.child("id");
            if (!msg.has("jsonrpc") || !msg.child("jsonrpc").isString() || msg.child("jsonrpc").asString() != "2.0") {
                replyOut = makeJsonRpcError(reqId, kJsonRpcInvalidRequest, "Invalid JSON-RPC 2.0 request");
                return true;
            }
            if (!msg.has("method") || !msg.child("method").isString() || msg.child("method").asString().empty()) {
                if (!hasId) return false;
                replyOut = makeJsonRpcError(reqId, kJsonRpcInvalidRequest, "Missing JSON-RPC method");
                return true;
            }
            const std::string& method = msg.child("method").asString();

            // Notifications return no JSON-RPC response payload.
            if (method.rfind("notifications/", 0) == 0) {
                return false;
            }

            const Json& params = (msg.has("params") && msg.child("params").isObject())
                ? msg.child("params")
                : Json(Json::Object{});

            if (method == "initialize") {
                const std::string reqProto = (params.has("protocolVersion") && params.child("protocolVersion").isString())
                    ? params.child("protocolVersion").asString()
                    : std::string(kDefaultProtocolVersion);
                std::string proto = kDefaultProtocolVersion;
                if (reqProto == "2025-06-18" || reqProto == "2025-03-26" || reqProto == "2024-11-05") {
                    proto = reqProto;
                }
                Json toolsCap;
                toolsCap.set("listChanged", true);
                Json caps;
                caps.set("tools", std::move(toolsCap));
                Json info;
                info.set("name", kServerName).set("version", kServerVersion);

                Json res;
                res.set("protocolVersion", proto)
                    .set("capabilities", std::move(caps))
                    .set("serverInfo", std::move(info))
                    .set("instructions",
                         "Built-in Super-DDCCSS-WWorld Viewer MCP server. Multi-file Live Python Scenario "
                         "projects (scenarios/<id>/main.py preferred, scenario.py fallback) are the single product entry; "
                         "replays exist ONLY as derived child runs under scenarios/<id>/runs/*.fsrec. Call "
                         "catalog_platforms, catalog_carriers, and get_python_api_guide before authoring new scenarios.");

                Json resp;
                resp.set("jsonrpc", "2.0").set("id", reqId).set("result", std::move(res));
                replyOut = std::move(resp);
                return true;
            }

            if (method == "ping") {
                Json resp;
                resp.set("jsonrpc", "2.0").set("id", reqId).set("result", Json::Object{});
                replyOut = std::move(resp);
                return true;
            }

            if (method == "tools/list") {
                Json res;
                res.set("tools", buildMcpToolDefinitions());
                Json resp;
                resp.set("jsonrpc", "2.0").set("id", reqId).set("result", std::move(res));
                replyOut = std::move(resp);
                return true;
            }

            if (method == "tools/call") {
                if (!params.has("name") || !params.child("name").isString() || params.child("name").asString().empty()) {
                    replyOut = makeJsonRpcError(reqId, kJsonRpcInvalidParams,
                                                "tools/call requires string 'name' and object 'arguments'");
                    return true;
                }
                const std::string& toolName = params.child("name").asString();
                const Json* rawArgs = params.find("arguments");
                if (rawArgs && !rawArgs->isNull() && !rawArgs->isObject()) {
                    replyOut = makeJsonRpcError(reqId, kJsonRpcInvalidParams,
                                                "tools/call requires string 'name' and object 'arguments'");
                    return true;
                }
                const Json toolArgs = (rawArgs && rawArgs->isObject()) ? *rawArgs : Json(Json::Object{});
                try {
                    Json payload = dispatchTool(toolName, toolArgs);
                    Json contentItem;
                    contentItem.set("type", "text").set("text", payload.dump());
                    Json contentArr = Json::Array{};
                    contentArr.push(std::move(contentItem));

                    Json res;
                    res.set("content", std::move(contentArr))
                        .set("structuredContent", std::move(payload))
                        .set("isError", false);
                    Json resp;
                    resp.set("jsonrpc", "2.0").set("id", reqId).set("result", std::move(res));
                    replyOut = std::move(resp);
                    return true;
                } catch (const std::out_of_range& ex) {
                    replyOut = makeJsonRpcError(reqId, kJsonRpcMethodNotFound, ex.what());
                    return true;
                } catch (const std::exception& ex) {
                    Json errPayload;
                    errPayload.set("error", ex.what()).set("tool", toolName);
                    Json contentItem;
                    contentItem.set("type", "text").set("text", errPayload.dump());
                    Json contentArr = Json::Array{};
                    contentArr.push(std::move(contentItem));

                    Json res;
                    res.set("content", std::move(contentArr))
                        .set("structuredContent", std::move(errPayload))
                        .set("isError", true);
                    Json resp;
                    resp.set("jsonrpc", "2.0").set("id", reqId).set("result", std::move(res));
                    replyOut = std::move(resp);
                    return true;
                } catch (...) {
                    replyOut = makeJsonRpcError(reqId, kJsonRpcInternalError, "Unhandled internal error in tool " + toolName);
                    return true;
                }
            }

            if (!hasId) return false;
            replyOut = makeJsonRpcError(reqId, kJsonRpcMethodNotFound, "Method not found: " + method);
            return true;
        } catch (const std::exception& ex) {
            replyOut = makeJsonRpcError(reqId, kJsonRpcInternalError, std::string("Internal error: ") + ex.what());
            return true;
        } catch (...) {
            replyOut = makeJsonRpcError(reqId, kJsonRpcInternalError, "Unhandled internal JSON-RPC error");
            return true;
        }
    }

    // ------------------------------------------------------------------
    // HTTP Router
    // ------------------------------------------------------------------

    HttpResponse routeHttp(const HttpRequest& req) {
        try {
            return routeHttpImpl(req);
        } catch (const std::exception& ex) {
            HttpResponse resp;
            resp.statusCode = 500;
            resp.statusText = "Internal Server Error";
            if (req.path == "/mcp") {
                try {
                    resp.body = makeJsonRpcError(Json(nullptr), kJsonRpcInternalError,
                                                 std::string("Internal server error: ") + ex.what()).dump();
                } catch (...) {
                    resp.body = R"({"jsonrpc":"2.0","id":null,"error":{"code":-32603,"message":"Internal server error"}})";
                }
            } else {
                try {
                    Json err;
                    err.set("ok", false).set("error", std::string("Internal server error: ") + ex.what());
                    resp.body = err.dump();
                } catch (...) {
                    resp.body = R"({"ok":false,"error":"Internal server error"})";
                }
            }
            return resp;
        } catch (...) {
            HttpResponse resp;
            resp.statusCode = 500;
            resp.statusText = "Internal Server Error";
            resp.body = (req.path == "/mcp")
                ? R"({"jsonrpc":"2.0","id":null,"error":{"code":-32603,"message":"Unhandled internal server error"}})"
                : R"({"ok":false,"error":"Unhandled internal server error"})";
            return resp;
        }
    }

    HttpResponse routeHttpImpl(const HttpRequest& req) {
        HttpResponse resp;
        if (req.method == "OPTIONS") {
            resp.statusCode = 204;
            resp.statusText = "No Content";
            resp.contentType.clear();
            return resp;
        }

        if ((req.path == "/api/status" || req.path == "/health") && req.method == "GET") {
            const auto st = getStatusCopy();
            const auto scenarios = currentScenarios();
            Json scArr = Json::Array{};
            for (const auto& s : scenarios) scArr.push(scenarioSummaryToJson(s));

            Json body;
            body.set("online", true)
                .set("server", kServerName)
                .set("version", kServerVersion)
                .set("port", static_cast<int>(boundPort.load(std::memory_order_relaxed)))
                .set("base_url", baseUrl())
                .set("mcp_endpoint", endpointUrl())
                .set("scenarios_dir", normalizePathString(scenariosDir))
                .set("live_status", liveStatusToJson(st))
                .set("scenario_count", static_cast<int>(scenarios.size()))
                .set("scenarios", std::move(scArr));
            resp.body = body.dump();
            return resp;
        }

        if (req.path == "/api/scenarios" && req.method == "GET") {
            resp.body = toolScenarioList(Json::Object{}).dump();
            return resp;
        }

        if (req.path == "/api/command" && req.method == "POST") {
            try {
                const Json doc = Json::parse(req.body, "/api/command");
                if (!doc.isObject()) {
                    resp.statusCode = 400;
                    resp.statusText = "Bad Request";
                    Json err;
                    err.set("ok", false).set("error", "Request body must be a JSON object");
                    resp.body = err.dump();
                    return resp;
                }
                Json payload;
                if (doc.has("tool")) {
                    const std::string tool = doc.string("tool", "");
                    const Json args = (doc.has("arguments") && doc.child("arguments").isObject())
                        ? doc.child("arguments")
                        : Json(Json::Object{});
                    payload = dispatchTool(tool, args);
                } else if (doc.has("action")) {
                    payload = toolLiveSimControl(doc);
                } else {
                    throw std::runtime_error("Expected 'tool' or 'action' field in /api/command body");
                }
                Json out;
                out.set("ok", true).set("result", std::move(payload));
                resp.body = out.dump();
                return resp;
            } catch (const std::exception& ex) {
                resp.statusCode = 400;
                resp.statusText = "Bad Request";
                Json err;
                err.set("ok", false).set("error", ex.what());
                resp.body = err.dump();
                return resp;
            }
        }

        if (req.path == "/mcp") {
            resp.extraHeaders.emplace_back("Mcp-Session-Id", sessionId);
            if (req.method == "GET") {
                const auto acc = req.headers.find("accept");
                if (acc != req.headers.end() && toLowerAscii(acc->second).find("text/event-stream") != std::string::npos) {
                    resp.statusCode = 405;
                    resp.statusText = "Method Not Allowed";
                    resp.extraHeaders.emplace_back("Allow", "POST, DELETE, OPTIONS");
                    Json err;
                    err.set("error", "Server-initiated SSE stream not offered; send JSON-RPC 2.0 via POST /mcp");
                    resp.body = err.dump();
                    return resp;
                }
                Json info;
                info.set("online", true)
                    .set("server", kServerName)
                    .set("version", kServerVersion)
                    .set("transport", "streamable-http")
                    .set("mcp_endpoint", endpointUrl())
                    .set("protocolVersions", Json(Json::Array{Json("2025-06-18"), Json("2025-03-26"), Json("2024-11-05")}));
                resp.body = info.dump();
                return resp;
            }
            if (req.method == "DELETE") {
                Json ok;
                ok.set("ok", true).set("closed", true);
                resp.body = ok.dump();
                return resp;
            }
            if (req.method == "POST") {
                Json parsed;
                try {
                    parsed = Json::parse(req.body, "/mcp");
                } catch (const std::exception&) {
                    resp.statusCode = 400;
                    resp.statusText = "Bad Request";
                    resp.body = makeJsonRpcError(Json(nullptr), kJsonRpcParseError, "Invalid JSON payload").dump();
                    return resp;
                }

                if (parsed.isArray()) {
                    Json batchReply = Json::Array{};
                    for (const auto& item : parsed.asArray()) {
                        Json one;
                        if (handleJsonRpcObject(item, one)) {
                            batchReply.push(std::move(one));
                        }
                    }
                    if (batchReply.asArray().empty()) {
                        resp.statusCode = 202;
                        resp.statusText = "Accepted";
                        resp.contentType.clear();
                        return resp;
                    }
                    resp.body = batchReply.dump();
                    return resp;
                }

                Json singleReply;
                if (!handleJsonRpcObject(parsed, singleReply)) {
                    resp.statusCode = 202;
                    resp.statusText = "Accepted";
                    resp.contentType.clear();
                    return resp;
                }
                resp.body = singleReply.dump();
                return resp;
            }
            resp.statusCode = 405;
            resp.statusText = "Method Not Allowed";
            resp.extraHeaders.emplace_back("Allow", "GET, POST, DELETE, OPTIONS");
            Json err;
            err.set("error", "Method not allowed on /mcp");
            resp.body = err.dump();
            return resp;
        }

        resp.statusCode = 404;
        resp.statusText = "Not Found";
        Json err;
        err.set("error", "Not found: " + req.path);
        resp.body = err.dump();
        return resp;
    }

    void workerLoop() {
        for (;;) {
            SocketHandle client = kInvalidSocket;
            {
                std::unique_lock<std::mutex> lock(sockQueueMu);
                sockQueueCv.wait(lock, [&] {
                    return stopRequested.load(std::memory_order_relaxed) || !sockQueue.empty();
                });
                if (stopRequested.load(std::memory_order_relaxed) && sockQueue.empty()) {
                    return;
                }
                client = sockQueue.front();
                sockQueue.pop_front();
            }
            if (client == kInvalidSocket) continue;
            try {
                setSocketTimeouts(client, std::max(5000, config.commandTimeoutMs + 2000));
                HttpRequest req;
                if (readHttpRequest(client, req)) {
                    HttpResponse resp = routeHttp(req);
                    writeHttpResponse(client, resp);
                }
            } catch (const std::exception& ex) {
                try {
                    HttpResponse resp;
                    resp.statusCode = 500;
                    resp.statusText = "Internal Server Error";
                    resp.body = makeJsonRpcError(Json(nullptr), kJsonRpcInternalError,
                                                 std::string("Worker internal error: ") + ex.what()).dump();
                    writeHttpResponse(client, resp);
                } catch (...) {
                }
            } catch (...) {
                try {
                    HttpResponse resp;
                    resp.statusCode = 500;
                    resp.statusText = "Internal Server Error";
                    resp.body = R"({"jsonrpc":"2.0","id":null,"error":{"code":-32603,"message":"Unhandled worker exception"}})";
                    writeHttpResponse(client, resp);
                } catch (...) {
                }
            }
            closeSocketHandle(client);
        }
    }

    void acceptLoop(SocketHandle sock) {
        try {
            while (!stopRequested.load(std::memory_order_relaxed)) {
                fd_set readSet;
                FD_ZERO(&readSet);
                FD_SET(sock, &readSet);
                timeval tv{};
                tv.tv_sec = 0;
                tv.tv_usec = 25000; // 25 ms shutdown responsiveness
#ifdef _WIN32
                const int ready = ::select(0, &readSet, nullptr, nullptr, &tv);
#else
                const int ready = ::select(sock + 1, &readSet, nullptr, nullptr, &tv);
#endif
                if (ready <= 0) continue;
                if (stopRequested.load(std::memory_order_relaxed)) break;

                sockaddr_in peer{};
#ifdef _WIN32
                int peerLen = sizeof(peer);
#else
                socklen_t peerLen = sizeof(peer);
#endif
                SocketHandle client = ::accept(sock, reinterpret_cast<sockaddr*>(&peer), &peerLen);
                if (client == kInvalidSocket) continue;

                {
                    std::lock_guard<std::mutex> lock(sockQueueMu);
                    if (sockQueue.size() >= 64u) {
                        closeSocketHandle(client);
                        continue;
                    }
                    sockQueue.push_back(client);
                }
                sockQueueCv.notify_one();
            }
        } catch (...) {
        }
    }
};

// -----------------------------------------------------------------------------
// ViewerControlServer public methods
// -----------------------------------------------------------------------------

ViewerControlServer::ViewerControlServer() : impl_(std::make_unique<Impl>()) {}

ViewerControlServer::~ViewerControlServer() {
    stop();
}

bool ViewerControlServer::start(const ViewerControlConfig& config, std::string* errorOut) {
    stop();
    ensureSocketsInitialized();

    impl_->config = config;
    if (impl_->config.bindAddress.empty()) {
        impl_->config.bindAddress = "127.0.0.1";
    }
    if (impl_->config.useEnvPortOverride && impl_->config.port == kDefaultPort) {
        impl_->config.port = resolveConfiguredPort(impl_->config.port);
    }

    // Resolve repository / scenarios / aircraft / assets roots cleanly.
    std::error_code ec;
    std::filesystem::path root = impl_->config.repoRoot;
    if (root.empty()) {
        root = std::filesystem::current_path(ec);
    }
    impl_->scenariosDir = impl_->config.scenariosDir.empty() ? (root / "scenarios") : impl_->config.scenariosDir;
    impl_->aircraftDir = impl_->config.aircraftDir.empty() ? (root / "aircraft") : impl_->config.aircraftDir;
    impl_->assetsDir = impl_->config.assetsDir.empty() ? (root / "assets") : impl_->config.assetsDir;

    SocketHandle s = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s == kInvalidSocket) {
        if (errorOut) *errorOut = "socket() failed: " + std::to_string(lastSocketError());
        return false;
    }

#ifndef _WIN32
    const int reuse = 1;
    ::setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
#endif

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(impl_->config.port);
    if (::inet_pton(AF_INET, impl_->config.bindAddress.c_str(), &addr.sin_addr) != 1) {
        closeSocketHandle(s);
        if (errorOut) *errorOut = "Invalid bindAddress: " + impl_->config.bindAddress;
        return false;
    }

    if (::bind(s, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
        const int err = lastSocketError();
        closeSocketHandle(s);
        if (errorOut) {
            *errorOut = "bind(" + impl_->config.bindAddress + ":" + std::to_string(impl_->config.port) +
                        ") failed with socket error " + std::to_string(err);
        }
        return false;
    }

    if (::listen(s, 16) != 0) {
        const int err = lastSocketError();
        closeSocketHandle(s);
        if (errorOut) *errorOut = "listen() failed with socket error " + std::to_string(err);
        return false;
    }

    sockaddr_in bound{};
#ifdef _WIN32
    int boundLen = sizeof(bound);
#else
    socklen_t boundLen = sizeof(bound);
#endif
    if (::getsockname(s, reinterpret_cast<sockaddr*>(&bound), &boundLen) == 0) {
        impl_->boundPort.store(ntohs(bound.sin_port), std::memory_order_relaxed);
    } else {
        impl_->boundPort.store(impl_->config.port, std::memory_order_relaxed);
    }

    impl_->listenSock = s;
    impl_->stopRequested.store(false, std::memory_order_relaxed);
    impl_->running.store(true, std::memory_order_relaxed);
    impl_->sessionId = "fsim-viewer-" + std::to_string(impl_->boundPort.load(std::memory_order_relaxed)) + "-" +
                       std::to_string(static_cast<long long>(std::time(nullptr)));

    impl_->workerThreads.reserve(kWorkerThreadCount);
    for (int i = 0; i < kWorkerThreadCount; ++i) {
        impl_->workerThreads.emplace_back([this] { impl_->workerLoop(); });
    }
    impl_->acceptThread = std::thread([this, s] { impl_->acceptLoop(s); });
    return true;
}

void ViewerControlServer::stop() noexcept {
    if (!impl_) return;
    impl_->stopRequested.store(true, std::memory_order_relaxed);

    // Wake any waiting HTTP handlers awaiting main.cpp command completions.
    {
        std::lock_guard<std::mutex> lock(impl_->cmdMu);
        for (auto& [id, slot] : impl_->awaitingSlots) {
            std::lock_guard<std::mutex> sl(slot->mu);
            slot->completed = true;
            slot->ok = false;
            slot->errorMessage = "ViewerControlServer stopped";
            slot->cv.notify_all();
        }
        impl_->awaitingSlots.clear();
        impl_->pendingCommands.clear();
    }

    if (impl_->acceptThread.joinable()) {
        impl_->acceptThread.join();
    }

    if (impl_->listenSock != kInvalidSocket) {
        closeSocketHandle(impl_->listenSock);
        impl_->listenSock = kInvalidSocket;
    }

    {
        std::lock_guard<std::mutex> lock(impl_->sockQueueMu);
        while (!impl_->sockQueue.empty()) {
            closeSocketHandle(impl_->sockQueue.front());
            impl_->sockQueue.pop_front();
        }
    }
    impl_->sockQueueCv.notify_all();

    for (auto& t : impl_->workerThreads) {
        if (t.joinable()) t.join();
    }
    impl_->workerThreads.clear();

    impl_->running.store(false, std::memory_order_relaxed);
    impl_->boundPort.store(0, std::memory_order_relaxed);
}

bool ViewerControlServer::isRunning() const noexcept {
    return impl_ && impl_->running.load(std::memory_order_relaxed);
}

std::uint16_t ViewerControlServer::boundPort() const noexcept {
    return impl_ ? impl_->boundPort.load(std::memory_order_relaxed) : 0;
}

std::string ViewerControlServer::baseUrl() const {
    return impl_ ? impl_->baseUrl() : std::string{};
}

std::string ViewerControlServer::endpointUrl() const {
    return impl_ ? impl_->endpointUrl() : std::string{};
}

void ViewerControlServer::setScenarioListSnapshot(std::vector<LiveScenarioSnapshot> scenarios) {
    std::lock_guard<std::mutex> lock(impl_->stateMu);
    impl_->cachedScenarios = std::move(scenarios);
}

void ViewerControlServer::setLiveRunStatusSnapshot(LiveRunStatusSnapshot status) {
    std::lock_guard<std::mutex> lock(impl_->stateMu);
    impl_->liveStatus = std::move(status);
}

LiveRunStatusSnapshot ViewerControlServer::liveRunStatusSnapshot() const {
    return impl_->getStatusCopy();
}

bool ViewerControlServer::pollPendingCommand(ViewerControlCommand& out) {
    impl_->consumerSeen.store(true, std::memory_order_relaxed);
    std::lock_guard<std::mutex> lock(impl_->cmdMu);
    if (impl_->pendingCommands.empty()) return false;
    out = std::move(impl_->pendingCommands.front());
    impl_->pendingCommands.pop_front();
    return true;
}

void ViewerControlServer::completeCommand(std::uint64_t commandId, const std::string& jsonResult) {
    bool ok = true;
    std::string errMsg;
    if (!jsonResult.empty()) {
        try {
            const Json parsed = Json::parse(jsonResult, "completeCommand");
            if (parsed.isObject() && parsed.has("ok") && !parsed.boolean("ok", true)) {
                ok = false;
                errMsg = parsed.string("error", "Viewer command failed");
            }
        } catch (...) {
        }
    }
    completeCommand(commandId, jsonResult, ok, errMsg);
}

void ViewerControlServer::completeCommand(std::uint64_t commandId,
                                          const std::string& jsonResult,
                                          bool ok,
                                          const std::string& errorMessage) {
    std::shared_ptr<Impl::CommandSlot> slot;
    {
        std::lock_guard<std::mutex> lock(impl_->cmdMu);
        auto it = impl_->awaitingSlots.find(commandId);
        if (it == impl_->awaitingSlots.end()) return;
        slot = it->second;
    }
    {
        std::lock_guard<std::mutex> sl(slot->mu);
        if (slot->completed) return;
        slot->completed = true;
        slot->ok = ok;
        slot->resultJson = jsonResult;
        slot->errorMessage = errorMessage;
    }
    slot->cv.notify_all();
}

std::size_t ViewerControlServer::pendingCommandCount() const {
    std::lock_guard<std::mutex> lock(impl_->cmdMu);
    return impl_->pendingCommands.size();
}

} // namespace fsim::app
