#include "foundation/platform/Http.h"

#include <algorithm>
#include <fstream>

#ifdef _WIN32
#    include <windows.h>
#    include <winhttp.h>
#endif

namespace fsim::platform {

#ifdef _WIN32

namespace {

std::wstring widen(const std::string& s) {
    if (s.empty()) return {};
    const int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), nullptr, 0);
    std::wstring w(static_cast<std::size_t>(n), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), w.data(), n);
    return w;
}

struct Handle {
    HINTERNET h = nullptr;
    ~Handle() { if (h) WinHttpCloseHandle(h); }
};

void fail(std::string* error, const std::string& what) {
    if (error) *error = what + " (error " + std::to_string(GetLastError()) + ")";
}

bool crackUrl(const std::string& url,
              std::wstring& hostOut,
              std::wstring& pathOut,
              INTERNET_PORT& portOut,
              bool& httpsOut,
              std::string* error) {
    const std::wstring wurl = widen(url);
    URL_COMPONENTS parts{};
    parts.dwStructSize = sizeof(parts);
    wchar_t host[256] = {};
    wchar_t path[2048] = {};
    wchar_t extra[1024] = {};
    parts.lpszHostName = host;
    parts.dwHostNameLength = 256;
    parts.lpszUrlPath = path;
    parts.dwUrlPathLength = 2048;
    parts.lpszExtraInfo = extra;
    parts.dwExtraInfoLength = 1024;
    if (!WinHttpCrackUrl(wurl.c_str(), 0, 0, &parts)) {
        fail(error, "bad URL");
        return false;
    }
    hostOut.assign(host, parts.dwHostNameLength);
    pathOut.assign(path, parts.dwUrlPathLength);
    if (parts.dwExtraInfoLength > 0) {
        pathOut.append(extra, parts.dwExtraInfoLength);
    }
    if (pathOut.empty()) pathOut = L"/";
    portOut = parts.nPort;
    httpsOut = (parts.nScheme == INTERNET_SCHEME_HTTPS);
    return true;
}

} // namespace

bool httpGet(const std::string& url, std::vector<std::uint8_t>& body, std::string* error, unsigned timeoutMs) {
    body.clear();
    std::wstring host, path;
    INTERNET_PORT port = 0;
    bool isHttps = false;
    if (!crackUrl(url, host, path, port, isHttps, error)) return false;

    // One session per process: C++11 thread-safe initialization; never mutate session timeouts concurrently.
    static Handle session = []() {
        Handle h;
        h.h = WinHttpOpen(L"flightsim/1.0", WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY,
                          WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
        return h;
    }();
    if (!session.h) {
        fail(error, "WinHttpOpen");
        return false;
    }

    Handle connection;
    connection.h = WinHttpConnect(session.h, host.c_str(), port, 0);
    if (!connection.h) {
        fail(error, "WinHttpConnect");
        return false;
    }
    Handle request;
    request.h = WinHttpOpenRequest(connection.h, L"GET", path.c_str(), nullptr, WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES,
                                   isHttps ? WINHTTP_FLAG_SECURE : 0);
    if (!request.h) {
        fail(error, "WinHttpOpenRequest");
        return false;
    }
    const int t = static_cast<int>(timeoutMs);
    WinHttpSetTimeouts(request.h, t, t, t, t);
    if (!WinHttpSendRequest(request.h, WINHTTP_NO_ADDITIONAL_HEADERS, 0, WINHTTP_NO_REQUEST_DATA, 0, 0, 0) || !WinHttpReceiveResponse(request.h, nullptr)) {
        fail(error, "request failed");
        return false;
    }
    DWORD status = 0, size = sizeof(status);
    WinHttpQueryHeaders(request.h, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER, WINHTTP_HEADER_NAME_BY_INDEX, &status, &size, WINHTTP_NO_HEADER_INDEX);
    if (status < 200 || status >= 300) {
        if (error) *error = "HTTP " + std::to_string(status);
        return false;
    }
    for (;;) {
        DWORD available = 0;
        if (!WinHttpQueryDataAvailable(request.h, &available)) {
            fail(error, "read failed");
            return false;
        }
        if (available == 0) break;
        const std::size_t offset = body.size();
        body.resize(offset + available);
        DWORD read = 0;
        if (!WinHttpReadData(request.h, body.data() + offset, available, &read)) {
            fail(error, "read failed");
            return false;
        }
        body.resize(offset + read);
    }
    return true;
}

bool httpDownloadToFile(const std::string& url,
                        const std::filesystem::path& destination,
                        const HttpProgressCallback& progress,
                        const std::atomic<bool>* cancelFlag,
                        std::string* error,
                        unsigned connectTimeoutMs,
                        unsigned receiveTimeoutMs) {
    std::wstring host, path;
    INTERNET_PORT port = 0;
    bool isHttps = false;
    if (!crackUrl(url, host, path, port, isHttps, error)) return false;

    Handle session;
    session.h = WinHttpOpen(L"Super-DDCCSS-WWorld-Updater/1.0", WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY,
                            WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
    if (!session.h) {
        fail(error, "WinHttpOpen");
        return false;
    }
    WinHttpSetTimeouts(session.h, static_cast<int>(connectTimeoutMs), static_cast<int>(connectTimeoutMs),
                       static_cast<int>(connectTimeoutMs), static_cast<int>(receiveTimeoutMs));

    Handle connection;
    connection.h = WinHttpConnect(session.h, host.c_str(), port, 0);
    if (!connection.h) {
        fail(error, "WinHttpConnect");
        return false;
    }
    Handle request;
    request.h = WinHttpOpenRequest(connection.h, L"GET", path.c_str(), nullptr, WINHTTP_NO_REFERER,
                                   WINHTTP_DEFAULT_ACCEPT_TYPES, isHttps ? WINHTTP_FLAG_SECURE : 0);
    if (!request.h) {
        fail(error, "WinHttpOpenRequest");
        return false;
    }
    if (!WinHttpSendRequest(request.h, WINHTTP_NO_ADDITIONAL_HEADERS, 0, WINHTTP_NO_REQUEST_DATA, 0, 0, 0) ||
        !WinHttpReceiveResponse(request.h, nullptr)) {
        fail(error, "download request failed");
        return false;
    }

    DWORD status = 0, statusSize = sizeof(status);
    WinHttpQueryHeaders(request.h, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER,
                        WINHTTP_HEADER_NAME_BY_INDEX, &status, &statusSize, WINHTTP_NO_HEADER_INDEX);
    if (status < 200 || status >= 300) {
        if (error) *error = "HTTP " + std::to_string(status);
        return false;
    }

    std::uint64_t totalBytes = 0;
    wchar_t clBuf[64] = {};
    DWORD clSize = sizeof(clBuf);
    if (WinHttpQueryHeaders(request.h, WINHTTP_QUERY_CONTENT_LENGTH, WINHTTP_HEADER_NAME_BY_INDEX,
                            clBuf, &clSize, WINHTTP_NO_HEADER_INDEX)) {
        try {
            totalBytes = std::stoull(clBuf);
        } catch (...) {
            totalBytes = 0;
        }
    }

    std::error_code ec;
    if (destination.has_parent_path()) {
        std::filesystem::create_directories(destination.parent_path(), ec);
    }
    std::ofstream out(destination, std::ios::binary | std::ios::trunc);
    if (!out) {
        if (error) *error = "cannot create file: " + destination.string();
        return false;
    }

    std::vector<char> buf(64u * 1024u);
    std::uint64_t downloaded = 0;
    if (progress) progress(0, totalBytes);

    for (;;) {
        if (cancelFlag && cancelFlag->load(std::memory_order_relaxed)) {
            out.close();
            std::filesystem::remove(destination, ec);
            if (error) *error = "cancelled";
            return false;
        }
        DWORD available = 0;
        if (!WinHttpQueryDataAvailable(request.h, &available)) {
            out.close();
            std::filesystem::remove(destination, ec);
            fail(error, "download read query failed");
            return false;
        }
        if (available == 0) break;

        DWORD remaining = available;
        while (remaining > 0) {
            if (cancelFlag && cancelFlag->load(std::memory_order_relaxed)) {
                out.close();
                std::filesystem::remove(destination, ec);
                if (error) *error = "cancelled";
                return false;
            }
            const DWORD want = std::min<DWORD>(remaining, static_cast<DWORD>(buf.size()));
            DWORD got = 0;
            if (!WinHttpReadData(request.h, buf.data(), want, &got)) {
                out.close();
                std::filesystem::remove(destination, ec);
                fail(error, "download read failed");
                return false;
            }
            if (got == 0) break;
            out.write(buf.data(), static_cast<std::streamsize>(got));
            if (!out) {
                out.close();
                std::filesystem::remove(destination, ec);
                if (error) *error = "disk write failed";
                return false;
            }
            downloaded += got;
            remaining -= got;
            if (progress) progress(downloaded, totalBytes);
        }
    }

    out.flush();
    if (!out) {
        out.close();
        std::filesystem::remove(destination, ec);
        if (error) *error = "disk flush failed";
        return false;
    }
    out.close();
    if (progress) progress(downloaded, totalBytes > 0 ? totalBytes : downloaded);
    return true;
}

bool httpPost(const std::string& url,
              const std::string& contentType,
              const std::vector<HttpHeader>& headers,
              const std::vector<std::uint8_t>& requestBody,
              std::vector<std::uint8_t>& responseBody,
              std::string* error,
              unsigned timeoutMs) {
    responseBody.clear();
    std::wstring host, path;
    INTERNET_PORT port = 0;
    bool isHttps = false;
    if (!crackUrl(url, host, path, port, isHttps, error)) return false;

    Handle session;
    session.h = WinHttpOpen(L"Super-DDCCSS-WWorld-Diag/1.0", WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY,
                            WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
    if (!session.h) {
        fail(error, "WinHttpOpen");
        return false;
    }
    const int t = static_cast<int>(timeoutMs);
    WinHttpSetTimeouts(session.h, t, t, t, t);

    Handle connection;
    connection.h = WinHttpConnect(session.h, host.c_str(), port, 0);
    if (!connection.h) {
        fail(error, "WinHttpConnect");
        return false;
    }
    Handle request;
    request.h = WinHttpOpenRequest(connection.h, L"POST", path.c_str(), nullptr, WINHTTP_NO_REFERER,
                                   WINHTTP_DEFAULT_ACCEPT_TYPES, isHttps ? WINHTTP_FLAG_SECURE : 0);
    if (!request.h) {
        fail(error, "WinHttpOpenRequest");
        return false;
    }

    std::string hdrText;
    if (!contentType.empty()) {
        hdrText += "Content-Type: " + contentType + "\r\n";
    }
    for (const auto& h : headers) {
        if (!h.name.empty()) {
            hdrText += h.name + ": " + h.value + "\r\n";
        }
    }
    const std::wstring wHdr = widen(hdrText);
    const DWORD totalLen = static_cast<DWORD>(requestBody.size());

    if (!WinHttpSendRequest(request.h,
                            wHdr.empty() ? WINHTTP_NO_ADDITIONAL_HEADERS : wHdr.c_str(),
                            wHdr.empty() ? 0 : static_cast<DWORD>(wHdr.size()),
                            WINHTTP_NO_REQUEST_DATA, 0, totalLen, 0)) {
        fail(error, "POST send headers failed");
        return false;
    }

    std::size_t sent = 0;
    while (sent < requestBody.size()) {
        const DWORD chunk = static_cast<DWORD>(std::min<std::size_t>(requestBody.size() - sent, 64u * 1024u));
        DWORD written = 0;
        if (!WinHttpWriteData(request.h, requestBody.data() + sent, chunk, &written) || written == 0) {
            fail(error, "POST write body failed");
            return false;
        }
        sent += written;
    }

    if (!WinHttpReceiveResponse(request.h, nullptr)) {
        fail(error, "POST receive response failed");
        return false;
    }

    DWORD status = 0, statusSize = sizeof(status);
    WinHttpQueryHeaders(request.h, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER,
                        WINHTTP_HEADER_NAME_BY_INDEX, &status, &statusSize, WINHTTP_NO_HEADER_INDEX);

    for (;;) {
        DWORD available = 0;
        if (!WinHttpQueryDataAvailable(request.h, &available)) {
            fail(error, "POST read failed");
            return false;
        }
        if (available == 0) break;
        const std::size_t offset = responseBody.size();
        responseBody.resize(offset + available);
        DWORD read = 0;
        if (!WinHttpReadData(request.h, responseBody.data() + offset, available, &read)) {
            fail(error, "POST read failed");
            return false;
        }
        responseBody.resize(offset + read);
    }

    if (status < 200 || status >= 300) {
        if (error) {
            std::string snippet(reinterpret_cast<const char*>(responseBody.data()),
                                std::min<std::size_t>(responseBody.size(), 180u));
            *error = "HTTP " + std::to_string(status) + (snippet.empty() ? "" : (": " + snippet));
        }
        return false;
    }
    return true;
}

#else

bool httpGet(const std::string&, std::vector<std::uint8_t>&, std::string* error, unsigned) {
    if (error) *error = "httpGet is not implemented on this platform yet";
    return false;
}

bool httpDownloadToFile(const std::string&, const std::filesystem::path&, const HttpProgressCallback&,
                        const std::atomic<bool>*, std::string* error, unsigned, unsigned) {
    if (error) *error = "httpDownloadToFile is not implemented on this platform yet";
    return false;
}

bool httpPost(const std::string&, const std::string&, const std::vector<HttpHeader>&,
              const std::vector<std::uint8_t>&, std::vector<std::uint8_t>&, std::string* error, unsigned) {
    if (error) *error = "httpPost is not implemented on this platform yet";
    return false;
}

#endif

} // namespace fsim::platform
