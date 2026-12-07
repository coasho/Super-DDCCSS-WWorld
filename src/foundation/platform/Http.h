#pragma once

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

namespace fsim::platform {

struct HttpHeader {
    std::string name;
    std::string value;
};

using HttpProgressCallback = std::function<void(std::uint64_t downloadedBytes, std::uint64_t totalBytes)>;

/// Blocking HTTP(S) GET of a small resource (tiles, manifests). Windows: WinHTTP (no
/// extra runtime). Returns false with `error` set on any failure, including
/// non-2xx status codes. `timeoutMs` bounds connect + receive.
bool httpGet(const std::string& url, std::vector<std::uint8_t>& body, std::string* error = nullptr, unsigned timeoutMs = 15000);

/// Streaming HTTP(S) GET directly to a local file with byte-level progress and optional
/// cancellation. Removes partial output on cancellation or error.
bool httpDownloadToFile(const std::string& url,
                        const std::filesystem::path& destination,
                        const HttpProgressCallback& progress = {},
                        const std::atomic<bool>* cancelFlag = nullptr,
                        std::string* error = nullptr,
                        unsigned connectTimeoutMs = 15000,
                        unsigned receiveTimeoutMs = 30000);

/// Blocking HTTP(S) POST with binary body and optional extra headers (e.g. diagnostic log upload).
bool httpPost(const std::string& url,
              const std::string& contentType,
              const std::vector<HttpHeader>& headers,
              const std::vector<std::uint8_t>& requestBody,
              std::vector<std::uint8_t>& responseBody,
              std::string* error = nullptr,
              unsigned timeoutMs = 30000);

} // namespace fsim::platform
