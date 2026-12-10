#include "applications/viewer/HotUpdater.h"

#include <catch2/catch_test_macros.hpp>

#include <zlib.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace {

std::string gzipCompress(const std::string& input) {
    z_stream zs{};
    REQUIRE(deflateInit2(&zs, Z_DEFAULT_COMPRESSION, Z_DEFLATED, 16 + MAX_WBITS, 8, Z_DEFAULT_STRATEGY) == Z_OK);
    zs.next_in = reinterpret_cast<Bytef*>(const_cast<char*>(input.data()));
    zs.avail_in = static_cast<uInt>(input.size());

    std::string out;
    std::array<std::uint8_t, 32768> buf{};
    int rc = Z_OK;
    while (rc != Z_STREAM_END) {
        zs.next_out = reinterpret_cast<Bytef*>(buf.data());
        zs.avail_out = static_cast<uInt>(buf.size());
        rc = deflate(&zs, Z_FINISH);
        REQUIRE((rc == Z_OK || rc == Z_STREAM_END));
        const std::size_t produced = buf.size() - static_cast<std::size_t>(zs.avail_out);
        if (produced > 0) {
            out.append(reinterpret_cast<const char*>(buf.data()), produced);
        }
    }
    deflateEnd(&zs);
    return out;
}

void writeTextFile(const std::filesystem::path& p, const std::string& content) {
    std::error_code ec;
    if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path(), ec);
    std::ofstream f(p, std::ios::binary | std::ios::trunc);
    REQUIRE(f.good());
    f.write(content.data(), static_cast<std::streamsize>(content.size()));
    REQUIRE(f.good());
}

struct ScopedTempDir {
    std::filesystem::path path;
    ScopedTempDir() {
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        path = std::filesystem::temp_directory_path() / ("fsim_hot_updater_sync_test_" + std::to_string(stamp));
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
        std::filesystem::create_directories(path, ec);
    }
    ~ScopedTempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }
};

} // namespace

TEST_CASE("HotUpdater::isSafeRelativeUpdatePath blocks traversal and normalizes slashes", "[hot-updater]") {
    using fsim::app::HotUpdater;
    std::string norm;

    REQUIRE(HotUpdater::isSafeRelativeUpdatePath("bin/flightsim-viewer.exe", norm));
    CHECK(norm == "bin/flightsim-viewer.exe");

    REQUIRE(HotUpdater::isSafeRelativeUpdatePath("bin\\libfsim.dll", norm));
    CHECK(norm == "bin/libfsim.dll");

    REQUIRE(HotUpdater::isSafeRelativeUpdatePath("README.txt", norm));
    CHECK(norm == "README.txt");

    CHECK_FALSE(HotUpdater::isSafeRelativeUpdatePath("", norm));
    CHECK_FALSE(HotUpdater::isSafeRelativeUpdatePath("../escape.dll", norm));
    CHECK_FALSE(HotUpdater::isSafeRelativeUpdatePath("bin/../../escape.dll", norm));
    CHECK_FALSE(HotUpdater::isSafeRelativeUpdatePath("/abs/path.bin", norm));
    CHECK_FALSE(HotUpdater::isSafeRelativeUpdatePath("\\unc\\server\\file", norm));
    CHECK_FALSE(HotUpdater::isSafeRelativeUpdatePath("C:/Windows/cmd.exe", norm));
    CHECK_FALSE(HotUpdater::isSafeRelativeUpdatePath("bin//double.dll", norm));
    CHECK_FALSE(HotUpdater::isSafeRelativeUpdatePath("bin/./dot.dll", norm));
    CHECK_FALSE(HotUpdater::isSafeRelativeUpdatePath("bin/", norm));
}

TEST_CASE("HotUpdater gzip decompression verifies multi-block content and rejects corruption", "[hot-updater]") {
    using fsim::app::HotUpdater;

    // Build a 180 KB deterministic payload spanning multiple zlib buffers.
    std::string raw;
    raw.reserve(180000);
    for (int i = 0; i < 6000; ++i) {
        raw += "FSIM_SYNC_BLOCK_" + std::to_string(i) + "_PAYLOAD\n";
    }
    const std::string rawSha = HotUpdater::sha256BytesHex(raw.data(), raw.size());
    const std::string gz = gzipCompress(raw);

    // In-memory gunzip
    std::string inflated;
    std::string err;
    REQUIRE(HotUpdater::gunzipBytes(gz.data(), gz.size(), inflated, &err));
    CHECK(inflated == raw);

    // Truncated stream rejected
    std::string badOut;
    CHECK_FALSE(HotUpdater::gunzipBytes(gz.data(), gz.size() / 2, badOut, &err));
    CHECK_FALSE(HotUpdater::gunzipBytes("not gzip data", 13, badOut, &err));

    // Streaming file gunzip + SHA-256
    ScopedTempDir tmp;
    const auto gzPath = tmp.path / "obj.gz";
    const auto outPath = tmp.path / "nested" / "payload.bin";
    writeTextFile(gzPath, gz);

    std::uint64_t outBytes = 0;
    std::string outSha;
    REQUIRE(HotUpdater::gunzipFileAndHash(gzPath, outPath, outBytes, outSha, &err));
    CHECK(outBytes == raw.size());
    CHECK(outSha == rawSha);
    CHECK(std::filesystem::file_size(outPath) == raw.size());

    // Corrupt gzip file fails cleanly without creating destination
    const auto badGzPath = tmp.path / "corrupt.gz";
    const auto badDest = tmp.path / "bad_out.bin";
    writeTextFile(badGzPath, gz.substr(0, gz.size() - 12));
    CHECK_FALSE(HotUpdater::gunzipFileAndHash(badGzPath, badDest, outBytes, outSha, &err));
    CHECK_FALSE(std::filesystem::exists(badDest));
}

TEST_CASE("HotUpdater::parseFileSyncManifest validates schema and entries", "[hot-updater]") {
    using fsim::app::HotUpdateFileEntry;
    using fsim::app::HotUpdater;

    const std::string shaA = HotUpdater::sha256BytesHex("alpha", 5);
    const std::string gzShaA = HotUpdater::sha256BytesHex("gz_alpha", 8);
    const std::string validJson =
        "{\"schemaVersion\":2,\"releaseId\":\"1.1.16-test\",\"objectBasePath\":\"objects\","
        "\"files\":[{\"path\":\"bin\\\\a.exe\",\"sha256\":\"" + shaA +
        "\",\"rawBytes\":5,\"gzBytes\":25,\"gzSha256\":\"" + gzShaA + "\"}]}";

    std::string objBase;
    std::vector<HotUpdateFileEntry> entries;
    std::string err;
    REQUIRE(HotUpdater::parseFileSyncManifest(validJson, objBase, entries, &err));
    CHECK(objBase == "objects");
    REQUIRE(entries.size() == 1u);
    CHECK(entries[0].path == "bin/a.exe");
    CHECK(entries[0].sha256 == shaA);
    CHECK(entries[0].rawBytes == 5u);
    CHECK(entries[0].gzBytes == 25u);
    CHECK(entries[0].gzSha256 == gzShaA);

    // Reject schemaVersion < 2
    const std::string oldSchema = "{\"schemaVersion\":1,\"files\":[{\"path\":\"a\",\"sha256\":\"" + shaA + "\"}]}";
    CHECK_FALSE(HotUpdater::parseFileSyncManifest(oldSchema, objBase, entries, &err));

    // Reject path traversal
    const std::string traversal = "{\"schemaVersion\":2,\"files\":[{\"path\":\"../evil.dll\",\"sha256\":\"" + shaA + "\"}]}";
    CHECK_FALSE(HotUpdater::parseFileSyncManifest(traversal, objBase, entries, &err));

    // Reject malformed SHA-256
    const std::string badSha = "{\"schemaVersion\":2,\"files\":[{\"path\":\"bin/a.exe\",\"sha256\":\"1234\"}]}";
    CHECK_FALSE(HotUpdater::parseFileSyncManifest(badSha, objBase, entries, &err));
}

TEST_CASE("HotUpdater::computeFileSyncDelta selects only changed/missing files and preserves viewer.json", "[hot-updater]") {
    using fsim::app::HotUpdateFileEntry;
    using fsim::app::HotUpdater;

    ScopedTempDir tmp;
    const std::string unchangedBody = "UNCHANGED_LARGE_ASSET_PAYLOAD";
    const std::string oldBinBody = "OLD_BINARY_V1";
    const std::string newBinBody = "NEW_BINARY_V2_LONGER";
    const std::string newScriptBody = "print('hello v2')\n";
    const std::string userViewerJson = "{\"window\":{\"fullscreen\":false}}\n";
    const std::string remoteViewerJson = "{\"window\":{\"fullscreen\":true}}\n";
    const std::string newVersionJson = "{\"version\":\"1.1.16\"}\n";

    writeTextFile(tmp.path / "share" / "asset.glb", unchangedBody);
    writeTextFile(tmp.path / "bin" / "viewer.exe", oldBinBody);
    writeTextFile(tmp.path / "config" / "viewer.json", userViewerJson);
    writeTextFile(tmp.path / "config" / "version.json", "{\"version\":\"1.1.15\"}\n");

    const std::string unchangedSha = HotUpdater::sha256BytesHex(unchangedBody.data(), unchangedBody.size());
    const std::string oldBinSha = HotUpdater::sha256BytesHex(oldBinBody.data(), oldBinBody.size());
    const std::string newBinSha = HotUpdater::sha256BytesHex(newBinBody.data(), newBinBody.size());
    const std::string newScriptSha = HotUpdater::sha256BytesHex(newScriptBody.data(), newScriptBody.size());
    const std::string remoteViewerSha = HotUpdater::sha256BytesHex(remoteViewerJson.data(), remoteViewerJson.size());
    const std::string newVersionSha = HotUpdater::sha256BytesHex(newVersionJson.data(), newVersionJson.size());

    // Write local fast-path file-index.json matching localReleaseId.
    const std::string idxJson =
        "{\"releaseId\":\"1.1.15-rel\",\"files\":{"
        "\"share/asset.glb\":\"" + unchangedSha + "\","
        "\"bin/viewer.exe\":\"" + oldBinSha + "\"}}";
    writeTextFile(tmp.path / "config" / "file-index.json", idxJson);

    const std::vector<HotUpdateFileEntry> remoteFiles = {
        {"share/asset.glb", unchangedSha, unchangedBody.size(), 100, ""},
        {"bin/viewer.exe", newBinSha, newBinBody.size(), 500, ""},
        {"python/fsim/world.py", newScriptSha, newScriptBody.size(), 200, ""},
        {"config/viewer.json", remoteViewerSha, remoteViewerJson.size(), 80, ""},
        {"config/version.json", newVersionSha, newVersionJson.size(), 40, ""},
    };

    std::uint64_t totalGz = 0;
    const auto delta = HotUpdater::computeFileSyncDelta(tmp.path, "1.1.15-rel", remoteFiles, &totalGz);
    REQUIRE(delta.size() == 3u);
    CHECK(delta[0].path == "bin/viewer.exe");
    CHECK(delta[1].path == "python/fsim/world.py");
    CHECK(delta[2].path == "config/version.json");
    CHECK(totalGz == 500u + 200u + 40u);

    // Without config/file-index.json (fallback SHA-256 scan), exact same 3 files are selected!
    std::filesystem::remove(tmp.path / "config" / "file-index.json");
    std::uint64_t totalGzFallback = 0;
    const auto deltaFallback = HotUpdater::computeFileSyncDelta(tmp.path, "1.1.15-rel", remoteFiles, &totalGzFallback);
    REQUIRE(deltaFallback.size() == 3u);
    CHECK(totalGzFallback == 740u);

    // When config/viewer.json is absent locally, it IS included in the delta.
    std::filesystem::remove(tmp.path / "config" / "viewer.json");
    std::uint64_t totalGzNoViewer = 0;
    const auto deltaNoViewer = HotUpdater::computeFileSyncDelta(tmp.path, "1.1.15-rel", remoteFiles, &totalGzNoViewer);
    REQUIRE(deltaNoViewer.size() == 4u);
    CHECK(totalGzNoViewer == 820u);
}
