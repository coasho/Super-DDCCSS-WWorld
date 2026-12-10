#include <catch2/catch_test_macros.hpp>

#include "applications/viewer/LivePythonRunner.h"
#include "applications/viewer/ScenarioPackage.h"
#include "applications/viewer/ViewerControlServer.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>

namespace {

std::filesystem::path makeUniqueTempDir(const std::string& tag) {
    static std::atomic<std::uint64_t> seq{1u};
    const auto ticks = static_cast<std::uint64_t>(
        std::chrono::steady_clock::now().time_since_epoch().count());
    const std::filesystem::path dir =
        std::filesystem::temp_directory_path() /
        ("fsim_test_" + tag + "_" + std::to_string(ticks) + "_" + std::to_string(seq.fetch_add(1u)));
    std::filesystem::create_directories(dir);
    return dir;
}

struct ScopedDirCleanup {
    std::filesystem::path dir;
    ~ScopedDirCleanup() {
        std::error_code ec;
        if (!dir.empty()) std::filesystem::remove_all(dir, ec);
    }
};

void writeFile(const std::filesystem::path& p, const std::string& content) {
    std::filesystem::create_directories(p.parent_path());
    std::ofstream out(p, std::ios::binary | std::ios::trunc);
    REQUIRE(out.good());
    out.write(content.data(), static_cast<std::streamsize>(content.size()));
    REQUIRE(out.good());
}

std::string readFile(const std::filesystem::path& p) {
    std::ifstream in(p, std::ios::binary);
    REQUIRE(in.good());
    return std::string{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

void appendU16(std::string& buf, std::uint16_t v) {
    buf.push_back(static_cast<char>(v & 0xFFu));
    buf.push_back(static_cast<char>((v >> 8u) & 0xFFu));
}

void appendU32(std::string& buf, std::uint32_t v) {
    buf.push_back(static_cast<char>(v & 0xFFu));
    buf.push_back(static_cast<char>((v >> 8u) & 0xFFu));
    buf.push_back(static_cast<char>((v >> 16u) & 0xFFu));
    buf.push_back(static_cast<char>((v >> 24u) & 0xFFu));
}

/// Craft a minimal valid STORE ZIP with an arbitrary raw entry name (used to test Zip-Slip rejection).
void writeSingleEntryRawZip(const std::filesystem::path& outZip,
                            const std::string& rawEntryName,
                            const std::string& payload) {
    // IEEE CRC-32
    std::uint32_t crc = 0xFFFFFFFFu;
    for (char rawB : payload) {
        const auto b = static_cast<unsigned char>(rawB);
        crc ^= b;
        for (int k = 0; k < 8; ++k) {
            crc = (crc & 1u) ? (0xEDB88320u ^ (crc >> 1u)) : (crc >> 1u);
        }
    }
    crc ^= 0xFFFFFFFFu;

    std::string zip;
    const std::uint32_t localOff = 0u;
    appendU32(zip, 0x04034B50u);
    appendU16(zip, 20u);
    appendU16(zip, 0x0800u);
    appendU16(zip, 0u);
    appendU16(zip, 0u);
    appendU16(zip, 0u);
    appendU32(zip, crc);
    appendU32(zip, static_cast<std::uint32_t>(payload.size()));
    appendU32(zip, static_cast<std::uint32_t>(payload.size()));
    appendU16(zip, static_cast<std::uint16_t>(rawEntryName.size()));
    appendU16(zip, 0u);
    zip += rawEntryName;
    zip += payload;

    const std::uint32_t cdOff = static_cast<std::uint32_t>(zip.size());
    appendU32(zip, 0x02014B50u);
    appendU16(zip, 20u);
    appendU16(zip, 20u);
    appendU16(zip, 0x0800u);
    appendU16(zip, 0u);
    appendU16(zip, 0u);
    appendU16(zip, 0u);
    appendU32(zip, crc);
    appendU32(zip, static_cast<std::uint32_t>(payload.size()));
    appendU32(zip, static_cast<std::uint32_t>(payload.size()));
    appendU16(zip, static_cast<std::uint16_t>(rawEntryName.size()));
    appendU16(zip, 0u);
    appendU16(zip, 0u);
    appendU16(zip, 0u);
    appendU16(zip, 0u);
    appendU32(zip, 0u);
    appendU32(zip, localOff);
    zip += rawEntryName;

    const std::uint32_t cdSize = static_cast<std::uint32_t>(zip.size()) - cdOff;
    appendU32(zip, 0x06054B50u);
    appendU16(zip, 0u);
    appendU16(zip, 0u);
    appendU16(zip, 1u);
    appendU16(zip, 1u);
    appendU32(zip, cdSize);
    appendU32(zip, cdOff);
    appendU16(zip, 0u);
    writeFile(outZip, zip);
}

} // namespace

TEST_CASE("ScenarioPackage slug sanitization and collision-free ID allocation", "[scenario-package]") {
    using namespace fsim::app;

    CHECK(sanitizeScenarioIdSlug("My BVR Mission!.fsimscene") == "my_bvr_mission_fsimscene");
    CHECK(sanitizeScenarioIdSlug("___Leading-And-Trailing___") == "leading-and-trailing");
    CHECK(sanitizeScenarioIdSlug("超视距演练") == "imported_scenario");

    ScopedDirCleanup tmp{makeUniqueTempDir("slug")};
    std::filesystem::create_directories(tmp.dir / "alpha");
    std::filesystem::create_directories(tmp.dir / "alpha_2");

    bool renamed = false;
    CHECK(allocateUniqueScenarioId(tmp.dir, "alpha", &renamed) == "alpha_3");
    CHECK(renamed);

    renamed = true;
    CHECK(allocateUniqueScenarioId(tmp.dir, "beta_new", &renamed) == "beta_new");
    CHECK_FALSE(renamed);
}

TEST_CASE("ScenarioPackage export and import round-trip (STORE + DEFLATE) excludes derived runs and deduplicates", "[scenario-package]") {
    using namespace fsim::app;

    ScopedDirCleanup tmp{makeUniqueTempDir("roundtrip")};
    const std::filesystem::path srcScenarios = tmp.dir / "src_scenarios";
    const std::filesystem::path dstScenarios = tmp.dir / "dst_scenarios";
    const std::filesystem::path projDir = srcScenarios / "bvr_package_demo";

    const std::string mainPy =
        "SCENARIO_META = {\n"
        "    'title': 'BVR 导包测试想定',\n"
        "    'description': 'Round-trip package test',\n"
        "    'tags': ['bvr'],\n"
        "}\n"
        "def setup(sim):\n"
        "    pass\n";
    const std::string helperPy = "def wingman_rule():\n    return 42\n";
    const std::string cfgJson = "{\"wave\": 1}\n";

    writeFile(projDir / "main.py", mainPy);
    writeFile(projDir / "helpers" / "tactics.py", helperPy);
    writeFile(projDir / "config.json", cfgJson);
    // Derived artifacts that MUST NOT be exported
    writeFile(projDir / "runs" / "20261209_001.fsrec", "FAKE_REPLAY_BYTES");
    writeFile(projDir / "__pycache__" / "main.cpython-313.pyc", "PYC");
    writeFile(projDir / ".secret_dotfile", "HIDDEN");

    // 1. Export via zero-dependency pure-C++ STORE fallback (empty pythonExe)
    const std::filesystem::path pkgStore = tmp.dir / "exported_store.fsimscene";
    ScenarioExportResult expStore{};
    std::string err;
    REQUIRE(exportScenarioPackage(srcScenarios, "bvr_package_demo", pkgStore, {}, "1.1.14", expStore, err));
    CHECK(err.empty());
    CHECK(expStore.fileCount == 3u);
    CHECK(expStore.packageBytes > 64u);
    CHECK(std::filesystem::is_regular_file(pkgStore));

    // Import into empty destination scenarios dir
    ScenarioImportResult imp1{};
    REQUIRE(importScenarioPackage(pkgStore, dstScenarios, {}, imp1, err));
    CHECK(err.empty());
    CHECK(imp1.scenarioId == "bvr_package_demo");
    CHECK(imp1.title == "BVR 导包测试想定");
    CHECK(imp1.entryFile == "main.py");
    CHECK(imp1.fileCount == 3u);
    CHECK_FALSE(imp1.renamedForCollision);
    CHECK(readFile(dstScenarios / "bvr_package_demo" / "main.py") == mainPy);
    CHECK(readFile(dstScenarios / "bvr_package_demo" / "helpers" / "tactics.py") == helperPy);
    CHECK(readFile(dstScenarios / "bvr_package_demo" / "config.json") == cfgJson);
    CHECK(std::filesystem::is_directory(dstScenarios / "bvr_package_demo" / "runs"));
    CHECK_FALSE(std::filesystem::exists(dstScenarios / "bvr_package_demo" / "runs" / "20261209_001.fsrec"));
    CHECK_FALSE(std::filesystem::exists(dstScenarios / "bvr_package_demo" / "__pycache__"));
    CHECK_FALSE(std::filesystem::exists(dstScenarios / "bvr_package_demo" / ".secret_dotfile"));

    // 2. Re-importing same package must auto-deduplicate instead of overwriting!
    writeFile(dstScenarios / "bvr_package_demo" / "config.json", "{\"modified\": true}\n");
    ScenarioImportResult imp2{};
    REQUIRE(importScenarioPackage(pkgStore, dstScenarios, {}, imp2, err));
    CHECK(imp2.scenarioId == "bvr_package_demo_2");
    CHECK(imp2.renamedForCollision);
    CHECK(readFile(dstScenarios / "bvr_package_demo" / "config.json") == "{\"modified\": true}\n");
    CHECK(readFile(dstScenarios / "bvr_package_demo_2" / "config.json") == cfgJson);

    // 3. Export + import with bundled Python DEFLATE when available
    const std::filesystem::path pyExe = LivePythonRunner::resolvePythonExecutable();
    if (!pyExe.empty() && std::filesystem::is_regular_file(pyExe)) {
        const std::filesystem::path pkgDeflate = tmp.dir / "exported_deflate.fsimscene";
        ScenarioExportResult expDef{};
        REQUIRE(exportScenarioPackage(srcScenarios, "bvr_package_demo", pkgDeflate, pyExe, "1.1.14", expDef, err));
        CHECK(expDef.fileCount == 3u);
        ScenarioImportResult imp3{};
        REQUIRE(importScenarioPackage(pkgDeflate, dstScenarios, pyExe, imp3, err));
        CHECK(imp3.scenarioId == "bvr_package_demo_3");
        CHECK(imp3.fileCount == 3u);
        CHECK(readFile(dstScenarios / "bvr_package_demo_3" / "helpers" / "tactics.py") == helperPy);
    }
}

TEST_CASE("ScenarioPackage imports folder-zipped archive, dropped directory, and standalone .py script", "[scenario-package]") {
    using namespace fsim::app;

    ScopedDirCleanup tmp{makeUniqueTempDir("variants")};
    const std::filesystem::path dstScenarios = tmp.dir / "scenarios";

    // A. Single-folder ZIP (e.g. Explorer right-click -> Compress to ZIP)
    const std::filesystem::path folderZipSrc = tmp.dir / "zip_src";
    writeFile(folderZipSrc / "carrier_ops_pack" / "scenario.py",
              "SCENARIO_META = {'title': '航母压缩包'}\ndef setup(sim): pass\n");
    const std::filesystem::path plainZip = tmp.dir / "arbitrary_name.zip";
    std::string err;
    REQUIRE(writeUncompressedZipFromDir(folderZipSrc, plainZip, err));

    ScenarioImportResult rZip{};
    REQUIRE(importScenarioPackage(plainZip, dstScenarios, {}, rZip, err));
    CHECK(rZip.scenarioId == "carrier_ops_pack");
    CHECK(rZip.entryFile == "scenario.py");
    CHECK(rZip.title == "航母压缩包");
    CHECK(std::filesystem::is_regular_file(dstScenarios / "carrier_ops_pack" / "scenario.py"));

    // B. Dropped directory
    const std::filesystem::path droppedDir = tmp.dir / "dropped_refuel_dir";
    writeFile(droppedDir / "main.py", "SCENARIO_META = {'title': '拖拽目录加油'}\ndef setup(sim): pass\n");
    writeFile(droppedDir / "notes.txt", "boom envelope");
    ScenarioImportResult rDir{};
    REQUIRE(importScenarioPackage(droppedDir, dstScenarios, {}, rDir, err));
    CHECK(rDir.scenarioId == "dropped_refuel_dir");
    CHECK(rDir.fileCount == 2u);
    CHECK(readFile(dstScenarios / "dropped_refuel_dir" / "notes.txt") == "boom envelope");

    // C. Standalone .py file
    const std::filesystem::path singlePy = tmp.dir / "quick_wvr_test.py";
    writeFile(singlePy, "SCENARIO_META = {'title': '单文件格斗'}\ndef setup(sim): pass\n");
    ScenarioImportResult rPy{};
    REQUIRE(importScenarioPackage(singlePy, dstScenarios, {}, rPy, err));
    CHECK(rPy.scenarioId == "quick_wvr_test");
    CHECK(rPy.entryFile == "main.py");
    CHECK(rPy.title == "单文件格斗");
    CHECK(std::filesystem::is_regular_file(dstScenarios / "quick_wvr_test" / "main.py"));
}

TEST_CASE("ScenarioPackage blocks Zip-Slip traversal and rejects invalid files cleanly", "[scenario-package]") {
    using namespace fsim::app;

    ScopedDirCleanup tmp{makeUniqueTempDir("security")};
    const std::filesystem::path dstScenarios = tmp.dir / "scenarios";

    // 1. Zip-Slip path traversal
    const std::filesystem::path evilZip = tmp.dir / "evil_slip.fsimscene";
    writeSingleEntryRawZip(evilZip, "../escaped_evil.py", "print('pwned')\n");
    ScenarioImportResult res{};
    std::string err;
    CHECK_FALSE(importScenarioPackage(evilZip, dstScenarios, {}, res, err));
    CHECK_FALSE(err.empty());
    CHECK_FALSE(std::filesystem::exists(tmp.dir / "escaped_evil.py"));
    CHECK_FALSE(std::filesystem::exists(dstScenarios / "evil_slip"));

    // 2. Non-ZIP masquerading as .fsimscene
    const std::filesystem::path fakePkg = tmp.dir / "fake.fsimscene";
    writeFile(fakePkg, "NOT A ZIP ARCHIVE AT ALL 12345678901234567890");
    CHECK_FALSE(importScenarioPackage(fakePkg, dstScenarios, {}, res, err));
    CHECK_FALSE(err.empty());

    // 3. ZIP missing main.py / scenario.py
    const std::filesystem::path noEntryZip = tmp.dir / "no_entry.zip";
    writeSingleEntryRawZip(noEntryZip, "readme.txt", "hello");
    CHECK_FALSE(importScenarioPackage(noEntryZip, dstScenarios, {}, res, err));
    CHECK_FALSE(err.empty());

    // 4. Unsupported extension
    const std::filesystem::path badExt = tmp.dir / "image.png";
    writeFile(badExt, "PNG");
    CHECK_FALSE(isSupportedScenarioImportPath(badExt));
    CHECK_FALSE(importScenarioPackage(badExt, dstScenarios, {}, res, err));
    CHECK_FALSE(err.empty());
}
