#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "foundation/transport/Recording.h"
#include "foundation/transport/TacviewAcmiExporter.h"

#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

using namespace fsim;

namespace {

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

ipc::RecordedVehicle makeVehicle(std::uint32_t id, std::uint64_t gen, std::uint8_t alive,
                                 const char* name, const char* type) {
    ipc::RecordedVehicle row{};
    row.id = id;
    row.generation = gen;
    row.alive = alive;
    row.controlLevel = 2;
    std::strncpy(row.name, name, sizeof(row.name) - 1);
    std::strncpy(row.type, type, sizeof(row.type) - 1);
    return row;
}

ipc::VehicleSample makeSample(double simTime, double latDeg, double lonDeg, double altM,
                              double rollDeg, double pitchDeg, double yawDeg, double mach) {
    ipc::VehicleSample s{};
    s.state.simTime = simTime;
    s.state.latitudeRad = latDeg * kDegToRad;
    s.state.longitudeRad = lonDeg * kDegToRad;
    s.state.altitudeMslM = altM;
    s.state.altitudeAglM = altM;
    s.state.eulerRad[0] = rollDeg * kDegToRad;
    s.state.eulerRad[1] = pitchDeg * kDegToRad;
    s.state.eulerRad[2] = yawDeg * kDegToRad;
    s.state.mach = mach;
    s.state.airspeedTrueMs = mach * 300.0;
    s.state.fuelKg = 3000.0 - simTime * 1.5;
    s.inputs.throttle[0] = 0.85;
    return s;
}

std::string readTextFile(const std::filesystem::path& p) {
    std::ifstream in(p, std::ios::binary);
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

} // namespace

TEST_CASE("FSZ1 chunked compression preserves exact FSREC v8 parity and achieves strong ratio", "[ipc][recording][fsz1]") {
    const auto dir = std::filesystem::temp_directory_path() / "fsim_recording_acmi_test";
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    const auto rawPath = dir / "flight_raw.fsrec";
    const auto zPath = dir / "flight_compressed.fsrec";
    const auto z2Path = dir / "flight_recompressed.fsrec";

    ipc::RecordingHeader hdr{};
    hdr.capacity = 8;
    hdr.dt = 0.05;
    hdr.frameSkip = 1;
    std::strncpy(hdr.name, "bvr_test_world", sizeof(hdr.name) - 1);

    const auto blueRow = makeVehicle(101, 1, 1, "blue-eagle-1", "jsbsim:f15c");
    const auto redRow = makeVehicle(202, 1, 1, "red-flanker-1", "jsbsim:su27");
    const auto mslRow = makeVehicle(303, 2, 1, "aim-120d-1", "missile:aim-120d");

    auto writeSequence = [&](ipc::RecordWriter& w) {
        sim::EnvironmentState env{};
        env.windSpeedMs = 12.5;
        w.writeEnvironment(env);
        w.writeVehicle(0, blueRow);
        w.writeVehicle(1, redRow);

        constexpr int kFrames = 220; // > 6 chunks at 32 frames/chunk
        for (int i = 0; i < kFrames; ++i) {
            const double t = i * 0.5;
            if (i == 40) {
                w.writeVehicle(2, mslRow);
            }
            if (i == 110) {
                ipc::EngagementEvent hit{};
                hit.kind = static_cast<std::uint8_t>(ipc::EngagementKind::Hit);
                hit.slot = 1;
                hit.target = 3; // slot 2 + 1
                hit.index = 14;
                hit.simTime = t;
                std::strncpy(hit.name, "aim-120d", sizeof(hit.name) - 1);
                w.writeEvent(hit);

                ipc::EngagementEvent kill{};
                kill.kind = static_cast<std::uint8_t>(ipc::EngagementKind::CrewLost);
                kill.slot = 1;
                kill.simTime = t;
                std::strncpy(kill.name, "cockpit", sizeof(kill.name) - 1);
                w.writeEvent(kill);

                auto deadMsl = mslRow;
                deadMsl.alive = 0;
                w.writeVehicle(2, deadMsl);

                auto deadRed = redRow;
                deadRed.alive = 0;
                w.writeVehicle(1, deadRed);
            }

            std::vector<std::pair<std::uint32_t, ipc::VehicleSample>> samples;
            samples.emplace_back(0u, makeSample(t, 37.5 + 0.001 * i, -122.4 + 0.0012 * i, 9000.0 + i * 2.0, 5.0, 2.0, 90.0, 0.92));
            if (i < 110) {
                samples.emplace_back(1u, makeSample(t, 37.9 - 0.001 * i, -121.8 - 0.0012 * i, 8800.0, -3.0, 1.0, 270.0, 0.88));
            }
            if (i >= 40 && i < 110) {
                samples.emplace_back(2u, makeSample(t, 37.54 + 0.004 * (i - 40), -122.35 + 0.005 * (i - 40), 9500.0, 0.0, 4.0, 82.0, 3.2));
            }
            w.writeSnapshot(t, samples);
        }
    };

    {
        ipc::RecordWriter rawWriter;
        REQUIRE(rawWriter.open(rawPath, hdr));
        writeSequence(rawWriter);
        REQUIRE(rawWriter.finishV1());
    }
    {
        ipc::RecordWriter zWriter;
        REQUIRE(zWriter.openCompressed(zPath, hdr, 32u));
        writeSequence(zWriter);
        REQUIRE(zWriter.finishV1());
        CHECK(zWriter.compressedChunkCount() >= 7u);
    }

    CHECK_FALSE(ipc::Recording::isCompressedFile(rawPath));
    CHECK(ipc::Recording::isCompressedFile(zPath));

    const auto rawBytes = std::filesystem::file_size(rawPath);
    const auto zBytes = std::filesystem::file_size(zPath);
    REQUIRE(zBytes > 0u);
    const double ratio = static_cast<double>(rawBytes) / static_cast<double>(zBytes);
    CHECK(ratio >= 3.0);

    ipc::Recording recRaw, recZ;
    std::string err;
    REQUIRE(recRaw.load(rawPath, &err));
    REQUIRE(recZ.load(zPath, &err));
    REQUIRE(recRaw.frames().size() == 220u);
    REQUIRE(recZ.frames().size() == recRaw.frames().size());
    CHECK(std::string(recZ.header().name) == std::string(recRaw.header().name));

    for (std::size_t i = 0; i < recRaw.frames().size(); ++i) {
        const auto& a = recRaw.frames()[i];
        const auto& b = recZ.frames()[i];
        REQUIRE(a.simTime == Catch::Approx(b.simTime));
        REQUIRE(a.samples.size() == b.samples.size());
        REQUIRE(a.tableChanges.size() == b.tableChanges.size());
        REQUIRE(a.events.size() == b.events.size());
        for (std::size_t k = 0; k < a.samples.size(); ++k) {
            CHECK(a.samples[k].first == b.samples[k].first);
            CHECK(a.samples[k].second.state.latitudeRad == Catch::Approx(b.samples[k].second.state.latitudeRad));
            CHECK(a.samples[k].second.state.longitudeRad == Catch::Approx(b.samples[k].second.state.longitudeRad));
            CHECK(a.samples[k].second.state.altitudeMslM == Catch::Approx(b.samples[k].second.state.altitudeMslM));
        }
    }

    // Recording::compressFile roundtrip
    REQUIRE(ipc::Recording::compressFile(rawPath, z2Path, &err, 32u));
    CHECK(ipc::Recording::isCompressedFile(z2Path));

    // O(log N) binary search
    CHECK(recZ.findFrameIndex(-1.0) == 0u);
    CHECK(recZ.findFrameIndex(0.0) == 0u);
    CHECK(recZ.findFrameIndex(20.0) == 40u);
    CHECK(recZ.findFrameIndex(20.24) == 40u);
    CHECK(recZ.findFrameIndex(999.0) == 219u);

    // O(log C) streaming IndexedRecordingReader: decompress ONLY the single target chunk!
    ipc::IndexedRecordingReader reader;
    REQUIRE(reader.open(zPath, &err));
    CHECK(reader.chunkCount() >= 7u);
    CHECK(reader.frameCount() == 220u);
    CHECK(reader.chunksDecompressed() == 0u);

    // Jump straight to t = 80.0 s (frame 160, chunk 5) -> only 1 chunk decompressed!
    ipc::Recording::Frame f160;
    std::vector<std::pair<std::uint32_t, ipc::RecordedVehicle>> activeAt160;
    REQUIRE(reader.readFrameAt(80.0, f160, &activeAt160, &err));
    CHECK(reader.chunksDecompressed() == 1u);
    CHECK(f160.simTime == Catch::Approx(80.0));
    REQUIRE(f160.samples.size() == 1u); // only blue-eagle-1 alive after frame 110
    REQUIRE(activeAt160.size() == 1u);
    CHECK(activeAt160[0].first == 0u);
    CHECK(std::string(activeAt160[0].second.name) == "blue-eagle-1");

    // Second query within the SAME chunk hits hot cache (0 extra decompressions)
    ipc::Recording::Frame f165;
    REQUIRE(reader.readFrameAt(82.5, f165, nullptr, &err));
    CHECK(reader.chunksDecompressed() == 1u);
    CHECK(f165.simTime == Catch::Approx(82.5));

    // Jump back to t = 30.0 s (frame 60, chunk 1) where all 3 vehicles (blue, red, aim-120d) are alive!
    ipc::Recording::Frame f60;
    std::vector<std::pair<std::uint32_t, ipc::RecordedVehicle>> activeAt60;
    REQUIRE(reader.readFrameAt(30.0, f60, &activeAt60, &err));
    CHECK(reader.chunksDecompressed() == 2u);
    CHECK(f60.simTime == Catch::Approx(30.0));
    REQUIRE(f60.samples.size() == 3u);
    REQUIRE(activeAt60.size() == 3u);
    CHECK(std::string(activeAt60[2].second.name) == "aim-120d-1");

    reader.close();

    // Tacview ACMI 2.2 export verification from the compressed FSZ1 recording
    const auto acmiPath = dir / "flight_test.txt.acmi";
    ipc::TacviewAcmiExportOptions opt;
    opt.referenceTimeUtc = "2026-12-10T00:00:00Z";
    ipc::TacviewAcmiExportStats stats{};
    REQUIRE(ipc::exportRecordingFileToTacviewAcmi(zPath, acmiPath, opt, &stats, &err));
    CHECK(stats.framesExported == 220u);
    CHECK(stats.uniqueObjects == 3u);
    CHECK(stats.eventsExported == 2u);
    CHECK(stats.bytesWritten > 200u);

    const std::string acmi = readTextFile(acmiPath);
    CHECK(acmi.find("FileType=text/acmi/tacview\n") == 0u);
    CHECK(acmi.find("FileVersion=2.2\n") != std::string::npos);
    CHECK(acmi.find("0,ReferenceTime=2026-12-10T00:00:00Z\n") != std::string::npos);
    CHECK(acmi.find("0,DataSource=Super-DDCCSS-WWorld\n") != std::string::npos);
    CHECK(acmi.find("0,Title=bvr_test_world\n") != std::string::npos);
    // Lon FIRST, then Lat, Alt, Roll, Pitch, Yaw
    CHECK(acmi.find("T=-122.4|37.5|9000|5|2|90,Type=Air+FixedWing,Color=Blue,Name=f15c,CallSign=blue-eagle-1") != std::string::npos);
    CHECK(acmi.find("Type=Air+FixedWing,Color=Red,Name=su27,CallSign=red-flanker-1") != std::string::npos);
    CHECK(acmi.find("Type=Weapon+Missile,Color=Blue,Name=aim-120d,CallSign=aim-120d-1") != std::string::npos);
    // Object lifecycle removals at frame 110 (t = 55.0s)
    CHECK(acmi.find("#55.000\n") != std::string::npos);
    CHECK(acmi.find("\n-20000012F\n") != std::string::npos); // gen 2 << 32 | 303 (0x12F)
    CHECK(acmi.find("\n-1000000CA\n") != std::string::npos); // gen 1 << 32 | 202 (0xCA)
    // Engagement events (strictly Tacview ACMI 2.2 standard types: Message, Destroyed)
    CHECK(acmi.find("0,Event=Message|1000000CA|20000012F|Hit by aim-120d (14 frags)\n") != std::string::npos);
    CHECK(acmi.find("0,Event=Destroyed|1000000CA|Crew lost: cockpit\n") != std::string::npos);

    // Crash-resilient FSZ1 recovery: strip the EOF seek index footer and verify IndexedRecordingReader recovers all chunks!
    {
        const auto truncPath = dir / "flight_truncated.fsz";
        std::filesystem::copy_file(zPath, truncPath, std::filesystem::copy_options::overwrite_existing, ec);
        REQUIRE(!ec);
        const auto fullSz = std::filesystem::file_size(truncPath);
        REQUIRE(fullSz > 64u);
        // Lop off the last 40 bytes (destroying the FSZI footer & index table) while leaving all 'Z' chunks intact.
        std::filesystem::resize_file(truncPath, fullSz - 40u);

        ipc::IndexedRecordingReader recovered;
        std::string recErr;
        REQUIRE(recovered.open(truncPath, &recErr));
        CHECK(recovered.chunkCount() >= 7u);
        CHECK(recovered.frameCount() == 220u);
        ipc::Recording::Frame rf;
        REQUIRE(recovered.readFrameAt(30.0, rf, nullptr, &recErr));
        CHECK(rf.simTime == Catch::Approx(30.0));
        recovered.close();
    }

    // Tacview ACMI 2.2 aircraft carrier classification + automatic ISO-8601 ReferenceTime from EnvironmentState::epochUtcSeconds
    {
        const auto carrierRecPath = dir / "carrier_epoch.fsz";
        const auto carrierAcmiPath = dir / "carrier_epoch.txt.acmi";
        ipc::RecordWriter cw;
        REQUIRE(cw.openCompressed(carrierRecPath, hdr, 16u));
        sim::EnvironmentState envEpoch{};
        envEpoch.epochUtcSeconds = 1782043200.0; // 2026-06-21T12:00:00Z
        cw.writeEnvironment(envEpoch);
        const auto cvnRow = makeVehicle(505, 1, 1, "uss-ford-cvn78", "surface:cvn78");
        cw.writeVehicle(0, cvnRow);
        std::vector<std::pair<std::uint32_t, ipc::VehicleSample>> cs;
        cs.emplace_back(0u, makeSample(0.0, 22.0, 121.0, 0.0, 0.0, 0.0, 45.0, 0.04));
        cw.writeSnapshot(0.0, cs);
        REQUIRE(cw.finishV1());

        ipc::TacviewAcmiExportOptions autoOpt; // empty referenceTimeUtc -> must derive from epochUtcSeconds!
        ipc::TacviewAcmiExportStats cStats{};
        REQUIRE(ipc::exportRecordingFileToTacviewAcmi(carrierRecPath, carrierAcmiPath, autoOpt, &cStats, &err));
        const std::string cAcmi = readTextFile(carrierAcmiPath);
        CHECK(cAcmi.find("0,ReferenceTime=2026-06-21T12:00:00Z\n") != std::string::npos);
        CHECK(cAcmi.find("Type=Sea+Watercraft+AircraftCarrier,Color=Blue") != std::string::npos);
    }

    std::filesystem::remove_all(dir, ec);
}
