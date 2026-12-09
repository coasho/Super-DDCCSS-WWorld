#include "foundation/transport/WeaponDiagnosticsV1.h"
#include "foundation/transport/WeaponDiagnosticCaptureBindingV1.h"
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <atomic>
#include <thread>

namespace {
using namespace fsim::ipc;
std::string uniqueName(){return "weapon-diag-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());}
std::unique_ptr<WeaponDiagnosticFrameV1> frame(std::uint64_t sequence=1){
    auto p=std::make_unique<WeaponDiagnosticFrameV1>();p->worldFrame=sequence;p->simTimeS=static_cast<double>(sequence)*.01;
    p->publisherPid=fsim::platform::currentProcessId();p->publisherIncarnation=7;
    p->entity=42;p->generation=9;p->selectionStatus=WeaponDiagnosticStatusV1::Available;
    weaponDiagnosticTextV1(p->store,"test-native");weaponDiagnosticTextV1(p->name,"actual weapon");
    p->rosterCount=p->totalWeaponCount=1;p->roster[0].entity=42;p->roster[0].generation=9;
    weaponDiagnosticTextV1(p->roster[0].name,"actual weapon");weaponDiagnosticTextV1(p->roster[0].store,"test-native");
    auto& t=p->thermal;t.stamp.status=WeaponDiagnosticStatusV1::Available;t.stamp.sourceFrame=sequence;
    t.stamp.sampleTimeS=t.stamp.processingTimeS=t.stamp.deliveredTimeS=p->simTimeS;t.stamp.validUntilS=p->simTimeS+.1;
    t.width=t.height=2;t.horizontalHalfAngleRad=t.verticalHalfAngleRad=.1;
    t.exposureS=.001;t.fullWellElectrons=1e6;t.adcBits=14;
    t.measuredElectrons[0]=.25f;t.measuredElectrons[1]=.5f;t.segmentation[1]=3;
    t.flags=WeaponDiagnosticCentroidV1|WeaponDiagnosticSegmentationV1;t.selectedBlob=3;t.centroidColumn=1;t.centroidRow=0;
    return p;
}
}

TEST_CASE("Weapon diagnostics retain actual pixel labels stamps and selected generations", "[weapon-diagnostics][ipc]"){
    const auto name=uniqueName();WeaponDiagnosticsV1 publisher,reader,foreign;
    const auto pid=fsim::platform::currentProcessId();REQUIRE(publisher.create(name,pid,7));
    REQUIRE(reader.open(name,pid,7));CHECK_FALSE(foreign.open(name,pid,8));
    std::uint64_t request=0;REQUIRE(reader.requestSelection(42,9,1,&request));
    WeaponDiagnosticSelectionV1 selection;REQUIRE(publisher.selection(1,selection));
    CHECK(selection.entity==42);CHECK(selection.generation==9);CHECK(selection.request==request);
    auto input=frame();input->selectionRequest=request;REQUIRE(publisher.publish(*input));
    auto out=std::make_unique<WeaponDiagnosticFrameV1>();REQUIRE(reader.read(1,*out));
    CHECK(out->thermal.measuredElectrons[1]==.5f);CHECK(out->thermal.segmentation[1]==3);
    CHECK(out->generation==9);CHECK(out->selectionRequest==request);CHECK(out->thermal.stamp.sourceFrame==1);
    CHECK_FALSE(reader.read(2,*out));CHECK(out->worldFrame==1);
    CHECK_FALSE(publisher.selection(302,selection));
    CHECK_FALSE(reader.requestSelection(42,0,2));CHECK_FALSE(publisher.requestSelection(42,9,2));
    publisher.close();CHECK_FALSE(reader.readLatest(*out));
}

TEST_CASE("Weapon diagnostics reject oversized malformed and stale frames transactionally", "[weapon-diagnostics][ipc]"){
    WeaponDiagnosticsV1 publisher,reader;const auto name=uniqueName();const auto pid=fsim::platform::currentProcessId();
    REQUIRE(publisher.create(name,pid,7));REQUIRE(reader.open(name,pid,7));auto input=frame();REQUIRE(publisher.publish(*input));
    auto invalid=frame(2);invalid->thermal.width=129;CHECK_FALSE(publisher.publish(*invalid));
    invalid=frame(2);invalid->thermal.measuredElectrons[0]=std::numeric_limits<float>::quiet_NaN();CHECK_FALSE(publisher.publish(*invalid));
    invalid=frame(2);invalid->thermal.stamp.deliveredTimeS=2;CHECK_FALSE(publisher.publish(*invalid));
    invalid=frame(2);invalid->generation=0;CHECK_FALSE(publisher.publish(*invalid));
    invalid=frame(2);invalid->rosterCount=2;invalid->totalWeaponCount=2;invalid->roster[1]=invalid->roster[0];CHECK_FALSE(publisher.publish(*invalid));
    auto out=std::make_unique<WeaponDiagnosticFrameV1>();REQUIRE(reader.readLatest(*out));CHECK(out->worldFrame==1);
    CHECK_FALSE(publisher.publish(*input));CHECK(weaponDiagnosticFreshV1(out->thermal.stamp,.05));
    CHECK_FALSE(weaponDiagnosticFreshV1(out->thermal.stamp,.2));
}

TEST_CASE("Weapon diagnostics reject active publisher replacement and stale incarnations", "[weapon-diagnostics][ipc]"){
    const auto name=uniqueName();const auto pid=fsim::platform::currentProcessId();WeaponDiagnosticsV1 old,reader,replacement;
    REQUIRE(old.create(name,pid,7));REQUIRE(reader.open(name,pid,7));CHECK_FALSE(replacement.create(name,pid,7));
    old.close();REQUIRE(replacement.create(name,pid,8));auto p=frame();p->publisherIncarnation=8;REQUIRE(replacement.publish(*p));
    auto out=std::make_unique<WeaponDiagnosticFrameV1>();CHECK_FALSE(reader.readLatest(*out));
    REQUIRE(reader.open(name,pid,8));REQUIRE(reader.readLatest(*out));CHECK(out->publisherIncarnation==8);
}

TEST_CASE("Weapon diagnostics companion replay preserves native frames and rejects tampering", "[weapon-diagnostics][recording]"){
    const auto path=std::filesystem::temp_directory_path()/(uniqueName()+".wdiag");
    struct Cleanup{std::filesystem::path path;~Cleanup(){std::error_code error;std::filesystem::remove(path,error);}}cleanup{path};
    WeaponDiagnosticsRecorderV1 writer;const auto pid=fsim::platform::currentProcessId();REQUIRE(writer.open(path.string(),pid,7));
    auto p=frame();REQUIRE(writer.append(*p));p=frame(2);p->thermal.measuredElectrons[1]=9;REQUIRE(writer.append(*p));REQUIRE(writer.close());
    WeaponDiagnosticsReplayV1 reader;REQUIRE(reader.open(path.string()));auto out=std::make_unique<WeaponDiagnosticFrameV1>();
    REQUIRE(reader.next(*out)==WeaponDiagnosticsReplayResultV1::Frame);CHECK(out->worldFrame==1);
    REQUIRE(reader.next(*out)==WeaponDiagnosticsReplayResultV1::Frame);CHECK(out->thermal.measuredElectrons[1]==9.f);
    CHECK(reader.next(*out)==WeaponDiagnosticsReplayResultV1::End);REQUIRE(reader.rewind());
    REQUIRE(reader.next(*out)==WeaponDiagnosticsReplayResultV1::Frame);CHECK(out->worldFrame==1);reader.close();
    REQUIRE(reader.open(path.string()));REQUIRE(reader.atTime(.02,*out));CHECK(out->worldFrame==2);
    CHECK_FALSE(reader.atTime(.015,*out));CHECK(out->worldFrame==2);
    REQUIRE(reader.atTime(.01,*out));CHECK(out->worldFrame==1);reader.close();
    std::fstream file(path,std::ios::binary|std::ios::in|std::ios::out);REQUIRE(file.good());file.seekp(80);file.put('X');file.close();
    REQUIRE(reader.open(path.string()));CHECK(reader.next(*out)==WeaponDiagnosticsReplayResultV1::Invalid);
    CHECK(out->worldFrame==1);
}

TEST_CASE("Diagnostic checked completion retains original writer identity and length", "[weapon-diagnostics][recording][weapon-diagnostic-binding]"){
    const auto path=std::filesystem::temp_directory_path()/(uniqueName()+".wdiag");
    struct Cleanup{std::filesystem::path path;~Cleanup(){std::error_code error;std::filesystem::remove(path,error);}}cleanup{path};
    WeaponDiagnosticsRecorderV1 writer;const auto pid=fsim::platform::currentProcessId();REQUIRE(writer.open(path.string(),pid,7));
    REQUIRE(writer.append(*frame()));WeaponDiagnosticCaptureCompletionV1 completed;
    completed.recordingBytes=123;completed.recordingClosedSuccessfully=true;
    REQUIRE(writer.finishCaptureV1(completed));CHECK(completed.diagnosticsClosedSuccessfully);
    CHECK(completed.publisherPid==pid);CHECK(completed.publisherIncarnation==7);
    CHECK(completed.diagnosticsBytes==std::filesystem::file_size(path));CHECK(completed.recordingBytes==123);CHECK(completed.recordingClosedSuccessfully);
    CHECK_FALSE(writer.finishCaptureV1(completed));CHECK(completed.publisherPid==pid);
    WeaponDiagnosticsReplayV1 reader;REQUIRE(reader.open(path.string()));auto out=std::make_unique<WeaponDiagnosticFrameV1>();
    REQUIRE(reader.next(*out)==WeaponDiagnosticsReplayResultV1::Frame);CHECK(out->generation==9);
}

TEST_CASE("Weapon diagnostic atomic payload never admits a torn image under publication", "[weapon-diagnostics][ipc]"){
    WeaponDiagnosticsV1 publisher,reader;const auto name=uniqueName();const auto pid=fsim::platform::currentProcessId();
    REQUIRE(publisher.create(name,pid,7));REQUIRE(reader.open(name,pid,7));auto first=frame();REQUIRE(publisher.publish(*first));
    std::atomic<bool> done{false},failed{false};
    std::thread writer([&]{for(unsigned i=2;i<=48;++i){auto sample=frame(i);sample->thermal.measuredElectrons[0]=static_cast<float>(i);sample->thermal.segmentation[0]=i;if(!publisher.publish(*sample))failed.store(true);}done.store(true);});
    auto out=std::make_unique<WeaponDiagnosticFrameV1>();unsigned observed=0;
    while(!done.load())if(reader.readLatest(*out)&&out->worldFrame>1){++observed;if(out->thermal.measuredElectrons[0]!=static_cast<float>(out->worldFrame)||out->thermal.segmentation[0]!=out->worldFrame)failed.store(true);}
    writer.join();CHECK_FALSE(failed.load());REQUIRE(reader.readLatest(*out));CHECK(out->worldFrame==48);
    CHECK(out->thermal.measuredElectrons[0]==48.f);CHECK(out->thermal.segmentation[0]==48);
    // Scheduling may let the writer finish before the first read; the final
    // exact-frame check is mandatory while concurrent successes are counted.
    INFO("Concurrent complete frames observed: "<<observed);
}

TEST_CASE("Weapon diagnostics preserve original guidance and delivered fusion provenance", "[weapon-diagnostics][ipc]"){
    auto input=frame(100);auto& g=input->guidance;
    g.stamp.status=WeaponDiagnosticStatusV1::Available;g.stamp.sourceFrame=90;g.stamp.sampleTimeS=.8;
    g.stamp.processingTimeS=.85;g.stamp.deliveredTimeS=.9;g.stamp.validUntilS=1.2;g.measurementStamp=g.stamp;
    g.phase=3;g.flags=WeaponDiagnosticGuidanceTrackingV1|WeaponDiagnosticLosV1;g.localTrackId=7;g.trackTimeS=.8;g.losDirectionEcef[0]=1;
    g.rangeM=999999; // No measured-range flag: an unqualified value is not a measurement.
    auto& l=input->link;l.stamp=g.stamp;l.direction=1;l.flags=WeaponDiagnosticInputKnownV1|WeaponDiagnosticInputValidV1|WeaponDiagnosticChannelStatsV1;
    l.fusedEntity=47;l.stateTimeS=.7;l.lastUpdateS=.7;l.inputReceivedS=.9;l.inputValidUntilS=2;l.sourceCount=1;l.delivered=1;l.bytes=64;
    l.sources[0].kind=0;l.sources[0].system=10;l.sources[0].payload=20;l.sources[0].track=99;l.sources[0].sampleTimeS=.6;l.sources[0].receivedTimeS=.7;
    input->propulsion.nativeMotorAgeS=0;input->propulsion.netThrustN=123;
    const auto name=uniqueName();WeaponDiagnosticsV1 publisher,reader;const auto pid=fsim::platform::currentProcessId();
    REQUIRE(publisher.create(name,pid,7));REQUIRE(reader.open(name,pid,7));REQUIRE(publisher.publish(*input));
    auto out=std::make_unique<WeaponDiagnosticFrameV1>();REQUIRE(reader.read(100,*out));
    CHECK(out->guidance.measurementStamp.sampleTimeS==.8);CHECK(out->guidance.measurementStamp.deliveredTimeS==.9);
    CHECK_FALSE(out->guidance.flags&WeaponDiagnosticMeasuredRangeV1);CHECK(out->link.inputReceivedS==.9);
    CHECK(out->link.sources[0].track==99);CHECK(out->link.sources[0].sampleTimeS==.6);CHECK(out->link.delivered==1);
    CHECK_FALSE(out->propulsion.flags&WeaponDiagnosticMotorClockV1);CHECK_FALSE(out->propulsion.flags&WeaponDiagnosticNetAxialForceV1);
    input->worldFrame=101;input->simTimeS=1.01;input->link.sources[0].receivedTimeS=2;CHECK_FALSE(publisher.publish(*input));
    REQUIRE(reader.readLatest(*out));CHECK(out->worldFrame==100);
    input->link.sources[0].receivedTimeS=.7;input->link.inputValidUntilS=.95;CHECK_FALSE(publisher.publish(*input));
    input->link.flags&=~static_cast<std::uint32_t>(WeaponDiagnosticInputValidV1);input->link.fusionState=2;
    REQUIRE(publisher.publish(*input));REQUIRE(reader.readLatest(*out));CHECK(out->link.fusionState==2);CHECK_FALSE(out->link.flags&WeaponDiagnosticInputValidV1);
}

TEST_CASE("Weapon diagnostic recording preserves radio provenance and rejects future seeker epochs", "[weapon-diagnostics][recording]"){
    auto input=frame(100);input->guidance.stamp=input->thermal.stamp;input->guidance.measurementStamp=input->thermal.stamp;
    input->guidance.losDirectionEcef[0]=1;input->guidance.flags=WeaponDiagnosticLosV1;input->guidance.trackTimeS=2;
    CHECK_FALSE(validateWeaponDiagnosticsV1(*input));input->guidance.trackTimeS=.8;
    input->link.sourceCount=65;CHECK_FALSE(validateWeaponDiagnosticsV1(*input));input->link.sourceCount=1;
    input->link.sources[0].track=87;input->link.sources[0].sampleTimeS=.7;input->link.sources[0].receivedTimeS=.8;
    input->link.flags=WeaponDiagnosticChannelStatsV1;input->link.sent=3;input->link.lost=1;
    const auto path=std::filesystem::temp_directory_path()/(uniqueName()+".wdiag");
    struct Cleanup{std::filesystem::path path;~Cleanup(){std::error_code error;std::filesystem::remove(path,error);}}cleanup{path};
    WeaponDiagnosticsRecorderV1 writer;REQUIRE(writer.open(path.string(),input->publisherPid,7));REQUIRE(writer.append(*input));REQUIRE(writer.close());
    WeaponDiagnosticsReplayV1 replay;REQUIRE(replay.open(path.string()));auto out=std::make_unique<WeaponDiagnosticFrameV1>();
    REQUIRE(replay.atTime(1,*out));CHECK(out->link.sources[0].track==87);CHECK(out->link.sources[0].receivedTimeS==.8);CHECK(out->link.sent==3);CHECK(out->link.lost==1);
}

TEST_CASE("Weapon diagnostics v2 compact format deduplicates sensor arrays and compresses losslessly", "[weapon-diagnostics][recording]"){
    const auto path=std::filesystem::temp_directory_path()/(uniqueName()+"-v2-compact.wdiag");
    struct Cleanup{std::filesystem::path path;~Cleanup(){std::error_code error;std::filesystem::remove(path,error);}}cleanup{path};
    const auto pid=fsim::platform::currentProcessId();
    WeaponDiagnosticsRecorderV1 writer;REQUIRE(writer.open(path.string(),pid,7));

    // Simulate 30 ticks (60 Hz) with 3 seeker dwell updates (10 ticks per dwell) carrying large 64x64 thermal + 256x64 RF matrices.
    constexpr std::uint32_t kTw=64,kTh=64,kRr=256,kRc=64;
    constexpr std::size_t kPixels=static_cast<std::size_t>(kTw)*kTh;
    constexpr std::size_t kCells=static_cast<std::size_t>(kRr)*kRc;
    for(std::uint64_t seq=1;seq<=30;++seq){
        const std::uint64_t dwell=(seq-1)/10;
        auto f=frame(seq);
        auto& t=f->thermal;
        t.width=kTw;t.height=kTh;
        t.flags=WeaponDiagnosticCentroidV1|WeaponDiagnosticExpectedPixelsV1|WeaponDiagnosticSegmentationV1;
        for(std::size_t i=0;i<kPixels;++i){
            t.expectedElectrons[i]=100.0f+static_cast<float>((i+dwell)%17);
            t.measuredElectrons[i]=102.5f+static_cast<float>((i+dwell*3)%19);
            t.segmentation[i]=(i==100+dwell)?3u:0u;
        }
        auto& r=f->rf;
        r.stamp=t.stamp;
        r.rows=kRr;r.columns=kRc;
        r.flags=WeaponDiagnosticRangeAxisV1|WeaponDiagnosticDopplerAxisV1|
                WeaponDiagnosticRfThresholdsV1|WeaponDiagnosticRfLocalNoiseV1|WeaponDiagnosticRfTestedCellsV1;
        r.firstRangeM=1000.0;r.rangeBinM=15.0;r.firstClosingMs=-1000.0;r.closingBinMs=25.0;
        for(std::size_t i=0;i<kCells;++i){
            r.powerNoiseRelative[i]=1.0f;
            r.thresholdNoiseRelative[i]=12.0f;
            r.localNoiseRelative[i]=1.0f;
            r.tested[i]=1u;
        }
        r.powerNoiseRelative[40+dwell]=85.5f;
        r.peakCount=1;
        r.peaks[0].row=0;r.peaks[0].column=static_cast<std::uint32_t>(40+dwell);
        r.peaks[0].powerNoiseRelative=85.5f;r.peaks[0].thresholdNoiseRelative=12.0f;
        r.peaks[0].snrLinear=7.125f;r.peaks[0].rangeM=1000.0;r.peaks[0].closingMs=0.0;
        REQUIRE(writer.append(*f));
    }
    REQUIRE(writer.close());

    const auto compressedBytes=std::filesystem::file_size(path);
    const std::uint64_t uncompressedApprox=30ull*(kPixels*12ull+kCells*13ull+4096ull);
    INFO("v2 compact bytes="<<compressedBytes<<" vs raw~="<<uncompressedApprox);
    // 30 frames of ~262 KB raw (~7.9 MB) should compress to well under 1/20th (< 400 KB) losslessly!
    CHECK(compressedBytes*20ull<uncompressedApprox);

    WeaponDiagnosticsReplayV1 replay;REQUIRE(replay.open(path.string()));
    auto out=std::make_unique<WeaponDiagnosticFrameV1>();
    for(std::uint64_t seq=1;seq<=30;++seq){
        const std::uint64_t dwell=(seq-1)/10;
        REQUIRE(replay.next(*out)==WeaponDiagnosticsReplayResultV1::Frame);
        CHECK(out->worldFrame==seq);
        CHECK(out->thermal.width==kTw);CHECK(out->thermal.height==kTh);
        CHECK(out->thermal.expectedElectrons[7]==100.0f+static_cast<float>((7+dwell)%17));
        CHECK(out->thermal.measuredElectrons[11]==102.5f+static_cast<float>((11+dwell*3)%19));
        CHECK(out->thermal.segmentation[100+dwell]==3u);
        CHECK(out->rf.rows==kRr);CHECK(out->rf.columns==kRc);
        CHECK(out->rf.powerNoiseRelative[40+dwell]==85.5f);
        CHECK(out->rf.thresholdNoiseRelative[0]==12.0f);
        CHECK(out->rf.localNoiseRelative[0]==1.0f);
        CHECK(out->rf.tested[kCells-1]==1u);
    }
    CHECK(replay.next(*out)==WeaponDiagnosticsReplayResultV1::End);
    // Verify rewind + atTime seeking across deduped dwell boundaries!
    REQUIRE(replay.rewind());
    REQUIRE(replay.atTime(0.25,*out));CHECK(out->worldFrame==25);CHECK(out->rf.powerNoiseRelative[42]==85.5f);
    REQUIRE(replay.atTime(0.05,*out));CHECK(out->worldFrame==5);CHECK(out->rf.powerNoiseRelative[40]==85.5f);
}
