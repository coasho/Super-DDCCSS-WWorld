// Phase 3 verification: LiveDebriefTracker CPA & Bookmark capture, ViewerPrefs TelemetryCurves persistence,
// product glyph seed completeness, and PacedDatabasePager budgets & lifecycle safety.

#include "visualization/ui/DebriefTimeline.h"
#include "visualization/ui/RightDockLayout.h"
#include "visualization/ui/ScenarioHubGui.h"
#include "visualization/ui/ViewerPrefs.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "visualization/render/PacedDatabasePager.h"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

using namespace fsim;

namespace {

bool containsAllUtf8Codepoints(std::string_view haystack, std::string_view needles) {
    std::size_t i = 0;
    while (i < needles.size()) {
        const unsigned char b = static_cast<unsigned char>(needles[i]);
        std::size_t len = 1;
        if ((b & 0xE0u) == 0xC0u) len = 2;
        else if ((b & 0xF0u) == 0xE0u) len = 3;
        else if ((b & 0xF8u) == 0xF0u) len = 4;
        if (i + len > needles.size()) break;
        const std::string_view cp = needles.substr(i, len);
        if (b >= 0x80u && haystack.find(cp) == std::string_view::npos) {
            return false;
        }
        i += len;
    }
    return true;
}

} // namespace

TEST_CASE("LiveDebriefTracker captures real launches, CPA near-misses, crashes, and manual bookmarks", "[phase3][debrief]") {
    ui::LiveDebriefTracker tracker;

    sim::VehicleState ftr{};
    ftr.positionEcef[0] = 6378137.0;
    sim::VehicleState msl{};
    msl.positionEcef[0] = 6378137.0 + 300.0;

    std::vector<sim::VehicleState> states{ftr, msl};
    std::vector<unsigned char> alive{1u, 0u};
    std::vector<std::string> names{"blue-1", "red-pl15-1"};
    std::vector<std::string> types{"jsbsim:f16c", "jsbsim:pl15"};

    tracker.observeLiveFrame(1.0, states, alive, names, types, nullptr, nullptr, nullptr);
    CHECK(tracker.events().empty());

    // Missile spawns -> Launch event
    alive[1] = 1u;
    tracker.observeLiveFrame(2.0, states, alive, names, types, nullptr, nullptr, nullptr);
    REQUIRE(tracker.events().size() == 1u);
    CHECK(tracker.events().back().kind == ui::DebriefEventKind::Launch);

    // Missile closes to 35 m CPA then expires -> CpaMiss event!
    states[1].positionEcef[0] = 6378137.0 + 35.0;
    tracker.observeLiveFrame(3.0, states, alive, names, types, nullptr, nullptr, nullptr);
    alive[1] = 0u;
    tracker.observeLiveFrame(3.5, states, alive, names, types, nullptr, nullptr, nullptr);
    REQUIRE(tracker.events().size() == 2u);
    CHECK(tracker.events().back().kind == ui::DebriefEventKind::CpaMiss);

    // Analyst drops manual bookmark -> UserBookmark event!
    tracker.addUserBookmark(4.0, 0u, "blue-1");
    REQUIRE(tracker.events().size() == 3u);
    CHECK(tracker.events().back().kind == ui::DebriefEventKind::UserBookmark);
}

TEST_CASE("ViewerPrefs persists RightWidgetId::TelemetryCurves cleanly", "[phase3][prefs]") {
    const auto tmpPath = std::filesystem::temp_directory_path() / "fsim_phase3_prefs_test.json";
    std::error_code ec;
    std::filesystem::remove(tmpPath, ec);

    ui::ViewerPrefs saved{};
    saved.rightDockLayout = ui::defaultRightDockLayout();
    bool hasCurvesInDefault = false;
    for (const auto& tab : saved.rightDockLayout.tabs) {
        if (tab.hasWidget(ui::RightWidgetId::TelemetryCurves)) hasCurvesInDefault = true;
    }
    CHECK(hasCurvesInDefault);

    REQUIRE(ui::saveViewerPrefs(tmpPath, saved));
    ui::ViewerPrefs loaded{};
    REQUIRE(ui::loadViewerPrefs(tmpPath, loaded));
    CHECK(loaded.rightDockLayout == saved.rightDockLayout);

    std::filesystem::remove(tmpPath, ec);
}

TEST_CASE("Product glyph seed includes every Phase 2 & Phase 3 Simplified Chinese UI character", "[phase3][glyphs]") {
    const std::string_view seed = ui::ScenarioHubGui::productGlyphSeedText();
    CHECK(containsAllUtf8Codepoints(seed, "遥测曲线分析书签脱靶掠过交会几何接近信号能源"));
    CHECK(containsAllUtf8Codepoints(seed, "野鼬鼠防空压制阵地咆哮者反辐射静默冷发射"));
    CHECK(containsAllUtf8Codepoints(seed, "一键导出标准复盘文件到录像同目录失败"));
    CHECK(containsAllUtf8Codepoints(seed, "失能黑灰红视脑供血抗荷倍缩"));
}

TEST_CASE("LiveDebriefTracker handles rising-edge G-LOC events and self-launcher CPA rejection", "[phase3][debrief][gloc]") {
    // Rising-edge LiveDebriefTracker G-LOC check: a 14 s continuous G-LOC episode must emit EXACTLY 1 event (zero duplicate spam!)
    ui::LiveDebriefTracker tracker;
    std::vector<sim::VehicleState> states(1);
    std::vector<unsigned char> alive(1, 1u);
    std::vector<std::string> names = {"blue-viper-1"};
    std::vector<std::string> types = {"jsbsim:f16c"};
    for (int step = 0; step < 30; ++step) {
        const double t = static_cast<double>(step) * 0.5;
        ipc::AvionicsShowcaseFrameV1 av{};
        av.simTime = t;
        ipc::AvionicsComponentStateWireV1 cw{};
        cw.slot = 0;
        cw.flags = ipc::kAvCompCrew | ((t >= 1.0 && t <= 14.0) ? ipc::kAvCompPilotGloc : 0u);
        av.components.push_back(cw);
        tracker.observeLiveFrame(t, states, alive, names, types, nullptr, nullptr, &av);
    }
    int glocEvents = 0;
    for (const auto& ev : tracker.events()) {
        if (ev.label.find("G-LOC") != std::string::npos) ++glocEvents;
    }
    CHECK(glocEvents == 1);

    // Self-launcher CPA rejection: a missile spawning 4 m from its own carrier aircraft must NOT log a fake
    // self-CPA against the launcher, while a real 35 m near-miss against a distant target MUST be logged!
    {
        ui::LiveDebriefTracker cpaTracker;
        std::vector<sim::VehicleState> st(3);
        st[0].positionEcef[0] = 6378137.0; // launcher
        st[1].positionEcef[0] = 6378137.0;
        st[1].positionEcef[1] = 2000.0;    // enemy 2 km away
        std::vector<unsigned char> alv = {1u, 1u, 0u};
        std::vector<std::string> nms = {"blue-viper-1", "red-flanker-1", "blue-viper-1-aim120d-3"};
        std::vector<std::string> tps = {"jsbsim:f16c", "jsbsim:su35s", "jsbsim:aim120d"};

        // t=0: airborne pre-launch
        cpaTracker.observeLiveFrame(0.0, st, alv, nms, tps, nullptr, nullptr, nullptr);
        // t=0.1: missile spawns 4.0 m from launcher (must NOT latch self-CPA!)
        alv[2] = 1u;
        st[2].positionEcef[0] = 6378137.0;
        st[2].positionEcef[1] = 4.0;
        cpaTracker.observeLiveFrame(0.1, st, alv, nms, tps, nullptr, nullptr, nullptr);
        // t=2.0: missile passes 35.0 m from enemy
        st[2].positionEcef[1] = 2035.0;
        cpaTracker.observeLiveFrame(2.0, st, alv, nms, tps, nullptr, nullptr, nullptr);
        // t=2.5: missile detonates / removed
        alv[2] = 0u;
        cpaTracker.observeLiveFrame(2.5, st, alv, nms, tps, nullptr, nullptr, nullptr);

        int cpaCount = 0;
        bool hitEnemy = false;
        bool hitSelf = false;
        for (const auto& ev : cpaTracker.events()) {
            if (ev.kind == ui::DebriefEventKind::CpaMiss) {
                ++cpaCount;
                if (ev.label.find("red-flanker-1") != std::string::npos) hitEnemy = true;
                if (ev.label.find("blue-viper-1 (CPA") != std::string::npos) hitSelf = true;
            }
        }
        CHECK(cpaCount == 1);
        CHECK(hitEnemy);
        CHECK_FALSE(hitSelf);
    }
}

TEST_CASE("PacedDatabasePager enforces per-frame tile merge/byte/eviction budgets and drops stale LODs", "[phase3][pager]") {
    using namespace fsim::render;
    TilePacingBudget budget{};
    budget.maxMergesPerFrame = 2u;
    budget.maxUploadBytesPerFrame = 2500u * 1024u; // 2.5 MiB
    budget.staleGraceFrames = 4u;
    budget.maxEvictionsPerFrame = 8u;

    std::vector<TileMergeCandidate> candidates = {
        {0, 1.0, 90, 1200u * 1024u}, // stale (90 + 4 < 100)
        {1, 2.0, 98, 1200u * 1024u}, // active, medium priority
        {2, 9.0, 99, 1200u * 1024u}, // active, highest priority
        {3, 5.0, 99, 1200u * 1024u}, // active, second highest priority
        {4, 3.0, 99, 1200u * 1024u}, // active, exceeds maxMergesPerFrame
    };

    const auto d = selectTileMergeBatch(candidates, 100u, budget);
    REQUIRE(d.stale.size() == 1u);
    CHECK(d.stale[0] == 0u);
    REQUIRE(d.accepted.size() == 2u);
    CHECK(d.accepted[0] == 2u); // priority 9.0 first
    CHECK(d.accepted[1] == 3u); // priority 5.0 second (total 2.4 MiB <= 2.5 MiB)
    REQUIRE(d.deferred.size() == 2u);

    // Byte-budget cap: second tile pushes over 2.5 MiB -> only 1 merged this frame, second deferred
    std::vector<TileMergeCandidate> heavy = {
        {0, 8.0, 100, 2000u * 1024u},
        {1, 6.0, 100, 2000u * 1024u},
    };
    const auto dHeavy = selectTileMergeBatch(heavy, 100u, budget);
    REQUIRE(dHeavy.accepted.size() == 1u);
    CHECK(dHeavy.accepted[0] == 0u);
    REQUIRE(dHeavy.deferred.size() == 1u);
    CHECK(dHeavy.deferred[0] == 1u);

    // Smoothed eviction cap prevents single-frame GPU deletion spikes
    CHECK(computePagedEvictionCount(340u, 2u, 320u, 100u, budget) == 8u);
    CHECK(computePagedEvictionCount(420u, 2u, 320u, 100u, budget) == 24u); // accelerated drain under heavy backlog
    CHECK(computePagedEvictionCount(300u, 2u, 320u, 50u, budget) == 0u);

    // Multi-threaded lifecycle safety: start(2) + immediate destructor teardown must join cleanly
    // BEFORE derived readyMutex_/readyCv_/readyQueue_ are destroyed (zero UAF and zero shutdown deadlock!).
    {
        auto pager = PacedDatabasePager::create(budget);
        REQUIRE(pager);
        pager->start(2u);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        CHECK(pager->pendingReadyCount() == 0u);
    }
}
