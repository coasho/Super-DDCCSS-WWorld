// Moving control surfaces (VSG scene graph, no Vulkan): the nodes a model
// names fsim:<channel> turn with each vehicle's own deflections, the way
// JSBSim means them, and the geometry under them stays shared. The engines'
// exhaust hangs under the afterburner nodes, and the airflow effects follow
// the flight state by rules of their own.
#include "visualization/vfx/effects/Airflow.h"
#include "visualization/vfx/effects/WingVapour.h"
#include "visualization/scene/Clouds.h"
#include "visualization/vfx/effects/Exhaust.h"
#include "visualization/vfx/effects/Trails.h"
#include "visualization/scene/Interpolator.h"
#include "visualization/scene/Propellants.h"
#include "visualization/scene/Sky.h"
#include "visualization/scene/TireVisuals.h"
#include "foundation/core/Attitude.h"
#include "foundation/core/Json.h"
#include "foundation/platform/Clock.h"
#include "foundation/transport/Recording.h"
#include "visualization/scene/VehicleVisuals.h"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>

#include <vsgXchange/all.h>

#include <cmath>
#include <cstdlib>
#include <set>
#include <filesystem>
#include <functional>
#include <fstream>
#include <optional>
#include <regex>
#include <vector>

using namespace fsim;
using Joint = world::VehicleVisuals::Joint;

TEST_CASE("sunlight always includes aircraft shadow maps", "[render][visuals][required_effects]") {
    const auto light=world::createSunLight(172,20);
    const auto group=light.cast<vsg::Group>(); REQUIRE(group);
    bool found=false;
    for(const auto& child:group->children) if(const auto sun=child.cast<vsg::DirectionalLight>();sun && sun->name=="sun") {
        REQUIRE(sun->shadowSettings); CHECK(sun->shadowSettings->shadowMapCount>0); found=true;
    }
    CHECK(found);
}

TEST_CASE("all authored AAM physical fins synchronize to native recording snapshots", "[render][visuals][aam_fleet]") {
    using core::Json;
    const std::filesystem::path aircraft=FSIM_TEST_AIRCRAFT_DIR;
    const char* campaign=std::getenv("FSIM_AAM_CHAIN_MANIFEST");
    const auto input=campaign ? std::filesystem::path(campaign) : aircraft.parent_path()/"docs/data/hangar-aam-bindings.json";
    std::ifstream in(input); REQUIRE(in.good());
    const std::string text((std::istreambuf_iterator<char>(in)),{});
    const auto manifest=Json::parse(text,input.string());
    Json::Array results;
    std::set<std::string> covered;
    for(const auto& entry:manifest.child("models").asArray()) {
        const auto model=entry.string("model",""); CAPTURE(model);
        if(campaign && entry.string("run_status","")!="ok") continue;
        world::VehicleVisuals::Settings settings; settings.modelDirs.push_back(aircraft);
        world::VehicleVisuals visuals(1,settings,vsg::Options::create(vsgXchange::all::create()));
        visuals.setModel(0,{},"jsbsim:"+model);
        const auto& pose=visuals.pose(0);
        std::set<std::uint32_t> ids;
        for(const auto& joint:pose.joints) if(joint.kind==Joint::Fin) ids.insert(joint.finId);
        REQUIRE_FALSE(ids.empty());
        std::ifstream xml(aircraft/"stores"/model/(model+".xml")); REQUIRE(xml.good());
        const std::string source((std::istreambuf_iterator<char>(xml)),{});
        std::set<std::uint32_t> authored;
        const std::regex pattern(R"fin(<property value="([0-9]+)">fsim/missile-control/fin-[0-9]+-id</property>)fin");
        for(std::sregex_iterator it(source.begin(),source.end(),pattern),end;it!=end;++it)
            authored.insert(static_cast<std::uint32_t>(std::stoull((*it)[1].str())));
        CHECK(ids==authored);
        std::size_t samples=0,angles=0,unavailable=0,saturated=0,rateViolations=0,limitViolations=0,mismatches=0;
        double peak=0,matrixError=0;
        std::map<std::uint32_t,std::pair<double,double>> previous;
        const auto consume=[&](ms::WeaponControlSnapshotV1 control,const sim::VehicleState& state,double time) {
            control.slot=0; visuals.setWeaponControlsFrame(time,{control});
            visuals.setWeaponControlsTime(time,false); std::vector<sim::VehicleState> states{state}; visuals.update(states);
            ++samples; unavailable+=!control.controllerAvailable;
            std::set<std::uint32_t> measured;
            for(const auto& fin:control.fins) if(control.available && fin.valid) {
                measured.insert(fin.id); peak=std::max(peak,std::abs(fin.actualRad)); ++angles;
                saturated+=std::abs(fin.actualRad)>=.99*std::max(std::abs(fin.minimumRad),std::abs(fin.maximumRad));
                limitViolations+=fin.actualRad<fin.minimumRad-1e-9 || fin.actualRad>fin.maximumRad+1e-9;
                const auto at=previous.find(fin.id);
                if(at!=previous.end() && time>at->second.first)
                    rateViolations+=std::abs(fin.actualRad-at->second.second)>fin.rateRadS*(time-at->second.first)+1e-8;
                previous[fin.id]={time,fin.actualRad};
                for(std::size_t j=0;j<pose.joints.size();++j) if(pose.joints[j].kind==Joint::Fin && pose.joints[j].finId==fin.id) {
                    const auto& joint=pose.joints[j];
                    mismatches+=!std::isfinite(joint.finAngleRad) || std::abs(joint.finAngleRad-fin.actualRad)>1e-12;
                    const auto expected=joint.rest*vsg::rotate(joint.gain*fin.actualRad,vsg::dvec3(1,0,0));
                    for(std::size_t c=0;c<4;++c) for(std::size_t r=0;r<4;++r)
                        matrixError=std::max(matrixError,std::abs(pose.transforms[j]->matrix[c][r]-expected[c][r]));
                }
            }
            CHECK(measured==ids);
        };
        if(campaign) {
            ipc::Recording recording; std::string error;
            REQUIRE(recording.load(entry.string("recording",""),&error));
            std::ifstream ev(entry.string("evidence","")); REQUIRE(ev.good());
            const std::string raw((std::istreambuf_iterator<char>(ev)),{});
            const auto evidence=Json::parse(raw);
            const auto weapon=static_cast<std::uint32_t>(evidence.child("weapons").asArray().front().number("id",0));
            for(const auto& frame:recording.frames()) for(const auto& control:frame.weaponControls) if(control.entity==weapon) {
                const auto sample=std::find_if(frame.samples.begin(),frame.samples.end(),[&](const auto& pair){return pair.first==control.slot;});
                REQUIRE(sample!=frame.samples.end()); CHECK(control.sampleTimeS==frame.simTime);
                consume(control,sample->second.state,frame.simTime);
            }
        } else {
            // Ordinary regression uses declared synthetic angles. A campaign
            // run instead requires actual v8 native recording samples above.
            for(int step=0;step<2;++step) {
                ms::WeaponControlSnapshotV1 control; control.entity=42; control.generation=1;
                control.available=control.controllerAvailable=true; control.sampleTimeS=step+1.;
                for(const auto id:ids) {
                    ms::WeaponFinStateV1 fin; fin.id=id; fin.valid=true;
                    fin.actualRad=fin.demandRad=step ? -.08:.1; fin.minimumRad=-.35;fin.maximumRad=.35;fin.rateRadS=4;
                    control.fins.push_back(fin);
                }
                sim::VehicleState state;state.simTime=step+1.;consume(control,state,state.simTime);
            }
        }
        CHECK(samples>0); CHECK(angles>0); CHECK(mismatches==0); CHECK(matrixError<1e-12);
        CHECK(limitViolations==0); CHECK(rateViolations==0);
        covered.insert(model);
        Json row(Json::Object{}); row.set("model",model).set("scenario",entry.string("scenario","synthetic"));
        row.set("samples",static_cast<double>(samples)).set("fin_angles",static_cast<double>(angles));
        row.set("unique_fin_ids",static_cast<double>(ids.size())).set("peak_actual_rad",peak);
        row.set("controller_unavailable_samples",static_cast<double>(unavailable)).set("saturated_angles",static_cast<double>(saturated));
        row.set("rate_violations",static_cast<double>(rateViolations)).set("limit_violations",static_cast<double>(limitViolations));
        row.set("angle_mismatches",static_cast<double>(mismatches)).set("matrix_error_max",matrixError);
        results.push_back(std::move(row));
    }
    if(campaign) {
        Json report(Json::Object{});report.set("source","actual-v8-recording-through-production-VehicleVisuals");
        report.set("models",Json(std::move(results))).set("distinct_models",static_cast<double>(covered.size()));
        std::ofstream out(input.parent_path()/"fin-render-audit.json");out<<report.dump()<<'\n';CHECK(out.good());
    }
    CHECK(covered.size()==24);
}

TEST_CASE("physical fin nodes require actual telemetry instead of equivalent axis motion", "[render][visuals][weapon_controls]") {
    Joint fin;
    REQUIRE(Joint::parse("fsim:fin:1234:-1", fin));
    sim::VehicleState state;
    state.aileronRad=.2; state.elevatorRad=-.15; state.rudderRad=.1;
    const auto neutral=fin.matrix(state);
    CHECK(std::abs(neutral[1][2])<1e-12);
    CHECK(std::abs(neutral[2][1])<1e-12);
    fin.finAngleRad=.12;
    const auto actual=fin.matrix(state);
    CHECK(std::abs(actual[1][2]-std::sin(-.12))<1e-12);
    fin.finAngleRad=0;
    CHECK(std::abs(fin.matrix(state)[1][2])<1e-12);
    CHECK_FALSE(Joint::parse("fsim:fin:0", fin));
    CHECK_FALSE(Joint::parse("fsim:fin:-1", fin));
    CHECK_FALSE(Joint::parse("fsim:fin:1234:nan", fin));
}

TEST_CASE("physical fin nodes preserve an explicit approximate legacy mixer fallback", "[render][visuals][weapon_controls]") {
    Joint fin;
    REQUIRE(Joint::parse("fsim:fin:1234:-1|elevator:2+rudder:-0.5@-10,15",fin));
    sim::VehicleState state; state.elevatorRad=.2; state.rudderRad=.1;
    constexpr double limit=15*3.14159265358979323846/180;
    CHECK(std::abs(fin.matrix(state)[1][2]-std::sin(limit))<1e-12);
    fin.finAngleRad=.12;
    CHECK(std::abs(fin.matrix(state)[1][2]-std::sin(-.12))<1e-12); // actual overrides the approximate mixer/stops
    fin.finAngleRad=std::numeric_limits<double>::quiet_NaN();
    CHECK(std::abs(fin.matrix(state)[1][2]-std::sin(limit))<1e-12);
    CHECK_FALSE(Joint::parse("fsim:fin:1234:1|",fin));
    CHECK_FALSE(Joint::parse("fsim:fin:1234:1|fin:42:1",fin));
}

TEST_CASE("actual fin presentation uses body render time and never blends reused identities", "[render][visuals][weapon_controls]") {
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(FSIM_TEST_AIRCRAFT_DIR);
    world::VehicleVisuals visuals(1,settings,vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0,{},"jsbsim:aim120c");
    const auto& pose=visuals.pose(0);
    std::size_t first=pose.joints.size();
    for(std::size_t i=0;i<pose.joints.size();++i) if(pose.joints[i].kind==Joint::Fin) { first=i; break; }
    REQUIRE(first<pose.joints.size());
    const auto& joint=pose.joints[first];
    ms::WeaponControlSnapshotV1 sample;
    sample.slot=0; sample.entity=42; sample.generation=8; sample.available=true;
    ms::WeaponFinStateV1 fin; fin.id=joint.finId; fin.valid=true; fin.actualRad=-.1;
    sample.fins.push_back(fin); sample.sampleTimeS=1;
    visuals.setWeaponControls(sample);
    sample.sampleTimeS=3; sample.fins[0].actualRad=.3;
    visuals.setWeaponControls(sample);
    std::vector<sim::VehicleState> states(1); states[0].simTime=2;
    visuals.update(states);
    CHECK(std::abs(pose.joints[first].finAngleRad-.1)<1e-12); // midpoint, also the replay clock case
    states[0].simTime=3; visuals.update(states);
    CHECK(pose.joints[first].finAngleRad==.3); // exact latest when body interpolation is disabled
    sample.entity=43; sample.generation=9; sample.sampleTimeS=4; sample.fins[0].actualRad=-.2;
    visuals.setWeaponControls(sample); states[0].simTime=3.5; visuals.update(states);
    CHECK_FALSE(std::isfinite(pose.joints[first].finAngleRad));
    states[0].simTime=4; visuals.update(states);
    CHECK(pose.joints[first].finAngleRad==-.2);
    visuals.clearWeaponControls(); visuals.update(states);
    CHECK_FALSE(std::isfinite(pose.joints[first].finAngleRad));
    sample.entity=42; sample.generation=8; sample.sampleTimeS=10; sample.fins[0].actualRad=-.1;
    visuals.setWeaponControlsFrame(100,{sample});
    sample.sampleTimeS=12; sample.fins[0].actualRad=.3;
    visuals.setWeaponControlsFrame(102,{sample});
    states[0].simTime=50; // a weapon's model age is neither World time nor the live wall clock
    visuals.setWeaponControlsTime(101); visuals.update(states);
    CHECK(std::abs(pose.joints[first].finAngleRad-.1)<1e-12);
    visuals.setWeaponControlsTime(101,false); visuals.update(states);
    CHECK(pose.joints[first].finAngleRad==.3);
    visuals.setWeaponControlsFrame(103,{}); visuals.setWeaponControlsTime(103); visuals.update(states);
    CHECK_FALSE(std::isfinite(pose.joints[first].finAngleRad));
}

TEST_CASE("generated missile fins share native IDs and retain independent jam poses", "[render][visuals][weapon_controls]") {
    const std::filesystem::path dir=FSIM_TEST_AIRCRAFT_DIR;
    std::ifstream xml(dir/"stores"/"aim120c"/"aim120c.xml"); REQUIRE(xml.is_open());
    const std::string text((std::istreambuf_iterator<char>(xml)),std::istreambuf_iterator<char>());
    const std::regex metadata(R"fin(<property value="([0-9]+)">fsim/missile-control/fin-[0-9]+-id</property>)fin");
    std::set<std::uint32_t> nativeIds;
    for(std::sregex_iterator it(text.begin(),text.end(),metadata),end;it!=end;++it)
        nativeIds.insert(static_cast<std::uint32_t>(std::stoull((*it)[1].str())));
    REQUIRE(nativeIds.size()==4);
    world::VehicleVisuals::Settings settings; settings.modelDirs.push_back(dir);
    world::VehicleVisuals visuals(1,settings,vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0,{},"jsbsim:aim120c");
    const auto& pose=visuals.pose(0);
    std::set<std::uint32_t> visualIds;
    for(const auto& joint:pose.joints) if(joint.kind==Joint::Fin) visualIds.insert(joint.finId);
    REQUIRE(visualIds==nativeIds);
    std::vector<sim::VehicleState> states(1);
    states[0].aileronRad=.2; states[0].elevatorRad=-.15; states[0].rudderRad=.1;
    const auto checkPose=[&](double first,double others) {
        bool firstFin=true;
        for(std::size_t i=0;i<pose.joints.size();++i) if(pose.joints[i].kind==Joint::Fin) {
            const auto& joint=pose.joints[i];
            const double actual=firstFin?first:others; firstFin=false;
            const auto expected=joint.rest*vsg::rotate(joint.gain*actual,1.0,0.0,0.0);
            for(unsigned col=0;col<4;++col) for(unsigned row=0;row<4;++row)
                CHECK(std::abs(pose.transforms[i]->matrix[col][row]-expected[col][row])<1e-10);
        }
    };
    visuals.update(states);
    std::vector<vsg::dmat4> legacy;
    for(std::size_t i=0;i<pose.joints.size();++i) {
        legacy.push_back(pose.transforms[i]->matrix);
        if(pose.joints[i].kind==Joint::Fin) {
            REQUIRE(pose.joints[i].finHasFallback);
            CHECK_FALSE(std::isfinite(pose.joints[i].finAngleRad)); // fallback never claims actual telemetry
        }
    }
    ms::WeaponControlSnapshotV1 sample; sample.slot=0; sample.available=true;
    for(const auto& joint:pose.joints) if(joint.kind==Joint::Fin) {
        ms::WeaponFinStateV1 fin; fin.id=joint.finId; fin.valid=true; fin.actualRad=.07;
        sample.fins.push_back(fin);
    }
    visuals.setWeaponControls(sample); visuals.update(states); checkPose(.07,.07);
    sample.fins.front().failedStuck=true;
    for(std::size_t i=1;i<sample.fins.size();++i) sample.fins[i].actualRad=-.04;
    visuals.setWeaponControls(sample); visuals.update(states); checkPose(.07,-.04);
    visuals.clearWeaponControls(); visuals.update(states);
    for(std::size_t i=0;i<pose.joints.size();++i) if(pose.joints[i].kind==Joint::Fin)
        for(unsigned col=0;col<4;++col) for(unsigned row=0;row<4;++row)
            CHECK(std::abs(pose.transforms[i]->matrix[col][row]-legacy[i][col][row])<1e-10);
}

TEST_CASE("a generation's first fin sample cannot backfill an earlier body render clock", "[render][visuals][weapon_controls][first_sample]") {
    world::VehicleVisuals::Settings settings; settings.modelDirs.push_back(FSIM_TEST_AIRCRAFT_DIR);
    world::VehicleVisuals visuals(1,settings,vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0,{},"jsbsim:aim120c");
    const auto& pose=visuals.pose(0);
    const auto found=std::find_if(pose.joints.begin(),pose.joints.end(),[](const auto& joint) { return joint.kind==Joint::Fin; });
    REQUIRE(found!=pose.joints.end());
    const auto index=static_cast<std::size_t>(found-pose.joints.begin());
    ms::WeaponControlSnapshotV1 sample;
    sample.entity=43; sample.generation=9; sample.slot=0; sample.sampleTimeS=102; sample.available=true;
    ms::WeaponFinStateV1 fin; fin.id=found->finId; fin.valid=true; fin.actualRad=.25;
    sample.fins.push_back(fin);
    visuals.clearWeaponControls(); visuals.setWeaponControlsFrame(102,{sample});
    std::vector<sim::VehicleState> states(1);
    visuals.setWeaponControlsTime(101); visuals.update(states);
    CHECK_FALSE(std::isfinite(pose.joints[index].finAngleRad));
    visuals.setWeaponControlsTime(102); visuals.update(states);
    CHECK(pose.joints[index].finAngleRad==.25);
}

TEST_CASE("a v7 recording drives new physical fin models through authored legacy fallback", "[render][visuals][weapon_controls]") {
    const auto path=std::filesystem::temp_directory_path()/"fsim-fin-legacy-v7.fsrec";
    ipc::RecordingHeader header; header.capacity=1; header.dt=1./120;
    ipc::RecordWriter writer; REQUIRE(writer.open(path,header));
    ipc::VehicleSample sample; sample.state.simTime=12;
    sample.state.aileronRad=.05; sample.state.elevatorRad=.12; sample.state.rudderRad=-.03;
    writer.writeSnapshot(2,{{0,sample}}); writer.close();
    // v8 deliberately retains the exact v7 full base sample stride. This file
    // has no new records; set only the frozen format byte to produce a v7 fixture.
    std::fstream file(path,std::ios::in|std::ios::out|std::ios::binary); REQUIRE(file.is_open());
    file.seekp(5); file.put(char(7)); file.close();
    ipc::Recording recording; REQUIRE(recording.load(path)); REQUIRE(recording.frames().size()==1);
    CHECK(recording.frames()[0].weaponControls.empty());
    world::VehicleVisuals::Settings settings; settings.modelDirs.push_back(FSIM_TEST_AIRCRAFT_DIR);
    world::VehicleVisuals visuals(1,settings,vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0,{},"jsbsim:aim120c");
    std::vector<sim::VehicleState> states{recording.frames()[0].samples[0].second.state};
    visuals.setWeaponControlsFrame(2,{}); visuals.setWeaponControlsTime(2); visuals.update(states);
    bool moved=false;
    const auto& pose=visuals.pose(0);
    for(std::size_t i=0;i<pose.joints.size();++i) if(pose.joints[i].kind==Joint::Fin) {
        REQUIRE(pose.joints[i].finHasFallback);
        CHECK_FALSE(std::isfinite(pose.joints[i].finAngleRad));
        for(unsigned col=0;col<4;++col) for(unsigned row=0;row<4;++row)
            moved=moved || std::abs(pose.transforms[i]->matrix[col][row]-pose.joints[i].rest[col][row])>1e-10;
    }
    CHECK(moved);
    std::error_code error; std::filesystem::remove(path,error);
}

namespace {

/// The matrix from a graph's root down to one transform in it (inclusive).
class MatrixTo : public vsg::Visitor {
public:
    explicit MatrixTo(const vsg::Node* target) : target_(target) {}
    std::optional<vsg::dmat4> found;

    void apply(vsg::Object& o) override {
        if (!found) o.traverse(*this);
    }
    void apply(vsg::Transform& t) override {
        if (found) return;
        const vsg::dmat4 outer = m_;
        m_ = t.transform(m_);
        if (&t == target_) found = m_;
        else t.traverse(*this);
        m_ = outer;
    }

private:
    const vsg::Node* target_;
    vsg::dmat4 m_;
};

vsg::dmat4 matrixTo(const vsg::ref_ptr<vsg::Node>& root, const vsg::Node* target) {
    MatrixTo v(target);
    root->accept(v);
    REQUIRE(v.found);
    return *v.found;
}

vsg::dvec3 point(const vsg::dmat4& m, const vsg::dvec3& p) {
    const vsg::dvec4 r = m * vsg::dvec4(p.x, p.y, p.z, 1.0);
    return vsg::dvec3(r.x, r.y, r.z);
}

} // namespace

TEST_CASE("a weapon bay's cover is the radar's: the viewer draws the doors, not it", "[render][visuals]") {
    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;
    REQUIRE(std::filesystem::exists(dir / "f22a" / "f22a.glb"));
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(dir);
    world::VehicleVisuals visuals(1, settings, vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0, {}, "jsbsim:f22a");
    struct Find : vsg::Visitor {
        int covers = 0, drawnCovers = 0, doors = 0;
        void apply(vsg::Object& o) override { o.traverse(*this); }
        void apply(vsg::MatrixTransform& t) override {
            std::string name;
            if (t.getValue("name", name)) {
                if (name.rfind("fsim:cover:", 0) == 0) ++covers, drawnCovers += t.children.empty() ? 0 : 1;
                if (name.rfind("fsim:bay:", 0) == 0 && !t.children.empty()) ++doors;
            }
            t.traverse(*this);
        }
    } find;
    visuals.node()->accept(find);
    CHECK(find.covers >= 3);
    CHECK(find.drawnCovers == 0);
    CHECK(find.doors >= 4);
}

TEST_CASE("a vehicle that appears is drawn where it is from its first frame", "[render][visuals]") {
    // (a store released mid-replay: its slot empty until then - interpolated from the Earth's centre, its first frame
    // was drawn deep inside the Earth and its smoke trail began there)
    world::Interpolator interpolator(2);
    sim::SnapshotBatch batch;
    batch.states.resize(2);
    const double at[3] = {1000.0, 2000.0, 6356752.0};
    for (int k = 0; k < 6; ++k) {
        batch.simTime = k / 60.0;
        batch.sequence = static_cast<std::uint64_t>(k);
        for (auto& s : batch.states) s.simTime = batch.simTime;
        for (int i = 0; i < 3; ++i) batch.states[0].positionEcef[i] = at[i];
        if (k >= 3) // the second appears
            for (int i = 0; i < 3; ++i) batch.states[1].positionEcef[i] = at[i] + 10.0;
        interpolator.push(batch);
        if (!interpolator.update(1.0 / 60.0, 1.0, false)) continue;
        const auto& s = interpolator.states()[1];
        const double r = std::sqrt(s.positionEcef[0] * s.positionEcef[0] + s.positionEcef[1] * s.positionEcef[1] + s.positionEcef[2] * s.positionEcef[2]);
        INFO("frame " << k << ": " << r << " m from the Earth's centre");
        CHECK((r == 0.0 || std::abs(r - 6.37e6) < 2e4)); // not there yet, or where it is
    }
}

TEST_CASE("a replay's frame is drawn at its time, however long the frames between take", "[render][visuals]") {
    // (screenshots on a replay's clock: on the interpolator's own clock, paced by the window's frames, a slow frame -
    // a screenshot saved - left it extrapolating, then snapping back: a missile drawn ahead of its rail, then behind)
    world::Interpolator interpolator(1);
    sim::SnapshotBatch batch;
    batch.states.resize(1);
    const auto x = [](double t) { return 6378137.0 + 230.0 * t + 50.0 * t * t; }; // accelerating
    int pushed = 0;
    for (const double at : {0.02, 0.04, 0.05, 0.09, 0.1, 0.13}) { // each at its time, between its frames
        // as the viewer feeds a replay: its frames to the one after the time
        const int k = static_cast<int>(at * 60.0);
        for (; pushed <= k + 1; ++pushed) {
            batch.simTime = pushed / 60.0;
            batch.states[0].simTime = batch.simTime;
            batch.states[0].positionEcef[0] = x(batch.simTime);
            interpolator.push(batch);
        }
        REQUIRE(interpolator.updateAt(at));
        const double a = x(k / 60.0), b = x((k + 1) / 60.0);
        const double drawn = interpolator.states()[0].positionEcef[0];
        INFO("at " << at << " s: drawn " << drawn - x(at) << " m from where it was");
        CHECK(std::abs(drawn - (a + (b - a) * (at * 60.0 - k))) < 1e-6);
        CHECK(std::abs(drawn - x(at)) < 0.01); // within the frames' chord of the path
    }
}

TEST_CASE("control surfaces turn with each vehicle's own deflections", "[render][visuals]") {
    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;
    REQUIRE(std::filesystem::exists(dir / "c172" / "c172.glb")); // written by tools/models/hangar

    world::VehicleVisuals::Settings settings; // no default model: the placeholder
    settings.modelDirs.push_back(dir);
    world::VehicleVisuals visuals(2, settings, vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0, {}, "jsbsim:c172");
    visuals.setModel(1, {}, "jsbsim:c172");
    const auto& a = visuals.pose(0);
    const auto& b = visuals.pose(1);

    // flaps, ailerons and elevator both sides, one rudder - and the propeller
    const auto count = [](const auto& joints, Joint::Kind kind) {
        return std::count_if(joints.begin(), joints.end(), [kind](const Joint& j) { return j.kind == kind; });
    };
    REQUIRE(count(a.joints, Joint::Surface) == 7);
    REQUIRE(count(a.joints, Joint::Propeller) == 1);
    REQUIRE(b.joints.size() == a.joints.size());
    REQUIRE(a.normal);
    REQUIRE(a.normal != b.normal);
    // (whether a node holds one of a vehicle's joints: on the path down to it, its own copy too)
    const std::function<bool(const vsg::Node*, const decltype(a.transforms)&)> holds = [&](const vsg::Node* n, const auto& joints) {
        if (std::any_of(joints.begin(), joints.end(), [n](const auto& t) { return t.get() == n; })) return true;
        const auto* g = dynamic_cast<const vsg::Group*>(n);
        return g && std::any_of(g->children.begin(), g->children.end(), [&](const auto& c) { return holds(c.get(), joints); });
    };
    for (std::size_t j = 0; j < a.transforms.size(); ++j) {
        REQUIRE(a.transforms[j] != b.transforms[j]); // each vehicle turns its own
        const auto& ka = a.transforms[j]->children;
        const auto& kb = b.transforms[j]->children;
        REQUIRE(ka.size() == kb.size());
        for (std::size_t k = 0; k < ka.size(); ++k) {
            // a joint nested in it (a wheel in its oleo, a control surface on its breakup section) is the vehicle's
            // own too, and what holds one; everything else, the geometry, is shared
            const auto nested = std::find_if(a.transforms.begin(), a.transforms.end(),
                                             [&](const auto& t) { return t.get() == ka[k].get(); });
            if (nested != a.transforms.end())
                REQUIRE(kb[k].get() == b.transforms[static_cast<std::size_t>(nested - a.transforms.begin())].get());
            else if (holds(ka[k].get(), a.transforms)) {
                REQUIRE(ka[k] != kb[k]);
                REQUIRE(holds(kb[k].get(), b.transforms));
            } else if (a.joints[j].kind == Joint::Wheel) {
                // Detailed wheel joints wrap the shared sculpted tire mesh in a thin per-vehicle StateGroup
                // carrying that vehicle's 64-byte tire deformation UBO; the underlying mesh stays shared.
                const auto* sga = dynamic_cast<const vsg::StateGroup*>(ka[k].get());
                const auto* sgb = dynamic_cast<const vsg::StateGroup*>(kb[k].get());
                if (sga && sgb) {
                    REQUIRE(sga->children.size() == sgb->children.size());
                    for (std::size_t m = 0; m < sga->children.size(); ++m) REQUIRE(sga->children[m] == sgb->children[m]);
                } else {
                    REQUIRE(ka[k] == kb[k]);
                }
            } else REQUIRE(ka[k] == kb[k]);
        }
    }

    // At rest, then vehicle 0 with every channel positive; vehicle 1 stays at rest.
    std::vector<sim::VehicleState> states(2);
    visuals.update(Span<const sim::VehicleState>(states));
    std::vector<vsg::dmat4> rest;
    for (const auto& t : a.transforms) rest.push_back(matrixTo(a.normal, t.get()));
    states[0].aileronRad = states[0].elevatorRad = states[0].rudderRad = states[0].flapsRad = 0.25;
    visuals.update(Span<const sim::VehicleState>(states));

    int left = 0, right = 0;
    for (std::size_t j = 0; j < a.transforms.size(); ++j) {
        const vsg::dmat4 before = rest[j];
        const vsg::dmat4 after = matrixTo(a.normal, a.transforms[j].get());
        if (a.joints[j].kind != Joint::Surface) { // the propeller turns with the clock, not the controls
            REQUIRE(after == before);
            continue;
        }
        // A point on the surface behind the hinge (body axes: x forward, y right,
        // z down): the local direction that points aft at rest, off the hinge axis.
        const vsg::dmat4 inv = vsg::inverse(before);
        vsg::dvec3 aft = point(inv, point(before, vsg::dvec3()) + vsg::dvec3(-1.0, 0.0, 0.0));
        aft.x = 0.0; // local x is the hinge
        const vsg::dvec3 probe = vsg::normalize(aft) * 0.3;
        const vsg::dvec3 moved = point(after, probe) - point(before, probe);
        const bool onLeft = point(before, vsg::dvec3()).y < 0.0;
        CAPTURE(j, a.joints[j].channel, onLeft, moved.x, moved.y, moved.z);
        switch (a.joints[j].channel) {
        case Joint::Elevator:
        case Joint::Flaps: REQUIRE(moved.z > 0.05); break;                  // trailing edge down
        case Joint::Aileron:                                                 // left down, right up
            REQUIRE((onLeft ? moved.z : -moved.z) > 0.05);
            ++(onLeft ? left : right);
            break;
        case Joint::Rudder: REQUIRE(moved.y < -0.05); break;                 // trailing edge left
        case Joint::Speedbrake: REQUIRE(vsg::length(moved) > 0.05); break; // a panel opening (it moves out of the skin)
        }
        // vehicle 1 did not move
        REQUIRE(matrixTo(b.normal, b.transforms[j].get()) == before);
    }
    REQUIRE(left == 1);
    REQUIRE(right == 1);
}

TEST_CASE("a stock aircraft is drawn with the model registered to stand in for it", "[render][visuals]") {
    // models.txt (fsim hangar register): jsbsim:<type> drawn with a design's
    // model, moved so its wheels stand where the stock aircraft's do
    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;
    const auto reg = std::filesystem::temp_directory_path() / "fsim-test-standins";
    std::filesystem::create_directories(reg);
    {
        std::ofstream f(reg / "models.txt");
        f << "# test register\nstocktype c172 0.5 0 -0.25\nbroken line\n";
    }
    world::VehicleVisuals::Settings settings;
    settings.modelDirs = {reg, dir};
    world::VehicleVisuals visuals(2, settings, vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0, {}, "jsbsim:stocktype");
    visuals.setModel(1, {}, "jsbsim:c172");
    const std::string key = visuals.modelOf(0);
    REQUIRE(key.find("c172.glb") != std::string::npos);
    REQUIRE(key.find('|') != std::string::npos);
    REQUIRE(visuals.modelOf(1).find('|') == std::string::npos); // the design itself: as built
    // the model's own root carries the offset (body axes: forward, right, down)
    auto root = visuals.pose(0).normal.cast<vsg::MatrixTransform>();
    REQUIRE(root);
    REQUIRE(std::abs(root->matrix[3][0] - 0.5) < 1e-9);
    REQUIRE(std::abs(root->matrix[3][2] + 0.25) < 1e-9);
    REQUIRE(visuals.pose(0).joints.size() == visuals.pose(1).joints.size());
    std::filesystem::remove_all(reg);
}

TEST_CASE("control surface names parse, and anything else is left alone", "[render][visuals]") {
    Joint j;
    REQUIRE(Joint::parse("fsim:elevator", j));
    REQUIRE(j.channel == Joint::Elevator);
    REQUIRE(j.gain == 1.0);
    REQUIRE(Joint::parse("fsim:aileron:-0.5", j));
    REQUIRE(j.channel == Joint::Aileron);
    REQUIRE(j.gain == -0.5);
    REQUIRE(Joint::parse("fsim:flap", j));
    REQUIRE(j.channel == Joint::Flaps);
    REQUIRE(j.mix.empty());
    // a stabilator that rolls too, a flaperon
    REQUIRE(Joint::parse("fsim:elevator+aileron:-0.25", j));
    REQUIRE(j.channel == Joint::Elevator);
    REQUIRE(j.gain == 1.0);
    REQUIRE(j.mix.size() == 1);
    REQUIRE(j.mix[0].first == Joint::Aileron);
    REQUIRE(j.mix[0].second == -0.25);
    REQUIRE(Joint::parse("fsim:aileron+flaps:-1", j));
    REQUIRE(j.mix.size() == 1);
    sim::VehicleState s;
    s.aileronRad = 0.1;
    s.flapsRad = 0.3;
    j.rest = vsg::dmat4();
    const vsg::dmat4 m = j.matrix(s); // turned by 0.1 - 0.3 about x
    REQUIRE(std::abs(std::atan2(m[1][2], m[1][1]) - (-0.2)) < 1e-12);
    // stops: a canard that travels further than the elevons on its channel,
    // an elevon held at its own when pitch and roll add up
    REQUIRE(Joint::parse("fsim:elevator:-1@-50,20", j));
    REQUIRE(j.gain == -1.0);
    s = sim::VehicleState();
    s.elevatorRad = 0.8; // 46 deg nose down: the canard turns -46, within its -50
    REQUIRE(std::abs(std::atan2(j.matrix(s)[1][2], j.matrix(s)[1][1]) - (-0.8)) < 1e-12);
    REQUIRE(Joint::parse("fsim:elevator+aileron:-1@-25,25", j));
    s.elevatorRad = 0.3;
    s.aileronRad = -0.3; // 0.6 rad asked, held at 25 deg
    REQUIRE(std::abs(std::atan2(j.matrix(s)[1][2], j.matrix(s)[1][1]) - 25.0 * 3.14159265358979323846 / 180.0) < 1e-12);
    REQUIRE(Joint::parse("fsim:elevator", j)); // no stops: turns as far as asked
    s.elevatorRad = 0.9;
    REQUIRE(std::abs(std::atan2(j.matrix(s)[1][2], j.matrix(s)[1][1]) - 0.9) < 1e-12);
    REQUIRE_FALSE(Joint::parse("fsim:canopy", j));
    REQUIRE_FALSE(Joint::parse("fsim:rudder:x", j));
    REQUIRE_FALSE(Joint::parse("fsim:elevator+", j));
    REQUIRE_FALSE(Joint::parse("fsim:elevator+canopy", j));
    // landing gear: a leg that turns 95 deg as the gear goes up (1 -> 0), a
    // door that opens in the first fifth of the way down
    REQUIRE(Joint::parse("fsim:gear:95", j));
    REQUIRE(j.kind == Joint::Gear);
    s = sim::VehicleState();
    s.gearPosition = 1.0;
    REQUIRE(std::abs(std::atan2(j.matrix(s)[1][2], j.matrix(s)[1][1])) < 1e-12);
    s.gearPosition = 0.5;
    REQUIRE(std::abs(std::atan2(j.matrix(s)[1][2], j.matrix(s)[1][1]) - 47.5 * 3.14159265358979323846 / 180.0) < 1e-9);
    REQUIRE(Joint::parse("fsim:gear:-80:0:0.2", j));
    s.gearPosition = 0.1;
    REQUIRE(std::abs(std::atan2(j.matrix(s)[1][2], j.matrix(s)[1][1]) + 40.0 * 3.14159265358979323846 / 180.0) < 1e-9);
    s.gearPosition = 1.0;
    REQUIRE(std::abs(std::atan2(j.matrix(s)[1][2], j.matrix(s)[1][1]) + 80.0 * 3.14159265358979323846 / 180.0) < 1e-9);
    // everything else moves with what the simulation reports, not with a
    // formula of the viewer's: an afterburner plume by the engine's afterburner
    // (hidden when it is out), full length when it is full
    const auto turn = [](const vsg::dmat4& mat) { return std::atan2(mat[1][2], mat[1][1]); };
    constexpr double kRad = 3.14159265358979323846 / 180.0;
    REQUIRE(Joint::parse("fsim:afterburner:1", j));
    REQUIRE(j.kind == Joint::Afterburner);
    REQUIRE(j.engine == 1);
    s = sim::VehicleState();
    s.engineCount = 2;
    s.throttlePosition[1] = 2.0; // the lever alone lights nothing
    REQUIRE(j.matrix(s)[0][0] == 0.0);
    s.afterburner[1] = 1.0;
    REQUIRE(std::abs(j.matrix(s)[0][0] - 1.0) < 1e-12);
    REQUIRE(Joint::parse("fsim:afterburner", j));
    REQUIRE(j.engine == 0);
    // a leading-edge flap as the flight controls move it, held within its stops
    REQUIRE(Joint::parse("fsim:lef@-2,25", j));
    REQUIRE(j.kind == Joint::LeadingEdge);
    s = sim::VehicleState();
    s.alphaRad = 0.5; // not a guess from the angle of attack
    REQUIRE(std::abs(turn(j.matrix(s))) < 1e-12);
    s.leadingEdgeFlapRad = 10.0 * kRad;
    REQUIRE(std::abs(turn(j.matrix(s)) - 10.0 * kRad) < 1e-9);
    s.leadingEdgeFlapRad = 40.0 * kRad;
    REQUIRE(std::abs(turn(j.matrix(s)) - 25.0 * kRad) < 1e-9);
    REQUIRE(Joint::parse("fsim:lef:-1", j));
    REQUIRE(std::abs(turn(j.matrix(s)) + 40.0 * kRad) < 1e-9);
    // a propeller at its engine's rpm: 600 rpm is a quarter turn in 0.025 s;
    // the turn holds while the clock stops, and does not jump when it jumps
    REQUIRE(Joint::parse("fsim:propeller:0", j));
    REQUIRE(j.kind == Joint::Propeller);
    s = sim::VehicleState();
    s.engineCount = 1;
    s.engineRpm[0] = 600.0;
    s.simTime = 1.0;
    REQUIRE(std::abs(turn(j.matrix(s))) < 1e-12);
    s.simTime = 1.025;
    REQUIRE(std::abs(turn(j.matrix(s)) - 0.5 * 3.14159265358979323846) < 1e-9);
    REQUIRE(std::abs(turn(j.matrix(s)) - 0.5 * 3.14159265358979323846) < 1e-9);
    s.simTime = 50.0;
    REQUIRE(std::abs(turn(j.matrix(s)) - 0.5 * 3.14159265358979323846) < 1e-9);
    s.engineRpm[0] = 0.0; // a stopped engine: a stopped propeller
    s.simTime = 50.5;
    REQUIRE(std::abs(turn(j.matrix(s)) - 0.5 * 3.14159265358979323846) < 1e-9);
    // a nozzle petal by the engine's nozzle: shut, half open
    REQUIRE(Joint::parse("fsim:nozzle:1:8", j));
    REQUIRE(j.kind == Joint::Nozzle);
    s = sim::VehicleState();
    s.engineCount = 2;
    s.throttlePosition[1] = 2.0;
    REQUIRE(std::abs(turn(j.matrix(s))) < 1e-12);
    s.nozzlePosition[1] = 0.5;
    REQUIRE(std::abs(turn(j.matrix(s)) - 4.0 * kRad) < 1e-9);
    REQUIRE_FALSE(Joint::parse("fsim:nozzle:0", j));
    REQUIRE_FALSE(Joint::parse("fsim:propeller:0:10", j));
    REQUIRE_FALSE(Joint::parse("fsim:propeller:7", j));
    REQUIRE_FALSE(Joint::parse("fsim:lef:1:2", j));
    REQUIRE_FALSE(Joint::parse("fsim:lef@25,-2", j));
    // a wheel unit's parts: the oleo slides by the strut's compression, the
    // steering turns by its angle, the wheel rolls at its speed
    REQUIRE(Joint::parse("fsim:oleo:2:1.1", j));
    REQUIRE(j.kind == Joint::Oleo);
    REQUIRE(j.wheel == 2);
    s = sim::VehicleState();
    s.wheelCount = 3;
    s.wheelCompressionM[2] = 0.1;
    REQUIRE(std::abs(j.matrix(s)[3][0] - 0.11) < 1e-12);
    s.wheelCount = 2; // no such wheel: at rest
    REQUIRE(j.matrix(s)[3][0] == 0.0);
    REQUIRE(Joint::parse("fsim:steer:0", j));
    REQUIRE(j.kind == Joint::Steer);
    s.wheelSteerRad[0] = 0.3;
    REQUIRE(std::abs(turn(j.matrix(s)) - 0.3) < 1e-12);
    REQUIRE(Joint::parse("fsim:wheel:1:0.25", j));
    REQUIRE(j.kind == Joint::Wheel);
    s.wheelSpeedMs[1] = 0.5 * 3.14159265358979323846; // a turn a second
    s.simTime = 2.0;
    REQUIRE(std::abs(turn(j.matrix(s))) < 1e-12);
    s.simTime = 2.25;
    REQUIRE(std::abs(turn(j.matrix(s)) - 0.5 * 3.14159265358979323846) < 1e-9);
    REQUIRE_FALSE(Joint::parse("fsim:oleo:8", j));
    REQUIRE_FALSE(Joint::parse("fsim:steer:0:1", j));
    REQUIRE_FALSE(Joint::parse("fsim:wheel:0", j));
    REQUIRE_FALSE(Joint::parse("fsim:wheel:0:0", j));
    REQUIRE_FALSE(Joint::parse("fsim:gear", j));
    REQUIRE_FALSE(Joint::parse("fsim:gear:x", j));
    REQUIRE_FALSE(Joint::parse("fsim:gear:90:0.5:0.5", j));
    REQUIRE_FALSE(Joint::parse("fsim:afterburner:9", j));
    REQUIRE_FALSE(Joint::parse("fsim:elevator@20,-50", j));
    REQUIRE_FALSE(Joint::parse("fsim:elevator@-50", j));
    REQUIRE_FALSE(Joint::parse("fsim:elevator@-50,20x", j));
    REQUIRE_FALSE(Joint::parse("elevator", j));
}

TEST_CASE("an engine's exhaust hangs under its afterburner node and follows its engine", "[render][visuals]") {
    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;
    REQUIRE(std::filesystem::exists(dir / "f16c" / "f16c.glb"));
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(dir);
    world::VehicleVisuals visuals(2, settings, vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0, {}, "jsbsim:f16c");
    visuals.setModel(1, {}, "jsbsim:f16c");
    REQUIRE(visuals.exhaust()); // the shaders build (no Vulkan device needed for that)

    const auto& pose = visuals.pose(0);
    std::size_t j = 0;
    while (j < pose.joints.size() && pose.joints[j].kind != Joint::Afterburner) ++j;
    REQUIRE(j < pose.joints.size());
    REQUIRE(pose.flames[j] == 0);
    // sized by the model's own flame: the F100's nozzle, 1.08 m across
    REQUIRE(std::abs(pose.joints[j].radius - 0.538) < 0.03);
    // the node holds a switch between the model's own flame and the exhaust,
    // each vehicle its own
    const auto& node = pose.transforms[j];
    REQUIRE(node->children.size() == 1);
    auto sw = node->children[0].cast<vsg::Switch>();
    REQUIRE(sw);
    REQUIRE(sw == pose.flameSwitches[j]);
    REQUIRE(sw != visuals.pose(1).flameSwitches[j]);
    REQUIRE(sw->children.size() == 2);
    REQUIRE(sw->children[0].mask == vsg::MASK_OFF);

    std::vector<sim::VehicleState> states(2);
    for (auto& s : states) {
        s.engineCount = 1;
        s.engineN2[0] = 0.0; // stopped: nothing to see
    }
    visuals.update(Span<const sim::VehicleState>(states));
    REQUIRE(sw->children[1].mask == vsg::MASK_OFF);
    REQUIRE(node->matrix == pose.joints[j].rest); // never scaled: the exhaust sizes itself
    states[0].engineN2[0] = 60.0; // idle: running - a dim glow in the nozzle, the hot gas behind it
    visuals.update(Span<const sim::VehicleState>(states));
    REQUIRE(sw->children[1].mask != vsg::MASK_OFF);
    REQUIRE(visuals.pose(1).flameSwitches[j]->children[1].mask == vsg::MASK_OFF); // vehicle 1 still stopped
    states[0].engineN2[0] = 100.0; // military power: the nozzle glows deeper, the air shimmers
    visuals.update(Span<const sim::VehicleState>(states));
    REQUIRE(sw->children[1].mask != vsg::MASK_OFF);
    states[0].afterburner[0] = 1.0;
    visuals.update(Span<const sim::VehicleState>(states));
    REQUIRE(sw->children[1].mask != vsg::MASK_OFF);
    REQUIRE(node->matrix == pose.joints[j].rest);

    // switched off: the model's flame, stretched as before
    visuals.setExhaust(false);
    visuals.update(Span<const sim::VehicleState>(states));
    REQUIRE(sw->children[0].mask != vsg::MASK_OFF);
    REQUIRE(sw->children[1].mask == vsg::MASK_OFF);
    Joint stretched = pose.joints[j];
    REQUIRE(node->matrix == stretched.matrix(states[0]));
    visuals.setExhaust(true);
    REQUIRE(sw->children[0].mask == vsg::MASK_OFF);

    // what the airflow effects hang on: the jet aft, pointing aft; the wing's
    // tip from the manifest
    const auto& shape = visuals.shape(0);
    REQUIRE(shape.valid);
    REQUIRE(shape.jets.size() == 1);
    REQUIRE(std::abs(shape.jets[0].exit.x + 6.0) < 0.05);
    REQUIRE(shape.jets[0].direction.x < -0.99);
    REQUIRE(std::abs(shape.jets[0].radius - 0.538) < 0.03);
    REQUIRE(std::abs(shape.tip.y - 4.572) < 1e-6);
    REQUIRE(shape.tip.x < -2.0); // its trailing edge
    REQUIRE(std::any_of(shape.surfaces.begin(), shape.surfaces.end(), [](const auto& s) { return s.kind == "strake"; }));
    REQUIRE(shape.hi.y > 4.5);
}

TEST_CASE("a model's manifest names its lifting surfaces and its jets' kinds", "[render][visuals]") {
    const auto dir = std::filesystem::temp_directory_path() / "fsim-test-manifest";
    std::filesystem::create_directories(dir);
    const auto model = dir / "m.glb";
    {
        std::ofstream f(model.string() + ".manifest");
        f << "forward -y\nup +z\nscale 1.0\n# surfaces\n"
             "wing 2.7 0 0 4.965 -1.136 4.572 0 1.131\n"
             "strake 6.4 0.45 0 4.078 1.554 1.366 0 0.05\n"
             "canard 1 2 3\n" // not sections of four: left out
             "engine 0 6.0 0\nengine 1 0.36 1\nengine 2 abc\n" // (the last malformed: left out)
             "rocket 3 aluminised 0.12 30.0\nrocket 2 sooty 0.1 5\n"; // (an unknown smoke class: left out)
    }
    world::VehicleVisuals::Settings s;
    s.modelPath = model.string();
    REQUIRE(world::VehicleVisuals::applyManifest(s));
    REQUIRE(s.surfaces.size() == 2);
    REQUIRE(s.surfaces[0].kind == "wing");
    REQUIRE(s.surfaces[0].sections.size() == 2);
    REQUIRE(s.surfaces[0].sections[1].y == 4.572);
    REQUIRE(s.surfaces[0].sections[1].w == 1.131);
    REQUIRE(s.surfaces[1].kind == "strake");
    // the jets' kinds: a high-bypass jet without an afterburner, a fighter's augmented one
    REQUIRE(s.engines.size() == 2);
    REQUIRE(s.engines.at(0) == std::pair<double, bool>(6.0, false));
    REQUIRE(s.engines.at(1) == std::pair<double, bool>(0.36, true));
    // a missile's motor: its smoke class, its nozzle's exit and its boost's thrust
    REQUIRE(s.rockets.size() == 1);
    REQUIRE(s.rockets.at(3).smoke == 2);
    REQUIRE(s.rockets.at(3).exitDiameterM == 0.12);
    REQUIRE(s.rockets.at(3).peakThrustN == 30000.0);
    std::filesystem::remove_all(dir);
}

TEST_CASE("the propellant classes are NASA CEA's (tools/propellants/classes.json)", "[render][visuals]") {
    const std::filesystem::path file = std::filesystem::path(FSIM_TEST_AIRCRAFT_DIR).parent_path() / "tools" / "models" / "propellants" / "classes.json";
    REQUIRE(std::filesystem::exists(file));
    std::ifstream in(file);
    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    const auto doc = core::Json::parse(text, file.string());
    for (const auto& [name, index] : {std::pair<const char*, int>{"reduced", 1}, {"aluminised", 2}}) {
        CAPTURE(name);
        const core::Json& c = doc.child("classes").child(name);
        const world::Propellant& p = world::propellant(index);
        CHECK(p.computed);
        const auto near = [](double a, double b) { return std::abs(a - b) <= 1e-9 * std::max(1.0, std::abs(b)); };
        CHECK(near(p.exitK, c.number("exit_k", 0)));
        CHECK(near(p.gamma, c.number("effective_gamma", 0)));
        CHECK(near(p.exitMach, std::round(c.number("exit_mach", 0) * 1000.0) / 1000.0));
        CHECK(near(p.molarMass, c.number("exit_gas_molar_mass", 0)));
        CHECK(near(p.exitPressure, c.number("exit_over_sea_level_pressure", 0)));
        CHECK(near(p.water, c.number("water_after_afterburning", 0)));
        CHECK(near(p.afterburning, c.number("afterburning_heat_j_per_kg", 0)));
        CHECK(near(p.hcl, c.number("hcl", 0)));
        CHECK(near(p.alumina, c.number("alumina", 0)));
        CHECK(near(p.ispS, 0.95 * c.number("isp_exit_pressure_s", 0)));
    }
    CHECK_FALSE(world::propellant(0).computed); // (the minimum-smoke class: an estimate)
}

TEST_CASE("a rocket's plume by its propellant: an aluminised motor's hotter and its core held, a reduced-smoke one's carbon burnt",
          "[render][visuals]") {
    // (launch photographs: an AIM-7's aluminised boost saturated white from its nozzle for 1.6 - 2.3 missile lengths, an
    // AIM-120's reduced-smoke glow brightest at its nozzle - docs/sdk/viewer.md; the jet's numbers that draw them)
    world::Exhaust exhaust(1, vsg::Options::create());
    REQUIRE(exhaust.valid());
    sim::VehicleState s;
    s.engineCount = 1;
    s.altitudeMslM = 6000.0, s.airspeedTrueMs = 340.0, s.thrustN[0] = 25000.0;
    const auto rowsOf = [&](world::Exhaust::Kind kind) {
        REQUIRE(exhaust.set(0, 0, 0.053, 0.053, s, 0, kind));
        std::vector<vsg::vec4> r;
        for (std::uint32_t i = 0; i < world::Exhaust::kRows; ++i) r.push_back(exhaust.rows()->at(i));
        return r;
    };
    world::Exhaust::Kind rocket;
    rocket.rocket = true, rocket.peakThrustN = 25000.0;
    rocket.smoke = world::Exhaust::Kind::Aluminised;
    const auto al = rowsOf(rocket);
    rocket.smoke = world::Exhaust::Kind::Reduced;
    const auto rs = rowsOf(rocket);
    rocket.smoke = world::Exhaust::Kind::Minimum;
    const auto ms = rowsOf(rocket);
    INFO("the expanded jet: aluminised " << al[1].x << " K, reduced " << rs[1].x << " K, minimum " << ms[1].x << " K");
    // its gas: an aluminised motor's hottest, its alumina's heat holding it through the expansion; a double base's coolest
    CHECK(al[1].x > rs[1].x + 300.0f);
    CHECK(rs[1].x > ms[1].x);
    // through the shock train every rocket's core holds its exit's temperature (no dark stretch behind the nozzle);
    // carbon burns in the shear layer, alumina does not
    for (const auto* r : {&al, &rs, &ms}) CHECK((*r)[9].y == 1.0f);
    CHECK(al[9].z == 0.0f);
    CHECK(rs[9].z == 1.0f);
    CHECK(ms[9].z == 1.0f);
    // its particles: alumina's glow densest, its cool alumina left to the smoke trail (white there, not dark here)
    CHECK(al[3].x > 5.0f * rs[3].x);
    CHECK(al[3].y < 0.5f * rs[3].y); // (what survives cooling: the thin air's quench leaves a little)
    // a jet engine is drawn as it was
    sim::VehicleState jet;
    jet.engineCount = 1, jet.altitudeMslM = 6000.0, jet.airspeedTrueMs = 250.0, jet.engineN2[0] = 100.0, jet.afterburner[0] = 1.0;
    REQUIRE(exhaust.set(0, 0, 0.5, 0.5, jet, 0, world::Exhaust::Kind{}));
    CHECK(exhaust.rows()->at(9).y == 0.0f);
    CHECK(exhaust.rows()->at(9).z == 0.0f);
}

TEST_CASE("a missile's motor shows its plume while it makes thrust, from its nozzle's exit", "[render][visuals]") {
    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;
    REQUIRE(std::filesystem::exists(dir / "aim120c" / "aim120c.glb"));
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(dir);
    world::VehicleVisuals visuals(1, settings, vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0, {}, "jsbsim:aim120c");
    REQUIRE(visuals.exhaust());
    const auto& shape = visuals.shape(0);
    REQUIRE(shape.rockets.size() == 1); // hangar's [motor], through the manifest
    REQUIRE(shape.rockets.at(0).smoke == 1); // reduced smoke (the card: HTPB)
    REQUIRE(shape.rockets.at(0).peakThrustN > 0.0);
    const auto& pose = visuals.pose(0);
    std::size_t j = 0;
    while (j < pose.joints.size() && pose.joints[j].kind != Joint::Afterburner) ++j;
    REQUIRE(j < pose.joints.size()); // the motor's node at the nozzle's exit, aft
    REQUIRE(shape.jets.size() == 1);
    REQUIRE(shape.jets[0].direction.x < -0.99);
    const auto& sw = pose.flameSwitches[j];

    std::vector<sim::VehicleState> states(1);
    states[0].engineCount = 1;
    states[0].altitudeMslM = 6000.0, states[0].airspeedTrueMs = 300.0;
    visuals.update(Span<const sim::VehicleState>(states)); // carried, unlit: nothing
    REQUIRE(sw->children[1].mask == vsg::MASK_OFF);
    states[0].engineN2[0] = 100.0; // (a turbine's core speed means nothing to a rocket)
    visuals.update(Span<const sim::VehicleState>(states));
    REQUIRE(sw->children[1].mask == vsg::MASK_OFF);
    states[0].thrustN[0] = shape.rockets.at(0).peakThrustN; // the boost
    visuals.update(Span<const sim::VehicleState>(states));
    REQUIRE(sw->children[1].mask != vsg::MASK_OFF);
    // its plume from its own nozzle: the jet the exhaust works out is the exit's size, not a default
    REQUIRE(visuals.exhaustData());
    const auto rows = visuals.exhaustData()->rows();
    const float exitRadius = 0.5f * static_cast<float>(shape.rockets.at(0).exitDiameterM);
    const float boostRadius = rows->at(0).x, boostReach = rows->at(0).z;
    REQUIRE(boostRadius > exitRadius);        // under-expanded at 6 km: wider than the exit
    REQUIRE(boostRadius < 4.0f * exitRadius); // but its own, not a jet engine's default half metre
    states[0].thrustN[0] = 0.3 * shape.rockets.at(0).peakThrustN; // the sustain: the chamber's pressure down
    visuals.update(Span<const sim::VehicleState>(states));
    REQUIRE(sw->children[1].mask != vsg::MASK_OFF);
    REQUIRE(rows->at(0).x < boostRadius); // less under-expanded: a narrower jet
    REQUIRE(rows->at(0).z <= boostReach);
    states[0].thrustN[0] = 0.0; // burnt out
    visuals.update(Span<const sim::VehicleState>(states));
    REQUIRE(sw->children[1].mask == vsg::MASK_OFF);
}

namespace {
/// An F-16's shape as its manifest gives it (aircraft/f16c/f16c.glb.manifest): its wing and strake, right half.
world::VehicleVisuals::Shape f16Shape() {
    world::VehicleVisuals::Shape shape;
    shape.valid = true;
    shape.lo = vsg::dvec3(-8.6, -4.8, -2.6);
    shape.hi = vsg::dvec3(6.4, 4.8, 1.6);
    shape.tip = vsg::dvec3(-2.267, 4.572, 0.0);
    shape.surfaces.push_back({"wing", {vsg::dvec4(2.7, 0.0, 0.0, 4.965), vsg::dvec4(-1.136, 4.572, 0.0, 1.131)}});
    shape.surfaces.push_back({"strake", {vsg::dvec4(6.4, 0.0, 0.0, 3.7), vsg::dvec4(6.4, 0.45, 0.0, 4.078), vsg::dvec4(4.48, 0.75, 0.0, 2.409),
                                         vsg::dvec4(1.554, 1.366, 0.0, 0.05)}});
    return shape;
}
/// The strongest pressure deficit across a square `half` m either side of a point (body frame), square to the flight.
double strongest(const world::VehicleVisuals::Shape& shape, const world::WingVapour::Flight& flight, const world::WingVapour::Air& air,
                 const vsg::dvec3& at, double half) {
    double most = 0.0;
    for (int i = -8; i <= 8; ++i)
        for (int j = -8; j <= 8; ++j)
            most = std::max(most, world::WingVapour::deficit(shape, flight, air, at + vsg::dvec3(0.0, half * i / 8.0, half * j / 8.0)));
    return most;
}
} // namespace

TEST_CASE("the vapour round an aircraft follows the flight and the air", "[render][visuals]") {
    using world::WingVapour;
    constexpr double deg = 3.14159265358979323846 / 180.0;
    // the air: the standard atmosphere, its vapour condensing only once a parcel is expanded past its dew point
    const auto humid = WingVapour::moistAir(300.0, 0.85, 0.0), dry = WingVapour::moistAir(300.0, 0.3, 0.0);
    REQUIRE(std::abs(WingVapour::moistAir(0.0, 0.5, 0.0).temperatureK - 288.15) < 1e-9);
    REQUIRE(std::abs(WingVapour::moistAir(0.0, 0.5, 0.0).pressurePa - 101325.0) < 1e-6);
    REQUIRE(std::abs(WingVapour::moistAir(11000.0, 0.5, 0.0).temperatureK - 216.65) < 1e-6);
    REQUIRE(WingVapour::liquidWater(1.0, humid) == 0.0);                          // the free air: clear
    REQUIRE(WingVapour::liquidWater(0.85, humid) > 0.0);                          // expanded 15 %: cloud
    REQUIRE(WingVapour::liquidWater(0.85, humid) < WingVapour::liquidWater(0.7, humid)); // more, the deeper
    REQUIRE(WingVapour::saturationDeficit(humid) < WingVapour::saturationDeficit(dry));    // moist air condenses sooner
    REQUIRE(WingVapour::saturationDeficit(humid) < 0.05);
    REQUIRE(WingVapour::defaultHumidity(0.0) == 0.85);                                     // aeronautic's default day

    const auto shape = f16Shape();
    const auto flight = [](double tas, double alphaDeg) {
        WingVapour::Flight f;
        f.airspeedMs = tas;
        f.alphaRad = alphaDeg * deg;
        return f;
    };
    const double needed = WingVapour::saturationDeficit(humid);
    // the tip vortices: just behind the tips, in a hard pull, fast, in humid air - and not in a gentle one
    const vsg::dvec3 tip(-2.6, 4.5, 0.0);
    REQUIRE(strongest(shape, flight(230.0, 12.0), humid, tip, 0.4) > needed);
    REQUIRE(strongest(shape, flight(230.0, 2.0), humid, tip, 0.4) < needed);
    REQUIRE(strongest(shape, flight(230.0, 12.0), humid, tip, 0.4) > strongest(shape, flight(120.0, 12.0), humid, tip, 0.4)); // faster, deeper
    // over the wing: its upper surface's suction in a pull, felt more the nearer Mach 1
    const vsg::dvec3 overWing(0.0, 2.2, -0.15); // (a quarter of the chord back, just over the surface)
    REQUIRE(strongest(shape, flight(250.0, 10.0), humid, overWing, 0.05) > needed);
    REQUIRE(strongest(shape, flight(150.0, 2.0), humid, overWing, 0.05) < needed);
    // the strakes' vortices at a high angle of attack, over the wing's root
    const vsg::dvec3 overStrake(-0.5, 1.4, -0.8);
    REQUIRE(strongest(shape, flight(140.0, 24.0), humid, overStrake, 0.8) > strongest(shape, flight(140.0, 6.0), humid, overStrake, 0.8));
    // the cone: the transonic pocket round the fuselage, just under Mach 1
    const vsg::dvec3 shoulder(-1.5, 0.0, -1.6);
    const double sound = humid.soundMs;
    REQUIRE(strongest(shape, flight(0.98 * sound, 1.0), humid, shoulder, 0.3) > strongest(shape, flight(0.8 * sound, 1.0), humid, shoulder, 0.3));
    // the box round what can fog: a hard pull in humid air has one, cruising in dry air none
    vsg::dvec3 lo, hi;
    REQUIRE(WingVapour::bounds(shape, flight(230.0, 12.0), humid, lo, hi));
    REQUIRE(lo.x < -20.0); // the tips' trails, behind
    REQUIRE(!WingVapour::bounds(shape, flight(200.0, 2.0), dry, lo, hi));
    // contrails (the Schmidt-Appleman criterion, world::cocip): in the standard atmosphere at cruise, not at 7 km,
    // not on a hot day; in a typical day's air (the world's humidity not given) as in air that is given
    const world::Airflow::Air standard;
    REQUIRE(!world::cocip::formation(world::Airflow::airAt(standard, 7000.0)).forms);
    REQUIRE(world::cocip::formation(world::Airflow::airAt(standard, 10500.0)).forms);
    world::Airflow::Air hot;
    hot.seaLevelK = 318.15;
    REQUIRE(!world::cocip::formation(world::Airflow::airAt(hot, 10500.0)).forms);
    world::Airflow::Air humidAir;
    humidAir.humidity = 0.7;
    const auto a = world::Airflow::airAt(humidAir, 10500.0);
    REQUIRE(world::cocip::rhi(a.specificHumidity, a.temperature, a.pressure) > 1.0); // 70 % over water: supersaturated over ice
    const auto i = world::Airflow::airAt(standard, 10500.0); // (a typical day: 60 % over ice, no persistent contrails)
    REQUIRE(std::abs(world::cocip::rhi(i.specificHumidity, i.temperature, i.pressure) - world::Airflow::typicalHumidityOverIce(10500.0)) < 1e-12);
    // the air streaks: faster, stronger
    // the exhaust: dry power from the core's speed, the flame's length from the afterburner
    REQUIRE(world::Exhaust::dryPower(60.0) == 0.0);
    REQUIRE(world::Exhaust::dryPower(100.0) == 1.0);
    REQUIRE(world::Exhaust::running(0.0) == 0.0);  // stopped
    REQUIRE(world::Exhaust::running(60.0) == 1.0); // idle: running
    REQUIRE(world::Exhaust::running(40.0) > 0.0);  // spooling up
    REQUIRE(world::Exhaust::flameLength(0.5, 0.0) == 0.0);
    REQUIRE(world::Exhaust::flameLength(0.5, 0.2) < world::Exhaust::flameLength(0.5, 1.0));
    REQUIRE(std::abs(world::Exhaust::flameLength(0.5, 1.0) - 5.8) < 1e-9); // some six diameters
}

TEST_CASE("the clouds follow the weather: takram's layers on its base, its cover as their coverage, the sun dimmed only under a deck", "[render][visuals]") {
    using world::Clouds;
    Clouds::Weather fair;
    fair.cover = 0.4;
    fair.baseM = 1500.0;
    const auto l = Clouds::layersFor(fair);
    REQUIRE(l[0].altitudeM == 1500.0);                               // takram's lowest layer on the cloud base
    REQUIRE(l[0].heightM == 650.0);
    REQUIRE(l[1].altitudeM - l[0].altitudeM == 250.0);               // their second, as far above it as theirs
    REQUIRE(l[1].heightM == 1200.0);
    REQUIRE(l[2].altitudeM >= 7500.0);                               // the cirrus high above
    REQUIRE(l[2].altitudeM > l[1].altitudeM + l[1].heightM);
    REQUIRE(l[3].heightM == 0.0);                                    // the fourth empty, as theirs
    // the cover as takram's coverage: the measured curve, rising with the cover, none for a clear sky
    REQUIRE(Clouds::coverageForCover(0.0) == 0.0);
    REQUIRE(std::abs(Clouds::coverageForCover(0.187) - 0.3) < 1e-9); // their default coverage covers 19 % of the sky
    REQUIRE(std::abs(Clouds::coverageForCover(0.481) - 0.4) < 1e-9);
    double last = 0.0;
    for (double c = 0.01; c <= 1.0; c += 0.01) {
        REQUIRE(Clouds::coverageForCover(c) > last);
        last = Clouds::coverageForCover(c);
    }
    REQUIRE(last <= 0.65);
    // the sun: a scattered sky takes none of it (its shadows are its own), an overcast most of it below, none above
    Clouds::Weather grey = fair;
    grey.cover = 1.0;
    const auto g = Clouds::layersFor(grey);
    REQUIRE(Clouds::overcast(fair, 500.0) == 0.0);
    REQUIRE(Clouds::overcast(grey, 500.0) > 0.6);
    REQUIRE(Clouds::overcast(grey, 9000.0) == 0.0);
    const double inside = Clouds::overcast(grey, 0.5 * (g[0].altitudeM + g[1].altitudeM + g[1].heightM));
    REQUIRE(inside > 0.0);
    REQUIRE(inside < Clouds::overcast(grey, 500.0));
    REQUIRE(Clouds::overcast(Clouds::Weather{}, 500.0) == 0.0); // a clear sky
}

TEST_CASE("the vapour cone's bounds hold all of it: nothing that fogs is cut off", "[render][visuals]") {
    using world::WingVapour;
    constexpr double deg = 3.14159265358979323846 / 180.0;
    const auto shape = f16Shape();
    for (double humidity : {0.85, 0.95})
        for (double mach : {0.95, 0.97, 0.99, 1.01}) {
            const auto air = WingVapour::moistAir(300.0, humidity, 0.0);
            WingVapour::Flight f;
            f.airspeedMs = mach * air.soundMs;
            f.alphaRad = 1.0 * deg;
            const double needed = WingVapour::saturationDeficit(air);
            vsg::dvec3 lo, hi;
            if (!WingVapour::bounds(shape, f, air, lo, hi)) continue;
            // every point that fogs, along the whole body and behind it, round it: inside the box (else it is cut off)
            int outside = 0;
            double worst = 0.0;
            vsg::dvec3 at;
            for (double x = lo.x - 5.0; x <= hi.x + 5.0; x += 0.25)
                for (double r = 0.5; r <= 60.0; r += 0.25)
                    for (double a : {0.0, 45.0, 90.0, 135.0, 180.0}) {
                        const vsg::dvec3 p(x, r * std::cos(a * deg), r * std::sin(a * deg));
                        const double beyond = std::max({lo.x - p.x, p.x - hi.x, lo.y - p.y, p.y - hi.y, lo.z - p.z, p.z - hi.z});
                        if (beyond > 0.05 && WingVapour::deficit(shape, f, air, p) > needed) {
                            ++outside;
                            if (beyond > worst) { worst = beyond; at = p; }
                        }
                    }
            INFO("humidity " << humidity << ", Mach " << mach << ": " << outside << " points fog outside the box, up to " << worst
                 << " m out, at " << at.x << ", " << at.y << ", " << at.z << " (box " << lo.x << ".." << hi.x << ", " << lo.y << ".."
                 << hi.y << ", " << lo.z << ".." << hi.z << ")");
            REQUIRE(outside == 0); // (what fogs past the bounds is cut off: a circle round the cone)
        }
}

TEST_CASE("a store station's carriage shows once a store has been there, and the store hangs on it until it leaves", "[render][visuals]") {
    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;
    REQUIRE(std::filesystem::exists(dir / "f16c" / "f16c.glb"));
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(dir);
    world::VehicleVisuals visuals(1, settings, vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0, {}, "jsbsim:f16c");
    const auto& shape = visuals.shape(0);
    REQUIRE(shape.stations.size() == 9); // the F-16's nine (its store-station card, through the manifest)
    // its vulnerable components (hangar/vulnerability.py, through the manifest): its engine, its four tanks, its
    // pilot ahead of the CG under the canopy, its controls' actuators - each on its breakup section
    const auto count = [&](const char* kind) {
        return std::count_if(shape.components.begin(), shape.components.end(), [&](const auto& c) { return c.kind == kind; });
    };
    CHECK(count("engine") == 1);
    std::set<std::string> tanks; // (a long wing tank a chain of boxes under its name)
    for (const auto& c : shape.components)
        if (c.kind == "fuel") tanks.insert(c.name);
    CHECK(tanks.size() == 4);
    CHECK(count("crew") == 1);
    CHECK(count("control") >= 6);
    for (const auto& c : shape.components) {
        INFO(c.kind << " " << c.name << " on " << c.section);
        CHECK((c.section == "nose" || c.section == "centre" || c.section == "left-wing" || c.section == "right-wing" || c.section == "tail"));
        if (c.kind == "crew") CHECK(c.at.x > 2.0);           // ahead of the CG
        if (c.kind == "crew") CHECK(c.at.z < 0.0);           // above it
        if (c.name == "left wing") CHECK(c.section == "left-wing");
        if (c.kind == "engine") CHECK(c.shape == "cylinder");
    }
    // its dispensers (hangar/dispensers.py, from its photographs): a pair under its aft fuselage, behind the CG,
    // firing down and outboard
    REQUIRE(shape.dispensers.size() == 2);
    for (const auto& d : shape.dispensers) {
        INFO(d.name << " on " << d.section);
        CHECK(d.at.x < -2.0);                                 // aft of the CG
        CHECK(d.at.z > 0.0);                                  // below it
        CHECK(d.direction.z > 0.8);                           // down
        CHECK(d.direction.y * d.at.y > 0.0);                  // and outboard, its own side
    }
    REQUIRE(shape.stations.at(7).at.y > 2.5);
    REQUIRE(shape.stations.at(7).bay == 0);
    const auto& pose = visuals.pose(0);
    std::vector<std::size_t> stations;
    for (std::size_t j = 0; j < pose.joints.size(); ++j)
        if (pose.joints[j].kind == Joint::Station) stations.push_back(j);
    REQUIRE(stations.size() >= 6); // the wing pylons and the centreline rack (the wingtips' are the airframe's)
    const auto scaledAway = [&](std::size_t j) { return std::abs(pose.transforms[j]->matrix[0][0]) < 1e-3; };
    std::vector<sim::VehicleState> states(1);
    visuals.update(Span<const sim::VehicleState>(states));
    for (std::size_t j : stations) CHECK(scaledAway(j)); // clean: no carriage
    REQUIRE(world::VehicleVisuals::storeType("aim-120c") == "jsbsim:aim120c");
    visuals.setStores(0, {{7, "jsbsim:aim120c"}});
    visuals.update(Span<const sim::VehicleState>(states));
    for (std::size_t j : stations) CHECK(scaledAway(j) == (pose.joints[j].station != 7));
    visuals.setStores(0, {}); // launched: the pylon and its rail stay
    visuals.update(Span<const sim::VehicleState>(states));
    for (std::size_t j : stations) CHECK(scaledAway(j) == (pose.joints[j].station != 7));
}

TEST_CASE("WorldLayout v9 truncated 15-char store IDs resolve unique store meshes on UH-60 ESSS stations", "[render][visuals]") {
    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;
    REQUIRE(std::filesystem::exists(dir / "uh60" / "uh60.glb"));
    REQUIRE(std::filesystem::exists(dir / "uh60tank230gal" / "uh60tank230gal.glb"));
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(dir);
    world::VehicleVisuals visuals(1, settings, vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0, {}, "jsbsim:uh60");
    REQUIRE(visuals.shape(0).stations.size() == 4);
    // MissionStore::store[16] truncates "uh60-tank-230gal" to "uh60-tank-230ga" -> storeType "jsbsim:uh60tank230ga"
    const std::string truncated = world::VehicleVisuals::storeType("uh60-tank-230ga");
    REQUIRE(truncated == "jsbsim:uh60tank230ga");
    visuals.setStores(0, {{1, truncated}, {2, truncated}, {3, truncated}, {4, truncated}});
    // All 4 stations must produce child store transforms in the scene graph (not silently skipped)
    std::size_t attachedTransforms = 0;
    auto countStores = [&](auto& self, const vsg::Node* n) -> void {
        if (!n) return;
        if (const auto* g = dynamic_cast<const vsg::Group*>(n)) {
            for (const auto& c : g->children) self(self, c.get());
        } else if (const auto* sw = dynamic_cast<const vsg::Switch*>(n)) {
            if (sw->children.size() == 1) {
                if (const auto* inner = dynamic_cast<const vsg::Group*>(sw->children[0].node.get())) {
                    if (inner->children.size() == 4) attachedTransforms = inner->children.size();
                }
            }
            for (const auto& c : sw->children) self(self, c.node.get());
        }
    };
    countStores(countStores, visuals.node().get());
    CHECK(attachedTransforms == 4);
}

TEST_CASE("a weapon bay's doors turn as the store management opens them, and its store hangs inside", "[render][visuals]") {
    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;
    REQUIRE(std::filesystem::exists(dir / "f22a" / "f22a.glb"));
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(dir);
    world::VehicleVisuals visuals(1, settings, vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0, {}, "jsbsim:f22a");
    const auto& shape = visuals.shape(0);
    REQUIRE(shape.stations.at(5).bay > 0); // main bay 2 (its manifest's bay)
    REQUIRE(shape.stations.at(1).bay == 0);
    const int main = shape.stations.at(5).bay;
    const auto& pose = visuals.pose(0);
    std::vector<std::size_t> doors, others;
    for (std::size_t j = 0; j < pose.joints.size(); ++j)
        if (pose.joints[j].kind == Joint::BayDoor) (pose.joints[j].bay == main ? doors : others).push_back(j);
    REQUIRE(doors.size() == 2); // the main bay's pair
    REQUIRE(others.size() == 2); // a side bay's door each
    std::vector<sim::VehicleState> states(1);
    const auto rest = [&](std::size_t j) { return pose.transforms[j]->matrix == pose.joints[j].rest; };
    visuals.update(Span<const sim::VehicleState>(states));
    for (std::size_t j : doors) CHECK(rest(j)); // shut
    visuals.setStores(0, {{5, "jsbsim:aim120c"}});
    visuals.setBayDoors(0, {{5, 1.0}, {3, 0.0}});
    visuals.update(Span<const sim::VehicleState>(states));
    for (std::size_t j : doors) CHECK_FALSE(rest(j)); // open
    for (std::size_t j : others) CHECK(rest(j));      // the side bays' stay shut
    // the open door has turned its whole travel, as the node's name gives it
    const auto& d = pose.joints[doors[0]];
    CHECK(d.gearRad > 1.5);
    CHECK(d.opening == 1.0);
    visuals.setBayDoors(0, {{5, 0.0}});
    visuals.update(Span<const sim::VehicleState>(states));
    for (std::size_t j : doors) CHECK(rest(j)); // shut again
}

TEST_CASE("a missile's rollerons spin with the airstream, blurring into discs; a free-rolling tail turns as it flies", "[render][visuals]") {
    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;
    REQUIRE(std::filesystem::exists(dir / "aim9m" / "aim9m.glb"));
    REQUIRE(std::filesystem::exists(dir / "magic2" / "magic2.glb"));
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(dir);
    world::VehicleVisuals visuals(2, settings, vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0, {}, "jsbsim:aim9m");
    visuals.setModel(1, {}, "jsbsim:magic2");
    const auto of = [&](std::size_t slot, Joint::Kind kind) {
        std::vector<std::size_t> out;
        for (std::size_t j = 0; j < visuals.pose(slot).joints.size(); ++j)
            if (visuals.pose(slot).joints[j].kind == kind) out.push_back(j);
        return out;
    };
    const auto wheels = of(0, Joint::Rolleron), discs = of(0, Joint::RolleronDisc), tail = of(1, Joint::FreeRoll);
    REQUIRE(wheels.size() == 4); // one at each tail fin's tip
    REQUIRE(discs.size() == 4);
    REQUIRE(tail.size() == 1);   // the four fins and their ring, one part
    const auto hidden = [&](std::size_t slot, std::size_t j) { return std::abs(visuals.pose(slot).transforms[j]->matrix[0][0]) < 1e-3; };
    std::vector<sim::VehicleState> states(2);
    // carried slowly (taxiing): the wheels turn, seen as wheels
    for (auto& s : states) s.airspeedTrueMs = 1.0, s.simTime = 0.0;
    visuals.update(Span<const sim::VehicleState>(states));
    for (auto& s : states) s.simTime = 0.5;
    visuals.update(Span<const sim::VehicleState>(states));
    for (std::size_t j : wheels) CHECK_FALSE(hidden(0, j));
    for (std::size_t j : discs) CHECK(hidden(0, j));
    CHECK(visuals.pose(0).transforms[wheels[0]]->matrix != visuals.pose(0).joints[wheels[0]].rest); // (turned)
    // flying: too fast to see the notches - the discs instead
    for (auto& s : states) s.airspeedTrueMs = 300.0, s.simTime = 1.0;
    visuals.update(Span<const sim::VehicleState>(states));
    for (std::size_t j : wheels) CHECK(hidden(0, j));
    for (std::size_t j : discs) CHECK_FALSE(hidden(0, j));
    // the tail: 0.002 turns a metre, 300 m/s for a quarter second - 0.15 of a turn
    const double before = visuals.pose(1).joints[tail[0]].phase;
    for (auto& s : states) s.simTime = 1.25;
    visuals.update(Span<const sim::VehicleState>(states));
    const double turned = visuals.pose(1).joints[tail[0]].phase - before;
    CHECK(std::abs(turned - 0.15) < 1e-6);
}

TEST_CASE("an airframe's breakup sections are joints at their breaks, what is mounted on them below them", "[render][visuals]") {
    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;
    REQUIRE(std::filesystem::exists(dir / "f16c" / "f16c.glb"));
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(dir);
    world::VehicleVisuals visuals(1, settings, vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0, {}, "jsbsim:f16c");
    const auto& pose = visuals.pose(0);
    std::vector<std::string> sections;
    for (const auto& j : pose.joints)
        if (j.kind == Joint::Section) sections.push_back(j.section);
    std::sort(sections.begin(), sections.end());
    CHECK(sections == std::vector<std::string>{"centre", "left-wing", "nose", "right-wing", "tail"});
    // whole, every section at rest; the jet's exhaust still where the nozzle is (now below the tail's section)
    std::vector<sim::VehicleState> states(1);
    visuals.update(Span<const sim::VehicleState>(states));
    for (std::size_t j = 0; j < pose.joints.size(); ++j)
        if (pose.joints[j].kind == Joint::Section) CHECK(pose.transforms[j]->matrix == pose.joints[j].rest);
    const auto& shape = visuals.shape(0);
    REQUIRE(shape.jets.size() == 1);
    CHECK(std::abs(shape.jets[0].exit.x + 6.0) < 0.05);
}

TEST_CASE("hiding a detached wing removes its wingtip rail from the parent airframe and keeps it on the severed wing", "[render][visuals][vis-m11b]") {
    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;
    REQUIRE(std::filesystem::exists(dir / "f16c" / "f16c.glb"));
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(dir);
    world::VehicleVisuals visuals(1, settings, vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0, {}, "jsbsim:f16c");

    // Helper: measure drawn triangle vertices in body space, skipping any zero-scaled hidden transforms.
    struct VisibleBounds : public vsg::ConstVisitor {
        vsg::dmat4 matrix;
        vsg::dbox box;
        void apply(const vsg::Object& o) override { o.traverse(*this); }
        void apply(const vsg::Transform& t) override {
            const vsg::dmat4 outer = matrix;
            matrix = t.transform(matrix);
            t.traverse(*this);
            matrix = outer;
        }
        void apply(const vsg::MatrixTransform& t) override {
            const vsg::dvec3 sx(t.matrix[0][0], t.matrix[0][1], t.matrix[0][2]);
            const vsg::dvec3 sy(t.matrix[1][0], t.matrix[1][1], t.matrix[1][2]);
            const vsg::dvec3 sz(t.matrix[2][0], t.matrix[2][1], t.matrix[2][2]);
            if (vsg::length(sx) < 1e-3 || vsg::length(sy) < 1e-3 || vsg::length(sz) < 1e-3) return;
            std::string name;
            if (t.getValue("name", name) && (name.rfind("fsim:afterburner", 0) == 0 || name.rfind("fsim:cover:", 0) == 0)) return;
            apply(static_cast<const vsg::Transform&>(t));
        }
        void apply(const vsg::VertexIndexDraw& d) override {
            if (d.arrays.empty() || !d.arrays[0] || !d.arrays[0]->data || !d.indices || !d.indices->data) return;
            auto verts = d.arrays[0]->data.cast<vsg::vec3Array>();
            if (!verts) return;
            auto scan = [&](const auto& idxArr) {
                for (std::size_t i = 0; i < d.indexCount && d.firstIndex + i < idxArr.size(); ++i) {
                    const std::int64_t vi = static_cast<std::int64_t>(idxArr[d.firstIndex + i]) + d.vertexOffset;
                    if (vi >= 0 && static_cast<std::size_t>(vi) < verts->size()) {
                        const auto& v = verts->at(static_cast<std::size_t>(vi));
                        box.add(matrix * vsg::dvec3(v.x, v.y, v.z));
                    }
                }
            };
            if (auto u16 = d.indices->data.cast<vsg::ushortArray>()) scan(*u16);
            else if (auto u32 = d.indices->data.cast<vsg::uintArray>()) scan(*u32);
        }
    };

    std::vector<sim::VehicleState> states(1);
    visuals.update(Span<const sim::VehicleState>(states));

    VisibleBounds intact;
    visuals.pose(0).normal->accept(intact);
    REQUIRE(intact.box.valid());
    CHECK(intact.box.min.y < -4.65);
    CHECK(intact.box.max.y > 4.65);

    // Detach left wing: parent airframe must leave zero wingtip launcher rail triangles on the left (y < -3.5 m),
    // while retaining the intact right wing + right wingtip rail (y > +4.65 m).
    visuals.hideSection(0, "left wing");
    visuals.update(Span<const sim::VehicleState>(states));
    VisibleBounds afterBreak;
    visuals.pose(0).normal->accept(afterBreak);
    REQUIRE(afterBreak.box.valid());
    CHECK(afterBreak.box.min.y > -3.5);
    CHECK(afterBreak.box.max.y > 4.65);

    // Detached GLB debris section for "left-wing" must carry its wingtip launcher rail cleanly out to full span.
    const auto sections = visuals.sectionVisualsOf(0);
    auto it = std::find_if(sections.begin(), sections.end(), [](const auto& s) { return s.section == "left-wing"; });
    REQUIRE(it != sections.end());
    VisibleBounds detachedWing;
    it->node->accept(detachedWing);
    REQUIRE(detachedWing.box.valid());
    CHECK((it->centroidBodyM.y + detachedWing.box.min.y) < -4.65);
}

TEST_CASE("multi-engine bombers, airlifters, and turboprops leave zero floating nacelles, spoiler recesses, or propellers when wings detach",
          "[render][visuals][vis-m11b]") {
    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;

    struct VisibleBounds : public vsg::ConstVisitor {
        vsg::dmat4 matrix;
        vsg::dbox box;
        void apply(const vsg::Object& o) override { o.traverse(*this); }
        void apply(const vsg::Transform& t) override {
            const vsg::dmat4 outer = matrix;
            matrix = t.transform(matrix);
            t.traverse(*this);
            matrix = outer;
        }
        void apply(const vsg::MatrixTransform& t) override {
            const vsg::dvec3 sx(t.matrix[0][0], t.matrix[0][1], t.matrix[0][2]);
            const vsg::dvec3 sy(t.matrix[1][0], t.matrix[1][1], t.matrix[1][2]);
            const vsg::dvec3 sz(t.matrix[2][0], t.matrix[2][1], t.matrix[2][2]);
            if (vsg::length(sx) < 1e-3 || vsg::length(sy) < 1e-3 || vsg::length(sz) < 1e-3) return;
            std::string name;
            if (t.getValue("name", name) && (name.rfind("fsim:afterburner", 0) == 0 || name.rfind("fsim:cover:", 0) == 0)) return;
            apply(static_cast<const vsg::Transform&>(t));
        }
        void apply(const vsg::VertexIndexDraw& d) override {
            if (d.arrays.empty() || !d.arrays[0] || !d.arrays[0]->data || !d.indices || !d.indices->data) return;
            auto verts = d.arrays[0]->data.cast<vsg::vec3Array>();
            if (!verts) return;
            auto scan = [&](const auto& idxArr) {
                for (std::size_t i = 0; i < d.indexCount && d.firstIndex + i < idxArr.size(); ++i) {
                    const std::int64_t vi = static_cast<std::int64_t>(idxArr[d.firstIndex + i]) + d.vertexOffset;
                    if (vi >= 0 && static_cast<std::size_t>(vi) < verts->size()) {
                        const auto& v = verts->at(static_cast<std::size_t>(vi));
                        box.add(matrix * vsg::dvec3(v.x, v.y, v.z));
                    }
                }
            };
            if (auto u16 = d.indices->data.cast<vsg::ushortArray>()) scan(*u16);
            else if (auto u32 = d.indices->data.cast<vsg::uintArray>()) scan(*u32);
        }
    };

    // 1. B-52H: detaching wings & tail must remove all 8 underwing TF33 pods (+/-11 m, +/-19 m),
    //    48 engine petals, and both wing spoiler recess bars from centre (leaving only fuselage + root <= 7.8 m).
    {
        REQUIRE(std::filesystem::exists(dir / "b52h" / "b52h.glb"));
        world::VehicleVisuals::Settings settings;
        settings.modelDirs.push_back(dir);
        world::VehicleVisuals visuals(1, settings, vsg::Options::create(vsgXchange::all::create()));
        visuals.setModel(0, {}, "jsbsim:b52h");
        std::vector<sim::VehicleState> states(1);
        visuals.hideSection(0, "left wing");
        visuals.hideSection(0, "right wing");
        visuals.hideSection(0, "tail");
        visuals.update(Span<const sim::VehicleState>(states));

        VisibleBounds centreRem;
        visuals.pose(0).normal->accept(centreRem);
        REQUIRE(centreRem.box.valid());
        INFO("b52h centre+nose span: [" << centreRem.box.min.y << ", " << centreRem.box.max.y << "]");
        CHECK(centreRem.box.min.y > -7.8);
        CHECK(centreRem.box.max.y < 7.8);

        // Detached centre section visual must also contain zero floating engine pods or spoiler bars.
        const auto secs = visuals.sectionVisualsOf(0);
        auto cit = std::find_if(secs.begin(), secs.end(), [](const auto& s) { return s.section == "centre"; });
        REQUIRE(cit != secs.end());
        VisibleBounds detCentre;
        cit->node->accept(detCentre);
        REQUIRE(detCentre.box.valid());
        CHECK((cit->centroidBodyM.y + detCentre.box.min.y) > -7.8);
        CHECK((cit->centroidBodyM.y + detCentre.box.max.y) < 7.8);
    }

    // 2. C-130J: detaching wings & tail must remove all 4 wing engine nacelles and all 4 propellers (never floating on nose!).
    {
        REQUIRE(std::filesystem::exists(dir / "c130j" / "c130j.glb"));
        world::VehicleVisuals::Settings settings;
        settings.modelDirs.push_back(dir);
        world::VehicleVisuals visuals(1, settings, vsg::Options::create(vsgXchange::all::create()));
        visuals.setModel(0, {}, "jsbsim:c130j");
        std::vector<sim::VehicleState> states(1);
        visuals.hideSection(0, "left wing");
        visuals.hideSection(0, "right wing");
        visuals.hideSection(0, "tail");
        visuals.update(Span<const sim::VehicleState>(states));

        VisibleBounds fuselageOnly;
        visuals.pose(0).normal->accept(fuselageOnly);
        REQUIRE(fuselageOnly.box.valid());
        INFO("c130j centre+nose span: [" << fuselageOnly.box.min.y << ", " << fuselageOnly.box.max.y << "]");
        CHECK(fuselageOnly.box.min.y > -3.5);
        CHECK(fuselageOnly.box.max.y < 3.5);
    }

    // 3. C-17A: detaching wings & tail must remove all 4 underwing engine nacelles and wing spoiler recesses.
    {
        REQUIRE(std::filesystem::exists(dir / "c17a" / "c17a.glb"));
        world::VehicleVisuals::Settings settings;
        settings.modelDirs.push_back(dir);
        world::VehicleVisuals visuals(1, settings, vsg::Options::create(vsgXchange::all::create()));
        visuals.setModel(0, {}, "jsbsim:c17a");
        std::vector<sim::VehicleState> states(1);
        visuals.hideSection(0, "left wing");
        visuals.hideSection(0, "right wing");
        visuals.hideSection(0, "tail");
        visuals.update(Span<const sim::VehicleState>(states));

        VisibleBounds fuselageOnly;
        visuals.pose(0).normal->accept(fuselageOnly);
        REQUIRE(fuselageOnly.box.valid());
        INFO("c17a centre+nose span: [" << fuselageOnly.box.min.y << ", " << fuselageOnly.box.max.y << "]");
        CHECK(fuselageOnly.box.min.y > -6.0);
        CHECK(fuselageOnly.box.max.y < 6.0);
    }
}

TEST_CASE("low-momentum crash applies visible 3-D plastic deformation per slot without altering shared intact aircraft",
          "[render][visuals][vis-m11b]") {
    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;
    REQUIRE(std::filesystem::exists(dir / "c172" / "c172.glb"));
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(dir);
    world::VehicleVisuals visuals(2, settings, vsg::Options::create(vsgXchange::all::create()));
    visuals.setModel(0, {}, "jsbsim:c172");
    visuals.setModel(1, {}, "jsbsim:c172");

    auto measureMaxZ = [](const vsg::ref_ptr<vsg::Node>& node) {
        struct Walk : public vsg::ConstVisitor {
            vsg::dmat4 m;
            double maxX = -1e9, maxZ = -1e9;
            void apply(const vsg::Object& o) override { o.traverse(*this); }
            void apply(const vsg::Transform& t) override {
                const auto prev = m;
                m = t.transform(m);
                t.traverse(*this);
                m = prev;
            }
            void apply(const vsg::VertexIndexDraw& d) override {
                if (d.arrays.empty() || !d.arrays[0] || !d.arrays[0]->data) return;
                if (auto v = d.arrays[0]->data.cast<vsg::vec3Array>()) {
                    for (const auto& p : *v) {
                        const vsg::dvec3 wp = m * vsg::dvec3(p.x, p.y, p.z);
                        maxX = std::max(maxX, wp.x);
                        maxZ = std::max(maxZ, wp.z);
                    }
                }
            }
        } w;
        if (node) node->accept(w);
        return std::pair<double, double>{w.maxX, w.maxZ};
    };

    std::vector<sim::VehicleState> states(2);
    visuals.update(Span<const sim::VehicleState>(states));
    const auto [pristineNoseX, pristineBellyZ] = measureMaxZ(visuals.pose(0).normal);
    const auto [slot1BeforeX, slot1BeforeZ] = measureMaxZ(visuals.pose(1).normal);

    ipc::VehicleDestructionWireV1 wd{};
    wd.slot = 0;
    wd.vehicleId = 7;
    wd.overallDamage = 0.55f;
    wd.scorchIntensity = 0.0f;
    wd.hullRetired = 0;
    wd.sectionCount = 5;
    for (int k = 0; k < 5; ++k) wd.sectionDamage[k] = 0.55f;
    visuals.setDestructionState(0, wd);
    visuals.update(Span<const sim::VehicleState>(states));

    CHECK(std::abs(visuals.deformationOf(0) - 0.55f) < 1e-5f);
    CHECK(visuals.deformationOf(1) == 0.0f);
    const auto [deformedNoseX, deformedBellyZ] = measureMaxZ(visuals.pose(0).normal);
    const auto [slot1AfterX, slot1AfterZ] = measureMaxZ(visuals.pose(1).normal);
    // Crashed slot 0 nose compresses aft and ventral belly flattens upward, while slot 1 stays untouched.
    CHECK(deformedNoseX < pristineNoseX - 0.15);
    CHECK(deformedBellyZ < pristineBellyZ - 0.05);
    CHECK(std::abs(slot1AfterX - slot1BeforeX) < 1e-6);
    CHECK(std::abs(slot1AfterZ - slot1BeforeZ) < 1e-6);

    // Clearing destruction restores pristine airframe geometry cleanly (replay seek-back safety).
    visuals.setDestructionState(0, ipc::VehicleDestructionWireV1{});
    visuals.update(Span<const sim::VehicleState>(states));
    CHECK(visuals.deformationOf(0) == 0.0f);
    const auto [restoredX, restoredZ] = measureMaxZ(visuals.pose(0).normal);
    CHECK(std::abs(restoredX - pristineNoseX) < 1e-6);
    CHECK(std::abs(restoredZ - pristineBellyZ) < 1e-6);
}

TEST_CASE("a reheat's temperature is its engine's own: from the thrust its ratings say it adds", "[render][visuals][exhaust]") {
    using world::Exhaust;
    // lit, the burner heats the same flow at the same pressure: the thrust goes as the square root of the temperature.
    // The F100-PW-229 (79.2 kN dry, 129.4 kN with reheat, bypass 0.36): its mixed exhaust 886 K dry, 2,187 K lit
    const double dry = (Exhaust::kTurbineExitK + 0.36 * Exhaust::kBypassK) / 1.36;
    const double ratio = 129.4 / 79.2 / (1.0 + Exhaust::kFuelMassShare);
    CHECK(std::abs(Exhaust::reheatTotalK(0.36, 79200.0, 129400.0) - dry * ratio * ratio) < 1e-9);
    CHECK(std::abs(Exhaust::reheatTotalK(0.36, 79200.0, 129400.0) - 2187.0) < 5.0);
    // an engine that adds more burns hotter, up to what kerosene's flame reaches; one that adds little is held at the
    // least a full reheat is rated for (the F119's 116 to 156 kN: its dry exhaust is hotter than the type's)
    CHECK(Exhaust::reheatTotalK(0.59, 74500.0, 122600.0) > Exhaust::reheatTotalK(0.36, 64300.0, 95100.0));
    CHECK(Exhaust::reheatTotalK(0.3, 116000.0, 156000.0) == Exhaust::kLeastReheatK);
    CHECK(Exhaust::reheatTotalK(0.0, 50000.0, 120000.0) == Exhaust::kMostReheatK);
    // ratings that do not say: the preset's
    CHECK(Exhaust::reheatTotalK(0.36, 0.0, 129400.0) == 0.0);
    CHECK(Exhaust::reheatTotalK(0.36, 79200.0, 0.0) == 0.0);
    CHECK(Exhaust::reheatTotalK(6.0, 96200.0, 0.0) == 0.0); // (a tanker's: no reheat)
}

TEST_CASE("a trail is laid from what its engine burns as the simulation says it", "[render][visuals][exhaust]") {
    using world::Airflow;
    // a missile's smoke: the propellant its motor burns - told, that; not told, its thrust over its class's specific impulse
    Airflow::Smoke told{1, 22000.0, 300.0, 0.046, 9.16}, untold{1, 22000.0, 300.0, 0.046, 0.0};
    CHECK(told.massFlow() == 9.16);
    CHECK(std::abs(untold.massFlow() - 22000.0 / (world::propellant(1).ispS * 9.80665)) < 1e-9);
    const world::cocip::Air air{226.0, 26500.0, 2e-5};
    CHECK(Airflow::smokeExtinction(told, air).primary < Airflow::smokeExtinction(untold, air).primary); // (it burns less than the class's impulse says)
    CHECK(std::abs(Airflow::smokeExtinction(told, air).primary / Airflow::smokeExtinction(untold, air).primary - told.massFlow() / untold.massFlow()) < 1e-9);
    // a jet's contrail: its overall efficiency is its thrust's power over its fuel's heat (43 MJ/kg), where its fuel
    // flow is told - an airliner's cruise 0.35, a fighter's dry cruise 0.2, in reheat less (held to 0.1 - 0.5)
    CHECK(std::abs(Airflow::engineEfficiency(50000.0, 240.0, 0.8) - 50000.0 * 240.0 / (0.8 * 43e6)) < 0.01);
    CHECK(Airflow::engineEfficiency(120000.0, 300.0, 9.0) == 0.1);
    CHECK(Airflow::engineEfficiency(50000.0, 240.0, 0.0) == 0.3); // (not told: pycontrails')
}

TEST_CASE("Interpolator uses C1 Hermite on curved turns, integrates angular rates in extrapolation, and wraps Euler angles", "[render][visuals][interpolator]") {
    using core::attitude::bodyToEcefFromQuaternion;
    constexpr double kPi = 3.14159265358979323846;

    // 1. High-G circular turn (R = 735 m, V = 600 m/s -> ~50 G, omega_z = V/R) over a 30 Hz interval.
    const double R = 735.0, V = 600.0, omega = V / R, dt = 1.0 / 30.0;
    const auto stateAt = [&](double t) {
        sim::VehicleState s;
        const double th = omega * t;
        s.simTime = t;
        s.positionEcef[0] = 6378137.0 + R * std::sin(th);
        s.positionEcef[1] = R * (1.0 - std::cos(th));
        s.positionEcef[2] = 0.0;
        // Body +X aligned with tangent (cos th, sin th, 0) -> yaw by +th about +Z.
        s.attitudeEcefToBody[0] = std::cos(0.5 * th);
        s.attitudeEcefToBody[1] = 0.0;
        s.attitudeEcefToBody[2] = 0.0;
        s.attitudeEcefToBody[3] = std::sin(0.5 * th);
        bodyToEcefFromQuaternion(s.attitudeEcefToBody, s.rotationBodyToEcef);
        s.velocityBodyMs[0] = V;
        s.velocityBodyMs[1] = 0.0;
        s.velocityBodyMs[2] = 0.0;
        s.angularRateBodyRadS[0] = 0.0;
        s.angularRateBodyRadS[1] = 0.0;
        s.angularRateBodyRadS[2] = omega;
        s.alphaRad = 0.1 + 0.2 * t;
        s.betaRad = -0.3 + 0.1 * t;
        s.mach = 1.5 + 0.5 * t;
        s.loadFactor = 50.0;
        s.engineCount = 1;
        s.thrustN[0] = 20000.0 * (1.0 - t);
        // Heading crossing +pi -> -pi seam.
        s.eulerRad[2] = std::remainder(kPi - 0.01 + 1.0 * t, 2.0 * kPi);
        return s;
    };

    world::Interpolator interp(1);
    sim::SnapshotBatch b0, b1;
    b0.simTime = 0.0; b0.states.push_back(stateAt(0.0));
    b1.simTime = dt;  b1.states.push_back(stateAt(dt));
    interp.push(b0);
    interp.push(b1);
    REQUIRE(interp.updateAt(0.5 * dt));

    const auto& mid = interp.states()[0];
    const auto exact = stateAt(0.5 * dt);
    const double hermiteErr = std::hypot(mid.positionEcef[0] - exact.positionEcef[0],
                                         mid.positionEcef[1] - exact.positionEcef[1]);
    const double lerpY = 0.5 * (b0.states[0].positionEcef[1] + b1.states[0].positionEcef[1]);
    const double chordErr = std::abs(lerpY - exact.positionEcef[1]);
    CHECK(chordErr > 0.05);     // linear chord cuts the 50 G corner noticeably
    CHECK(hermiteErr < 1e-4);   // C1 Hermite matches the circular arc to sub-millimetre accuracy
    CHECK(std::abs(mid.alphaRad - exact.alphaRad) < 1e-9);
    CHECK(std::abs(mid.betaRad - exact.betaRad) < 1e-9);
    CHECK(std::abs(mid.mach - exact.mach) < 1e-9);
    CHECK(std::abs(mid.thrustN[0] - exact.thrustN[0]) < 1e-6);
    CHECK(std::abs(std::remainder(mid.eulerRad[2] - exact.eulerRad[2], 2.0 * kPi)) < 1e-9);

    // 2. Angular-rate extrapolation on a yawed vehicle pitching up (+q about body Y):
    // body +X starts along ECEF +Y (yaw = +90 deg) and must tilt toward ECEF -Z.
    sim::VehicleState yawed;
    yawed.simTime = 0.0;
    yawed.positionEcef[0] = 6378137.0;
    const double c45 = std::sqrt(0.5);
    yawed.attitudeEcefToBody[0] = c45;
    yawed.attitudeEcefToBody[3] = c45;
    bodyToEcefFromQuaternion(yawed.attitudeEcefToBody, yawed.rotationBodyToEcef);
    yawed.velocityBodyMs[0] = 300.0;
    const double qPitch = 2.0; // rad/s nose-up around body +Y
    yawed.angularRateBodyRadS[1] = qPitch;
    world::Interpolator extInterp(1);
    sim::SnapshotBatch e0, e1;
    e0.simTime = 0.0; e0.states.push_back(yawed);
    e1.simTime = 0.03; e1.states.push_back(yawed); e1.states[0].simTime = 0.03;
    extInterp.push(e0);
    extInterp.push(e1);
    const double extDt = 0.05;
    REQUIRE(extInterp.updateAt(0.03 + extDt));
    const auto& ex = extInterp.states()[0];
    // Body +X column of rotationBodyToEcef: (0, cos(q*dt), -sin(q*dt)).
    CHECK(std::abs(ex.rotationBodyToEcef[0]) < 1e-12);
    CHECK(std::abs(ex.rotationBodyToEcef[3] - std::cos(qPitch * extDt)) < 1e-12);
    CHECK(std::abs(ex.rotationBodyToEcef[6] - (-std::sin(qPitch * extDt))) < 1e-12);
    // Position must curve upward (negative ECEF Z) along the pitch-up arc, not stay flat at z=0.
    CHECK(ex.positionEcef[2] < -0.5);

    // 3. Auto-pace mirror mode absorbs Windows sleep jitter and smoothly catches up without hard snaps.
    world::Interpolator live(1);
    live.setAutoPace(true);
    const double step = 1.0 / 30.0;
    const std::int64_t baseNs = platform::Clock::nanoseconds() - 333'333'333LL;
    // Simulate alternating 18 ms / 48 ms wall arrival jitter around true 33.33 ms uniform simTime.
    std::int64_t wall = baseNs;
    for (int k = 0; k < 10; ++k) {
        sim::SnapshotBatch b;
        b.simTime = k * step;
        b.wallNs = wall;
        b.states.push_back(stateAt(b.simTime));
        live.push(b);
        wall += (k % 2 == 0) ? 18'000'000LL : 48'666'667LL;
    }
    double prevT = live.renderSimTime();
    for (int f = 0; f < 10; ++f) {
        REQUIRE(live.update(1.0 / 120.0, 1.0, false));
        const double curT = live.renderSimTime();
        // Smooth monotonic advance near 1/120 s per frame without hard jumps.
        CHECK(curT > prevT);
        CHECK(curT - prevT < 0.015);
        prevT = curT;
    }
}

TEST_CASE("High-G rocket plumes bend with crossflow and turn rate, smoke tapers near nozzle, and trails anchor smoothly at nozzle",
          "[render][visuals][plume-bend][trails]") {
    using core::attitude::bodyToEcefFromQuaternion;
    using world::Airflow;
    using world::Exhaust;
    using world::Trails;

    // 1. D1: Crossflow & turn-rate plume curvature in Exhaust GPU rows.
    Exhaust exhaust(1, vsg::Options::create());
    REQUIRE(exhaust.valid());
    Exhaust::Kind rocket;
    rocket.rocket = true;
    rocket.smoke = Exhaust::Kind::Aluminised;
    rocket.peakThrustN = 25000.0;

    // Standard aft-facing nozzle frame in body coordinates: +X_nozzle = -X_body, +Y_nozzle = -Y_body, +Z_nozzle = +Z_body.
    const vsg::dmat4 nozzleInBody(-1.0,  0.0, 0.0, 0.0,
                                   0.0, -1.0, 0.0, 0.0,
                                   0.0,  0.0, 1.0, 0.0,
                                  -1.4,  0.0, 0.0, 1.0);
    sim::VehicleState straight;
    straight.engineCount = 1;
    straight.altitudeMslM = 6000.0;
    straight.airspeedTrueMs = 480.0;
    straight.velocityBodyMs[0] = 480.0;
    straight.thrustN[0] = 25000.0;
    REQUIRE(exhaust.set(0, 0, 0.043, 0.043, straight, 0, rocket, nullptr, &nozzleInBody));
    const float straightReach = exhaust.rows()->at(0).z;
    const float straightOuter = exhaust.rows()->at(5).w;
    CHECK(std::abs(exhaust.rows()->at(8).w) < 1e-6f);
    CHECK(std::abs(exhaust.rows()->at(9).w) < 1e-6f);

    // High-AoA nose-up pull (+25 deg AoA -> w > 0, airstream sweeps upward along -Z_body -> bendZ < 0).
    sim::VehicleState highAoA = straight;
    const double alpha = 25.0 * 3.14159265358979323846 / 180.0;
    highAoA.alphaRad = alpha;
    highAoA.velocityBodyMs[0] = 480.0 * std::cos(alpha);
    highAoA.velocityBodyMs[2] = 480.0 * std::sin(alpha);
    highAoA.angularRateBodyRadS[1] = 2.5; // nose-up pitch rate
    REQUIRE(exhaust.set(0, 0, 0.043, 0.043, highAoA, 0, rocket, nullptr, &nozzleInBody));
    const float highReach = exhaust.rows()->at(0).z;
    const float highOuter = exhaust.rows()->at(5).w;
    const float bendY = exhaust.rows()->at(8).w;
    const float bendZ = exhaust.rows()->at(9).w;
    CHECK(std::abs(bendY) < 1e-5f);
    CHECK(bendZ < -0.5f);                         // curves upward into wake
    CHECK(highOuter > straightOuter + 0.3f);      // bounding cylinder expands to cover bent plume
    CHECK(highReach < straightReach);             // crossflow entrainment shortens reach slightly

    // Pure angular turn rate with zero AoA also produces wake curvature in the expected sign.
    sim::VehicleState pureTurn = straight;
    pureTurn.angularRateBodyRadS[1] = 3.0;
    REQUIRE(exhaust.set(0, 0, 0.043, 0.043, pureTurn, 0, rocket, nullptr, &nozzleInBody));
    CHECK(exhaust.rows()->at(9).w < -0.01f);

    // 2. D2: Young rocket smoke cross-section tapers cleanly near nozzle while preserving CoCiP far plume.
    const Airflow::Air dry;
    const world::cocip::AirAt typical = [dry](double h) { return Airflow::airAt(dry, h); };
    const world::cocip::Shear shear{Airflow::kShear, Airflow::kShear * 0.64};
    const Airflow::Smoke motor{2, 25000.0, 450.0, 0.043};
    const auto sample = Airflow::laySmoke(motor, 6000.0, shear, typical, vsg::dvec3(0.0, 0.0, 0.0), 10.0);
    const auto youngDrawn = Airflow::drawn(sample, typical, 10.01);
    const auto fullDrawn = Airflow::drawn(sample, typical, 11.0);
    CHECK(youngDrawn.plumeSyy < 0.25 * fullDrawn.plumeSyy);
    CHECK(youngDrawn.plumeSzz < 0.25 * fullDrawn.plumeSzz);
    CHECK(fullDrawn.plumeE == sample.smokePrimaryE);

    // 3. D3: Trails anchor at aft nozzle exit, update live tip every frame, and C1-subdivide high-G arcs.
    Trails trails(1, 64, 0.25, vsg::Options::create());
    trails.setAttachment(Trails::Attachment::CenterOfGravity);
    trails.setBodyOffset(0, vsg::dvec3(-1.5, 0.0, 0.0));
    const double R = 400.0, V = 400.0, omega = V / R; // ~40 G turn
    const double cx = 6378137.0;
    const auto curvedState = [&](double t) {
        sim::VehicleState s;
        const double th = omega * t;
        s.simTime = t;
        s.positionEcef[0] = cx + R * std::sin(th);
        s.positionEcef[1] = R * (1.0 - std::cos(th));
        s.positionEcef[2] = 0.0;
        s.attitudeEcefToBody[0] = std::cos(0.5 * th);
        s.attitudeEcefToBody[3] = std::sin(0.5 * th);
        bodyToEcefFromQuaternion(s.attitudeEcefToBody, s.rotationBodyToEcef);
        s.velocityBodyMs[0] = V;
        s.angularRateBodyRadS[2] = omega;
        return s;
    };
    // Step at 100 Hz for 0.6 s (well finer than 0.25 s base interval -> exercises live head + adaptive turn sampling).
    std::vector<sim::VehicleState> frame(1);
    for (int step = 0; step <= 60; ++step) {
        const double t = step * 0.01;
        frame[0] = curvedState(t);
        trails.update(Span<const sim::VehicleState>(frame), t);
    }
    const std::uint32_t vc = trails.vertexCount(0);
    REQUIRE(vc > 20u); // adaptive turning commits + C1 subdivision produce far more than 3 coarse 0.25 s points
    const auto verts = trails.vertices(0);
    REQUIRE(verts);
    const vsg::dvec3 origin = trails.origin(0);
    // First vertex must sit at the aft nozzle (-1.5 m behind t=0 CG along -X), NOT at the CG origin!
    CHECK(std::abs(origin.x - (cx - 1.5)) < 1e-4);
    CHECK(std::abs(origin.y - 0.0) < 1e-4);
    // Final live vertex must sit directly at the t=0.60 s rotated nozzle exit with zero tail lag!
    const double thEnd = omega * 0.60;
    const vsg::dvec3 expectedNozzleEnd(cx + R * std::sin(thEnd) - 1.5 * std::cos(thEnd),
                                       R * (1.0 - std::cos(thEnd)) - 1.5 * std::sin(thEnd),
                                       0.0);
    const vsg::vec3 lastRel = verts->at(vc - 1);
    const vsg::dvec3 lastWorld = origin + vsg::dvec3(lastRel.x, lastRel.y, lastRel.z);
    CHECK(vsg::length(lastWorld - expectedNozzleEnd) < 0.02);
    // Every vertex along the curved turn must lie smoothly on the true nozzle circle (radius sqrt(R^2 + 1.5^2)).
    const double rNozzle = std::hypot(R, 1.5);
    double maxRadialErr = 0.0;
    for (std::uint32_t k = 0; k < vc; ++k) {
        const vsg::vec3 rel = verts->at(k);
        const vsg::dvec3 w = origin + vsg::dvec3(rel.x, rel.y, rel.z);
        const double r = std::hypot(w.x - cx, w.y - R);
        maxRadialErr = std::max(maxRadialErr, std::abs(r - rNozzle));
    }
    CHECK(maxRadialErr < 0.05);
}

TEST_CASE("interpolator resists display load spikes, sim stalls, silence and spawn freezes", "[render][visuals]") {
    using core::attitude::bodyToEcefFromQuaternion;
    const auto makeMoving = [](double t, double vx) {
        sim::VehicleState s;
        s.simTime = t;
        s.positionEcef[0] = 6378137.0 + vx * t;
        s.positionEcef[1] = 1000.0;
        s.positionEcef[2] = 2000.0;
        s.attitudeEcefToBody[0] = 1.0;
        bodyToEcefFromQuaternion(s.attitudeEcefToBody, s.rotationBodyToEcef);
        s.velocityBodyMs[0] = vx;
        return s;
    };

    SECTION("load frame spike and alternating GPU jitter do not launch renderTime or oscillate motion") {
        world::Interpolator interp(1);
        const double dtSim = 1.0 / 30.0;
        for (int k = 0; k < 4; ++k) {
            sim::SnapshotBatch b;
            b.sequence = static_cast<std::uint64_t>(k + 1);
            b.simTime = k * dtSim;
            b.states.resize(1);
            b.states[0] = makeMoving(b.simTime, 300.0);
            interp.push(b);
        }
        // Simulate a 350 ms first-frame model load followed by alternating 3.5 ms / 11.5 ms GPU jitter.
        REQUIRE(interp.update(0.350, 1.0, false));
        CHECK(interp.renderSimTime() <= interp.newestSimTime() + 0.05);
        double prevT = interp.renderSimTime();
        const double jitters[6] = {0.0035, 0.0035, 0.0115, 0.0035, 0.0035, 0.0115};
        for (int i = 0; i < 6; ++i) {
            REQUIRE(interp.update(jitters[i], 1.0, false));
            const double dT = interp.renderSimTime() - prevT;
            CHECK(dT > 0.0);
            CHECK(dT < 0.020); // never leaps on a single 11.5 ms frame
            prevT = interp.renderSimTime();
        }
    }

    SECTION("prolonged sim stall eases softly without freeze-then-teleport on next snapshot") {
        world::Interpolator interp(1);
        const double dtSim = 1.0 / 30.0;
        for (int k = 0; k < 5; ++k) {
            sim::SnapshotBatch b;
            b.sequence = static_cast<std::uint64_t>(k + 1);
            b.simTime = k * dtSim;
            b.states.resize(1);
            b.states[0] = makeMoving(b.simTime, 600.0);
            interp.push(b);
        }
        // Advance 60 frames (375 ms at 160 Hz) with NO new snapshots arriving.
        double prevX = 0.0;
        bool hasPrev = false;
        for (int f = 0; f < 60; ++f) {
            REQUIRE(interp.update(1.0 / 160.0, 1.0, false));
            const double x = interp.states()[0].positionEcef[0];
            if (hasPrev) {
                CHECK(x >= prevX - 1e-6); // monotonic forward motion
                CHECK((x - prevX) < 600.0 * (1.0 / 160.0) * 1.5); // no jump during stall
            }
            prevX = x;
            hasPrev = true;
        }
        // Next snapshot arrives after the stall: position must NOT teleport!
        sim::SnapshotBatch next;
        next.sequence = 6;
        next.simTime = 5 * dtSim;
        next.states.resize(1);
        next.states[0] = makeMoving(next.simTime, 600.0);
        interp.push(next);
        REQUIRE(interp.update(1.0 / 160.0, 1.0, false));
        const double xAfter = interp.states()[0].positionEcef[0];
        CHECK(xAfter >= prevX - 1e-6);
        CHECK((xAfter - prevX) < 600.0 * (1.0 / 160.0) * 1.5);
    }

    SECTION("publisher silence holds cleanly without rewinding renderTime backwards") {
        world::Interpolator interp(1);
        interp.setAutoPace(true);
        const std::int64_t oldWall = platform::Clock::nanoseconds() - 2'000'000'000LL; // 2 s ago (> 0.5 s silence)
        for (int k = 0; k < 4; ++k) {
            sim::SnapshotBatch b;
            b.sequence = static_cast<std::uint64_t>(k + 1);
            b.simTime = 10.0 + k * (1.0 / 30.0);
            b.wallNs = oldWall + k * 33'333'333LL;
            b.states.resize(1);
            b.states[0] = makeMoving(b.simTime, 250.0);
            interp.push(b);
        }
        // Put renderTime ahead of target via updateAt, then tick update() during silence.
        REQUIRE(interp.updateAt(10.095));
        const double before = interp.renderSimTime();
        for (int f = 0; f < 20; ++f) {
            REQUIRE(interp.update(1.0 / 160.0, 1.0, false));
            CHECK(interp.renderSimTime() >= before - 1e-12);
        }
    }

    SECTION("newly launched moving missile moves forward smoothly on its first bracket without freezing") {
        world::Interpolator interp(2);
        const double dtSim = 1.0 / 30.0;
        const double t0 = 5.0; // non-zero mission time where empty slot has default a.simTime == 0.0
        for (int k = 0; k < 5; ++k) {
            sim::SnapshotBatch b;
            b.sequence = static_cast<std::uint64_t>(k + 1);
            b.simTime = t0 + k * dtSim;
            b.states.resize(2);
            b.states[0] = makeMoving(b.simTime, 270.0);
            if (k >= 2) b.states[1] = makeMoving(b.simTime, 300.0);
            // Leave b.states[1] default-initialized (position 0,0,0 and simTime 0.0) before launch!
            interp.push(b);
        }
        // At t == t0 + dtSim (before spawn), slot 1 is still unpopulated (0,0,0); across the
        // spawn bracket (t0 + dtSim, t0 + 2*dtSim] where a=(0,0,0) and b=moving missile, it glides smoothly.
        REQUIRE(interp.updateAt(t0 + dtSim));
        CHECK(interp.states()[1].positionEcef[0] == 0.0);
        double prevX = 0.0;
        for (int s = 1; s <= 5; ++s) {
            const double t = t0 + dtSim + (dtSim * s) / 5.0;
            REQUIRE(interp.updateAt(t));
            const double x = interp.states()[1].positionEcef[0];
            CHECK(std::abs(x - (6378137.0 + 300.0 * t)) < 0.05);
            if (s > 1) CHECK((x - prevX) > 1.5); // ~2.0 m per step, never frozen at 0!
            prevX = x;
        }
    }
}

TEST_CASE("per-model realistic tire modeling, contact deformation, and strict anti-ground-clipping", "[render][visuals][tires]") {
    // 1) Distinct authentic per-aircraft tire specifications across fleet classes
    const auto f16Nose = world::resolveTireProfile("f16c", 0, 0.23);
    const auto c17Main = world::resolveTireProfile("c17a", 1, 0.635);
    const auto uh60Main = world::resolveTireProfile("uh60", 0, 0.30);
    const auto su27Main = world::resolveTireProfile("su27s", 1, 0.515);
    const auto c172Main = world::resolveTireProfile("c172", 1, 0.215);

    CHECK(f16Nose.chinedNose);
    CHECK(f16Nose.rimRatio > c17Main.rimRatio);           // high-pressure fighter rim > low-pressure balloon rim
    CHECK(uh60Main.sidewallRoundness > f16Nose.sidewallRoundness);
    CHECK(uh60Main.bulgeFactor > f16Nose.bulgeFactor);    // balloon tires bulge more than 300-psi fighter tires
    CHECK(su27Main.rimColor.g > su27Main.rimColor.r);     // authentic Russian aviation wheel green
    CHECK(c172Main.grooveCount >= 3);

    // 2) Wheel contact solver strictly prevents ground penetration across static 1G, heavy 3G touchdown, and CG shift
    const double R = 0.35;
    const double rimR = static_cast<double>(f16Nose.rimRatio) * R;
    const double sideH = R - rimR;
    // Static 1G load on flat runway (uncompressed axle at 0.28 m -> 7 cm compression)
    const auto statSol = world::solveWheelContact(0.07, R, f16Nose, 0.40, true, 0.28, true);
    CHECK(statSol.tireDeflectionM > 0.008);
    CHECK(statSol.tireDeflectionM <= static_cast<double>(f16Nose.maxDeflSidewallFrac) * sideH + 1e-6);
    CHECK(statSol.oleoVerticalLiftM > 0.02);
    CHECK(statSol.groundOffsetAlongNormalM >= rimR + 0.50 * sideH); // rigid rim strictly above ground!

    // Hard 3G touchdown with 25 cm total penetration -> oleo absorbs excess so tire never bottoms past rim!
    const auto hardSol = world::solveWheelContact(0.25, R, f16Nose, 0.45, true, 0.10, true);
    CHECK(hardSol.tireDeflectionM <= static_cast<double>(f16Nose.maxDeflSidewallFrac) * sideH + 1e-6);
    CHECK(hardSol.oleoVerticalLiftM > 0.18);
    CHECK(hardSol.groundOffsetAlongNormalM >= rimR + 0.50 * sideH);

    // Airborne wheel clearly above ground -> zero tire flattening (crisp round inflated tire!)
    const auto airSol = world::solveWheelContact(0.0, R, f16Nose, 0.40, true, 5.0, false);
    CHECK(airSol.tireDeflectionM == 0.0);
    CHECK(airSol.oleoVerticalLiftM == 0.0);

    // 3) Real GLB fleet wheel mesh upgrade preserves exact multi-wheel axle counts & 4-array StripState layout
    const std::filesystem::path aircraft = FSIM_TEST_AIRCRAFT_DIR;
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(aircraft);
    auto opts = vsg::Options::create(vsgXchange::all::create());
    for (const auto& [type, expectedMaxTiresPerAxle] : std::vector<std::pair<std::string, std::size_t>>{
             {"f16c", 1}, {"c172", 1}, {"b52h", 2}, {"c17a", 3}, {"uh60", 1}}) {
        world::VehicleVisuals visuals(1, settings, opts);
        visuals.setModel(0, {}, "jsbsim:" + type);
        const auto& pose = visuals.pose(0);
        std::size_t wheelJointCount = 0;
        std::size_t maxTiresFound = 0;
        for (std::size_t j = 0; j < pose.joints.size(); ++j) {
            if (pose.joints[j].kind != Joint::Wheel) continue;
            ++wheelJointCount;
            REQUIRE(pose.joints[j].node != nullptr);
            const auto measured = world::measureWheelAxle(*pose.joints[j].node, pose.joints[j].wheelRadius);
            maxTiresFound = std::max(maxTiresFound, measured.tires.size());
            const auto prof = world::resolveTireProfile(type, pose.joints[j].wheel, pose.joints[j].wheelRadius);
            auto mesh = world::buildDetailedWheelMesh(measured, prof, pose.joints[j].wheel == 0);
            REQUIRE(mesh != nullptr);
            CHECK(mesh->arrays.size() == 4); // exact StripState segmentation compatibility
            CHECK(mesh->indexCount >= 600u);
        }
        INFO("aircraft " << type);
        CHECK(wheelJointCount >= 3u);
        CHECK(maxTiresFound == expectedMaxTiresPerAxle);
    }

    // 4) Live-CG vs empty-CG ground alignment removes both high-wing float (C-17A +0.65 m)
    //    and low-wing ground penetration (KC-46A -0.52 m) strictly at VehicleVisuals::update
    auto ellipsoid = vsg::EllipsoidModel::create();
    constexpr double kGndElevM = 4.0;
    for (const auto& [type, aglM, wcMain] : std::vector<std::tuple<std::string, double, double>>{
             {"c17a", 5.05, 0.25},  // high-wing fuel CG shift (+0.65 m float uncorrected)
             {"kc46a", 3.53, 0.30}, // low-wing fuel CG shift (-0.52 m sink uncorrected)
         }) {
        world::VehicleVisuals visuals(1, settings, opts);
        visuals.setGroundQuery([kGndElevM](double, double) -> std::optional<double> { return kGndElevM; });
        visuals.setModel(0, {}, "jsbsim:" + type);

        sim::VehicleState st{};
        st.latitudeRad = 37.621140 * (3.14159265358979323846 / 180.0);
        st.longitudeRad = -122.375285 * (3.14159265358979323846 / 180.0);
        st.altitudeMslM = kGndElevM + aglM;
        st.altitudeAglM = aglM;
        st.onGround = true;
        st.gearPosition = 1.0;
        st.wheelCount = 5;
        for (int w = 0; w < 5; ++w) st.wheelCompressionM[w] = (w == 0) ? 0.12 : wcMain;
        const vsg::dvec3 ecef = ellipsoid->convertLatLongAltitudeToECEF(vsg::dvec3(37.621140, -122.375285, st.altitudeMslM));
        st.positionEcef[0] = ecef.x;
        st.positionEcef[1] = ecef.y;
        st.positionEcef[2] = ecef.z;
        const double lat = st.latitudeRad, lon = st.longitudeRad;
        const vsg::dvec3 north(-std::sin(lat) * std::cos(lon), -std::sin(lat) * std::sin(lon), std::cos(lat));
        const vsg::dvec3 east(-std::sin(lon), std::cos(lon), 0.0);
        const vsg::dvec3 down(-std::cos(lat) * std::cos(lon), -std::cos(lat) * std::sin(lon), -std::sin(lat));
        for (std::size_t r = 0; r < 3; ++r) {
            st.rotationBodyToEcef[r * 3 + 0] = north[r];
            st.rotationBodyToEcef[r * 3 + 1] = east[r];
            st.rotationBodyToEcef[r * 3 + 2] = down[r];
        }
        visuals.update(Span<const sim::VehicleState>(&st, 1));
        const vsg::dmat4 mAdj = visuals.modelTransform(0);
        const vsg::dvec3 llaAdj = ellipsoid->convertECEFToLatLongAltitude(vsg::dvec3(mAdj[3][0], mAdj[3][1], mAdj[3][2]));
        const double adjAgl = llaAdj.z - kGndElevM;
        INFO("aircraft " << type << " rawAgl=" << aglM << " adjAgl=" << adjAgl);
        if (type == "c17a") {
            CHECK(adjAgl < 4.50);
            CHECK(adjAgl > 4.10);
        } else {
            CHECK(adjAgl > 3.90);
            CHECK(adjAgl < 4.30);
        }
    }
}

TEST_CASE("stowed flying boom joint hides when tanker boom deploys", "[render][visuals][vis-m14]") {
    Joint j{};
    REQUIRE(Joint::parse("fsim:stowed_boom", j));
    CHECK(j.kind == Joint::StowedBoom);
    CHECK(j.shown);

    sim::VehicleState st{};
    j.rest = vsg::translate(1.0, 2.0, 3.0);
    j.shown = true;
    const vsg::dmat4 mShown = j.matrix(st);
    CHECK(std::abs(mShown[0][0] - 1.0) < 1e-9);
    CHECK(std::abs(mShown[3][2] - 3.0) < 1e-9);

    j.shown = false;
    const vsg::dmat4 mHidden = j.matrix(st);
    CHECK(std::abs(mHidden[0][0] - 1e-4) < 1e-9);
    CHECK(std::abs(mHidden[1][1] - 1e-4) < 1e-9);
    CHECK(std::abs(mHidden[2][2] - 1e-4) < 1e-9);
}

TEST_CASE("every wheel spins strictly around its geometric tire center and rolls forward", "[render][visuals][wheel_axis_audit]") {
    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(dir);
    auto opts = vsg::Options::create(vsgXchange::all::create());

    struct CollectVerts : public vsg::ConstVisitor {
        vsg::dmat4 mat;
        std::vector<vsg::dvec3> pts;
        void apply(const vsg::Object& o) override { o.traverse(*this); }
        void apply(const vsg::Transform& t) override {
            const vsg::dmat4 prev = mat;
            mat = t.transform(mat);
            t.traverse(*this);
            mat = prev;
        }
        void addArr(const vsg::BufferInfoList& arrays) {
            if (arrays.empty() || !arrays[0] || !arrays[0]->data) return;
            auto v = arrays[0]->data.cast<vsg::vec3Array>();
            if (!v) return;
            for (const auto& p : *v) pts.push_back(mat * vsg::dvec3(p.x, p.y, p.z));
        }
        void apply(const vsg::VertexIndexDraw& d) override { addArr(d.arrays); }
        void apply(const vsg::VertexDraw& d) override { addArr(d.arrays); }
        void apply(const vsg::Geometry& g) override { addArr(g.arrays); }
    };

    // Discover ALL aircraft GLB models in aircraft/*/
    std::vector<std::string> allTypes;
    for (const auto& entry : std::filesystem::directory_iterator(dir)) {
        if (!entry.is_directory()) continue;
        const std::string stem = entry.path().filename().string();
        if (std::filesystem::exists(entry.path() / (stem + ".glb"))) allTypes.push_back(stem);
    }
    std::sort(allTypes.begin(), allTypes.end());
    REQUIRE(allTypes.size() >= 30u);

    for (const std::string& type : allTypes) {
        world::VehicleVisuals visuals(1, settings, opts);
        visuals.setModel(0, {}, "jsbsim:" + type);
        const auto& pose = visuals.pose(0);
        sim::VehicleState st{};
        st.gearPosition = 1.0;
        st.onGround = true;
        st.altitudeAglM = 2.0;
        st.wheelCount = sim::VehicleState::kMaxWheels;
        for (int w = 0; w < sim::VehicleState::kMaxWheels; ++w) {
            st.wheelSpeedMs[w] = 12.0;
            st.wheelCompressionM[w] = 0.12;
            st.wheelSteerRad[w] = (w == 0) ? 0.35 : 0.0;
        }

        // First sample at t = 0
        st.simTime = 0.0;
        visuals.update(Span<const sim::VehicleState>(&st, 1));
        std::vector<vsg::dvec3> baseCenters(pose.joints.size());
        std::vector<vsg::dvec3> baseAxles(pose.joints.size());
        std::vector<vsg::dmat4> baseMats(pose.joints.size());
        std::vector<double> maxDrift(pose.joints.size(), 0.0);

        auto wheelCenterInBody = [&](std::size_t j) {
            CollectVerts cv;
            cv.mat = matrixTo(pose.normal, pose.transforms[j].get());
            for (const auto& ch : pose.transforms[j]->children)
                if (ch) ch->accept(cv);
            vsg::dbox box;
            for (const auto& p : cv.pts) box.add(p);
            return std::pair{0.5 * (box.min + box.max), cv.mat};
        };

        for (std::size_t j = 0; j < pose.joints.size(); ++j) {
            if (pose.joints[j].kind != Joint::Wheel) continue;
            const auto [c, M] = wheelCenterInBody(j);
            baseCenters[j] = c;
            baseAxles[j] = M * vsg::dvec3(0.0, 0.0, 0.0);
            baseMats[j] = M;
            const vsg::dvec3 spinAxis = vsg::normalize(M * vsg::dvec3(1.0, 0.0, 0.0) - baseAxles[j]);
            const vsg::dvec3 delta = c - baseAxles[j];
            const vsg::dvec3 radial = delta - spinAxis * vsg::dot(delta, spinAxis);
            INFO("aircraft=" << type << " joint=" << j << " wheel=" << pose.joints[j].wheel
                 << " R=" << pose.joints[j].wheelRadius
                 << " spinAxis=(" << spinAxis.x << "," << spinAxis.y << "," << spinAxis.z << ")"
                 << " radialOff=" << vsg::length(radial)
                 << " center=(" << c.x << "," << c.y << "," << c.z << ")"
                 << " axle=(" << baseAxles[j].x << "," << baseAxles[j].y << "," << baseAxles[j].z << ")");
            CHECK(vsg::length(radial) < 1e-3);
        }

        // Advance time through 8 spin phases (dt=0.005s keeps even small-wheel UAVs < 60 deg/step).
        for (int step = 1; step <= 8; ++step) {
            st.simTime = 0.005 * step;
            visuals.update(Span<const sim::VehicleState>(&st, 1));
            for (std::size_t j = 0; j < pose.joints.size(); ++j) {
                if (pose.joints[j].kind != Joint::Wheel) continue;
                const bool gpuSpin = (j < pose.wheelUbos.size() && pose.wheelUbos[j] && pose.wheelUbos[j]->size() >= 5u);
                const auto [c, M] = wheelCenterInBody(j);
                maxDrift[j] = std::max(maxDrift[j], vsg::length(c - baseCenters[j]));
                // Effective spin transform in body frame: either GPU UBO spin around local +X or CPU joint matrix.
                const double spinRad = gpuSpin ? static_cast<double>((*pose.wheelUbos[j])[4].x) : 0.0;
                const vsg::dmat4 effM = gpuSpin ? (M * vsg::rotate(spinRad, vsg::dvec3(1.0, 0.0, 0.0))) : M;
                if (gpuSpin) {
                    // GPU-spun wheel node stays strictly in its non-spinning axle-centered rest frame.
                    CHECK(vsg::length(c - baseCenters[j]) < 1e-6);
                    // Rotating tire vertices by spinRad around local +X must preserve geometric center.
                    CollectVerts cv;
                    cv.mat = effM;
                    for (const auto& ch : pose.transforms[j]->children)
                        if (ch) ch->accept(cv);
                    vsg::dbox box;
                    for (const auto& p : cv.pts) box.add(p);
                    const vsg::dvec3 spunCenter = 0.5 * (box.min + box.max);
                    maxDrift[j] = std::max(maxDrift[j], vsg::length(spunCenter - baseCenters[j]));
                }
                // Verify forward rolling direction on step 1 for non-steered wheels (top point moves +X forward)
                if (step == 1 && pose.joints[j].wheel > 0) {
                    const vsg::dvec3 localTop = vsg::inverse(baseMats[j]) * (baseAxles[j] + vsg::dvec3(0.0, 0.0, -pose.joints[j].wheelRadius));
                    const vsg::dvec3 movedTop = effM * localTop;
                    const double dx = movedTop.x - baseAxles[j].x;
                    INFO("aircraft=" << type << " wheel=" << pose.joints[j].wheel << " gpuSpin=" << gpuSpin
                         << " spinRad=" << spinRad << " topDx=" << dx);
                    CHECK(dx > 0.005);
                }
            }
        }
        for (std::size_t j = 0; j < pose.joints.size(); ++j) {
            if (pose.joints[j].kind != Joint::Wheel) continue;
            INFO("aircraft=" << type << " joint=" << j << " wheel=" << pose.joints[j].wheel << " maxDriftM=" << maxDrift[j]);
            CHECK(maxDrift[j] < 1e-3);
        }

        // Verify plastic airframe scrape/bump deformation NEVER warps spinning wheels off their (0,0) axle.
        if (type == "f16c" || type == "fa18c" || type == "ea18g" || type == "su27s") {
            ipc::VehicleDestructionWireV1 dmg{};
            dmg.vehicleId = 7u;
            dmg.overallDamage = 0.45f;
            dmg.scorchIntensity = 0.35f;
            dmg.sectionCount = 4u;
            for (std::size_t k = 0; k < 4u; ++k) dmg.sectionDamage[k] = 0.45f;
            visuals.setDestructionState(0, dmg);
            st.simTime = 0.10;
            visuals.update(Span<const sim::VehicleState>(&st, 1));
            for (std::size_t j = 0; j < pose.joints.size(); ++j) {
                if (pose.joints[j].kind != Joint::Wheel) continue;
                CollectVerts cvLocal;
                for (const auto& ch : pose.transforms[j]->children)
                    if (ch) ch->accept(cvLocal);
                vsg::dbox box;
                for (const auto& p : cvLocal.pts) box.add(p);
                const vsg::dvec3 cLocal = 0.5 * (box.min + box.max);
                const double offYZ = std::hypot(cLocal.y, cLocal.z);
                INFO("damaged aircraft=" << type << " joint=" << j << " localOffYZ=" << offYZ);
                CHECK(offYZ < 1e-4);
            }
        }
    }
}

TEST_CASE("fleet-wide attachment hierarchy prevents floating tailhooks or orphaned joints on breakup", "[render][visuals][attachments]") {
    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(dir);
    auto opts = vsg::Options::create(vsgXchange::all::create());

    // Discover ALL built aircraft GLB models in aircraft/*/
    std::vector<std::string> allTypes;
    for (const auto& entry : std::filesystem::directory_iterator(dir)) {
        if (!entry.is_directory()) continue;
        const std::string stem = entry.path().filename().string();
        if (std::filesystem::exists(entry.path() / (stem + ".glb"))) allTypes.push_back(stem);
    }
    std::sort(allTypes.begin(), allTypes.end());
    REQUIRE(allTypes.size() >= 30u);

    // Collect geometry points in body frame to verify tailhook trunnion sits flush inside/against tail belly.
    struct CollectVerts : public vsg::ConstVisitor {
        vsg::dmat4 mat;
        std::vector<vsg::dvec3> pts;
        void apply(const vsg::Object& o) override { o.traverse(*this); }
        void apply(const vsg::Transform& t) override {
            const vsg::dmat4 prev = mat;
            mat = t.transform(mat);
            t.traverse(*this);
            mat = prev;
        }
        void addArr(const vsg::BufferInfoList& arrays) {
            if (arrays.empty() || !arrays[0] || !arrays[0]->data) return;
            auto v = arrays[0]->data.cast<vsg::vec3Array>();
            if (!v) return;
            for (const auto& p : *v) pts.push_back(mat * vsg::dvec3(p.x, p.y, p.z));
        }
        void apply(const vsg::VertexIndexDraw& d) override { addArr(d.arrays); }
        void apply(const vsg::VertexDraw& d) override { addArr(d.arrays); }
        void apply(const vsg::Geometry& g) override { addArr(g.arrays); }
    };

    const std::set<std::string> kCarrierArrestedTypes = {"fa18c", "ea18g", "su33", "j15", "f14d", "rafalem", "f35c"};
    int verifiedCarrierHooks = 0;

    for (const std::string& type : allTypes) {
        world::VehicleVisuals visuals(1, settings, opts);
        visuals.setModel(0, {}, "jsbsim:" + type);
        const auto& pose = visuals.pose(0);
        const bool hasSections = std::any_of(pose.joints.begin(), pose.joints.end(),
                                             [](const Joint& j) { return j.kind == Joint::Section; });
        const bool expectHook = kCarrierArrestedTypes.count(type) > 0u;

        int hookCount = 0;
        std::size_t hookIdx = 0;
        for (std::size_t j = 0; j < pose.joints.size(); ++j) {
            const auto& jt = pose.joints[j];
            // 1. Every sectioned aircraft MUST parent ALL non-section attachments inside a breakup section
            //    so combat breakup / section shear NEVER leaves floating detached sub-parts!
            if (hasSections && jt.kind != Joint::Section && jt.kind != Joint::BreakCap) {
                int ancestor = jt.parentJoint;
                bool underSection = false;
                while (ancestor >= 0 && static_cast<std::size_t>(ancestor) < pose.joints.size()) {
                    if (pose.joints[static_cast<std::size_t>(ancestor)].kind == Joint::Section) {
                        underSection = true;
                        break;
                    }
                    ancestor = pose.joints[static_cast<std::size_t>(ancestor)].parentJoint;
                }
                INFO("aircraft=" << type << " jointIdx=" << j << " kind=" << static_cast<int>(jt.kind)
                     << " parentJoint=" << jt.parentJoint);
                CHECK(underSection);
            }
            if (jt.kind == Joint::Tailhook) {
                ++hookCount;
                hookIdx = j;
            }
        }

        // 2. Land-based fighters (su27s, f35a, rafale, j20a, etc.) MUST NOT have a carrier arresting hook.
        INFO("aircraft=" << type << " expectHook=" << expectHook << " hookCount=" << hookCount);
        if (!expectHook) {
            CHECK(hookCount == 0);
            continue;
        }
        REQUIRE(hookCount == 1);
        ++verifiedCarrierHooks;

        // 3. Carrier aircraft tailhook MUST be parented strictly under fsim:section:tail
        //    and seated flush into the tail keel (zero floating gap!).
        const auto& hookJt = pose.joints[hookIdx];
        REQUIRE(hookJt.parentJoint >= 0);
        const auto& parentJt = pose.joints[static_cast<std::size_t>(hookJt.parentJoint)];
        CHECK(parentJt.kind == Joint::Section);
        CHECK(parentJt.section == "tail");

        // Verify tailhook hinge pivot in body frame matches calibrated GLB keel coordinates.
        const vsg::dvec3 pivotBody(hookJt.inModel[3][0], hookJt.inModel[3][1], hookJt.inModel[3][2]);
        if (type == "fa18c") {
            CHECK(std::abs(pivotBody.x - (-4.65)) < 1e-3);
            CHECK(std::abs(pivotBody.y) < 1e-3);
            CHECK(std::abs(pivotBody.z - 0.520) < 1e-3);
        } else if (type == "ea18g") {
            CHECK(std::abs(pivotBody.x - (-4.65)) < 1e-3);
            CHECK(std::abs(pivotBody.y) < 1e-3);
            CHECK(std::abs(pivotBody.z - 0.865) < 1e-3);
        }

        // Verify pivot lies inside the tail section's physical fuselage bounding box (embedded, never floating).
        CollectVerts tailCv;
        tailCv.mat = matrixTo(pose.normal, pose.transforms[static_cast<std::size_t>(hookJt.parentJoint)].get());
        for (const auto& ch : pose.transforms[static_cast<std::size_t>(hookJt.parentJoint)]->children) {
            if (ch.get() == pose.transforms[hookIdx].get()) continue;
            if (ch) ch->accept(tailCv);
        }
        vsg::dbox tailBox;
        for (const auto& p : tailCv.pts) tailBox.add(p);
        INFO("aircraft=" << type << " pivot=(" << pivotBody.x << "," << pivotBody.y << "," << pivotBody.z
             << ") tailBox.min=(" << tailBox.min.x << "," << tailBox.min.y << "," << tailBox.min.z
             << ") tailBox.max=(" << tailBox.max.x << "," << tailBox.max.y << "," << tailBox.max.z << ")");
        CHECK(pivotBody.x >= tailBox.min.x - 0.05);
        CHECK(pivotBody.x <= tailBox.max.x + 0.05);
        CHECK(pivotBody.z >= tailBox.min.z - 0.05);
        CHECK(pivotBody.z <= tailBox.max.z + 0.02);

        // 4. Verify hiding the tail section on combat breakup collapses the tailhook subtree to zero scale!
        sim::VehicleState st{};
        st.simTime = 1.0;
        visuals.setTailhookPosition(0, 1.0);
        visuals.hideSection(0, "tail");
        visuals.update(Span<const sim::VehicleState>(&st, 1));
        const vsg::dmat4 tailMat = pose.transforms[static_cast<std::size_t>(hookJt.parentJoint)]->matrix;
        const double tailScale = std::hypot(tailMat[0][0], std::hypot(tailMat[0][1], tailMat[0][2]));
        CHECK(tailScale < 1e-9);
    }

    CHECK(verifiedCarrierHooks >= 2); // fa18c & ea18g verified
}

TEST_CASE("VehicleVisuals defers replaced GPU subgraph destruction for 4 frames so in-flight frames never alias freed resources",
          "[render][visuals][gpu_lifetime]") {
    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;
    REQUIRE(std::filesystem::exists(dir / "f22a" / "f22a.glb"));
    REQUIRE(std::filesystem::exists(dir / "j20a" / "j20a.glb"));

    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(dir);
    auto opts = vsg::Options::create(vsgXchange::all::create());
    world::VehicleVisuals visuals(2, settings, opts);

    visuals.setModel(0, {}, "jsbsim:f22a");
    vsg::observer_ptr<vsg::Node> oldNormal(visuals.pose(0).normal);
    REQUIRE(oldNormal.valid());

    // Swapping models on a live slot must NOT immediately destroy the previous pose's subgraph
    // (Vulkan command buffers from previous swapchain frames may still reference its buffers/sets).
    visuals.setModel(0, {}, "jsbsim:j20a");
    CHECK(oldNormal.valid());

    sim::VehicleState st[2]{};
    // Frames 1..3: still held in the 4-frame retirement ring.
    for (int frame = 1; frame <= 3; ++frame) {
        visuals.update(Span<const sim::VehicleState>(st, 2));
        INFO("frame=" << frame);
        CHECK(oldNormal.valid());
    }
    // Frame 4: ring wraps around and releases the retired subgraph cleanly.
    visuals.update(Span<const sim::VehicleState>(st, 2));
    CHECK_FALSE(oldNormal.valid());
}

TEST_CASE("stratospheric humidity cold-trap prevents phantom wing condensation at 20.5 km", "[render][visuals][vapour]") {
    const double rh0   = world::WingVapour::defaultHumidity(0.0);
    const double rh5   = world::WingVapour::defaultHumidity(5000.0);
    const double rh10  = world::WingVapour::defaultHumidity(10000.0);
    const double rh15  = world::WingVapour::defaultHumidity(15000.0);
    const double rh18  = world::WingVapour::defaultHumidity(18000.0);
    const double rh205 = world::WingVapour::defaultHumidity(20500.0);
    const double rh25  = world::WingVapour::defaultHumidity(25000.0);

    CHECK(std::abs(rh0 - 0.85) < 1e-9);
    CHECK(rh5 < rh0);
    CHECK(rh10 < rh5);
    CHECK(rh15 < rh10);
    CHECK(rh18 < rh15);
    CHECK(rh205 < rh18);
    CHECK(rh25 < rh205);
    // AFGL-TR-86-0110 / Brewer-Dobson stratospheric dry floor (~4.5 ppmv H2O)
    CHECK(rh15 <= 0.02);
    CHECK(rh205 <= 0.01);
    CHECK(rh25 <= 0.005);

    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;
    REQUIRE(std::filesystem::exists(dir / "f15c" / "f15c.glb"));
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(dir);
    auto opts = vsg::Options::create(vsgXchange::all::create());
    world::VehicleVisuals visuals(1, settings, opts);
    visuals.setModel(0, {}, "jsbsim:f15c");

    const auto air205 = world::WingVapour::moistAir(20500.0, rh205, 0.0);
    world::WingVapour::Flight flight{};
    flight.airspeedMs = 295.0;
    flight.alphaRad = 6.0 * (3.14159265358979323846 / 180.0);
    vsg::dvec3 lo{}, hi{};
    CHECK_FALSE(world::WingVapour::bounds(visuals.shape(0), flight, air205, lo, hi));
}

TEST_CASE("carrier deck query eliminates liftoff CG jump while preserving smooth oleo extension", "[render][visuals][carrier]") {
    const std::filesystem::path dir = FSIM_TEST_AIRCRAFT_DIR;
    REQUIRE(std::filesystem::exists(dir / "fa18c" / "fa18c.glb"));
    world::VehicleVisuals::Settings settings;
    settings.modelDirs.push_back(dir);
    auto opts = vsg::Options::create(vsgXchange::all::create());
    world::VehicleVisuals visuals(1, settings, opts);

    auto ellipsoid = vsg::EllipsoidModel::create();
    constexpr double kDeckElevM = 20.0;
    visuals.setGroundQuery([](double, double) -> std::optional<double> { return 0.0; });
    visuals.setCarrierDeckQuery([kDeckElevM](double, double) -> std::optional<double> { return kDeckElevM; });
    visuals.setModel(0, {}, "jsbsim:fa18c");

    const double latDeg = 20.5, lonDeg = 114.2;
    const double lat = latDeg * (3.14159265358979323846 / 180.0);
    const double lon = lonDeg * (3.14159265358979323846 / 180.0);
    auto makeState = [&](double simTime, double altMsl, bool onGround, double comp) {
        sim::VehicleState st{};
        st.simTime = simTime;
        st.latitudeRad = lat;
        st.longitudeRad = lon;
        st.altitudeMslM = altMsl;
        st.altitudeAglM = altMsl - kDeckElevM;
        st.onGround = onGround;
        st.gearPosition = 1.0;
        st.wheelCount = 3;
        for (int w = 0; w < 3; ++w) st.wheelCompressionM[w] = comp;
        const vsg::dvec3 ecef = ellipsoid->convertLatLongAltitudeToECEF(vsg::dvec3(latDeg, lonDeg, altMsl));
        st.positionEcef[0] = ecef.x;
        st.positionEcef[1] = ecef.y;
        st.positionEcef[2] = ecef.z;
        const vsg::dvec3 north(-std::sin(lat) * std::cos(lon), -std::sin(lat) * std::sin(lon), std::cos(lat));
        const vsg::dvec3 east(-std::sin(lon), std::cos(lon), 0.0);
        const vsg::dvec3 down(-std::cos(lat) * std::cos(lon), -std::cos(lat) * std::sin(lon), -std::sin(lat));
        for (std::size_t r = 0; r < 3; ++r) {
            st.rotationBodyToEcef[r * 3 + 0] = north[r];
            st.rotationBodyToEcef[r * 3 + 1] = east[r];
            st.rotationBodyToEcef[r * 3 + 2] = down[r];
        }
        return st;
    };

    // On carrier deck: physical CG altitude must remain strictly unmodified (zero cgGroundOffsetM_ warp).
    const double deckAlt = kDeckElevM + 2.35;
    sim::VehicleState stDeck = makeState(1.000, deckAlt, true, 0.20);
    visuals.update(Span<const sim::VehicleState>(&stDeck, 1));
    const vsg::dmat4 mDeck = visuals.modelTransform(0);
    const vsg::dvec3 llaDeck = ellipsoid->convertECEFToLatLongAltitude(vsg::dvec3(mDeck[3][0], mDeck[3][1], mDeck[3][2]));
    CHECK(std::abs(llaDeck.z - deckAlt) < 1e-5);

    // Immediate liftoff frame (+0.25 m climb, onGround flips false): visual CG rises by exact physical 0.25 m (zero snap!).
    const double liftAlt = deckAlt + 0.25;
    sim::VehicleState stLift = makeState(1.016, liftAlt, false, 0.0);
    visuals.update(Span<const sim::VehicleState>(&stLift, 1));
    const vsg::dmat4 mLift = visuals.modelTransform(0);
    const vsg::dvec3 llaLift = ellipsoid->convertECEFToLatLongAltitude(vsg::dvec3(mLift[3][0], mLift[3][1], mLift[3][2]));
    CHECK(std::abs(llaLift.z - liftAlt) < 1e-5);
    CHECK(std::abs((llaLift.z - llaDeck.z) - 0.25) < 1e-5);
}

TEST_CASE("Interpolator smoothly blends gear position, wheel compression, steering, and spin speed", "[render][visuals][interpolator]") {
    world::Interpolator interp(1);
    sim::SnapshotBatch b0{}, b1{};
    b0.simTime = 0.00;
    b0.wallNs = 0;
    b0.states.resize(1);
    b0.states[0].simTime = 0.00;
    b0.states[0].positionEcef[0] = 6378137.0;
    b0.states[0].rotationBodyToEcef[0] = 1.0;
    b0.states[0].rotationBodyToEcef[4] = 1.0;
    b0.states[0].rotationBodyToEcef[8] = 1.0;
    b0.states[0].gearPosition = 1.0;
    b0.states[0].wheelCount = 3;
    b0.states[0].wheelCompressionM[0] = 0.20;
    b0.states[0].wheelCompressionM[1] = 0.24;
    b0.states[0].wheelCompressionM[2] = 0.24;
    b0.states[0].wheelSteerRad[0] = 0.30;
    b0.states[0].wheelSpeedMs[0] = 20.0;
    b0.states[0].wheelSpeedMs[1] = 20.0;
    b0.states[0].wheelSpeedMs[2] = 20.0;

    b1 = b0;
    b1.simTime = 0.04;
    b1.wallNs = 40'000'000;
    b1.states[0].simTime = 0.04;
    b1.states[0].positionEcef[1] = 2.0;
    b1.states[0].gearPosition = 0.80;
    b1.states[0].wheelCompressionM[0] = 0.0;
    b1.states[0].wheelCompressionM[1] = 0.0;
    b1.states[0].wheelCompressionM[2] = 0.0;
    b1.states[0].wheelSteerRad[0] = 0.10;
    b1.states[0].wheelSpeedMs[0] = 40.0;
    b1.states[0].wheelSpeedMs[1] = 40.0;
    b1.states[0].wheelSpeedMs[2] = 40.0;

    interp.push(b0);
    interp.push(b1);
    REQUIRE(interp.updateAt(0.02));
    REQUIRE(interp.states().size() == 1u);
    const auto& mid = interp.states()[0];
    CHECK(std::abs(mid.gearPosition - 0.90) < 1e-6);
    CHECK(std::abs(mid.wheelCompressionM[0] - 0.10) < 1e-6);
    CHECK(std::abs(mid.wheelCompressionM[1] - 0.12) < 1e-6);
    CHECK(std::abs(mid.wheelCompressionM[2] - 0.12) < 1e-6);
    CHECK(std::abs(mid.wheelSteerRad[0] - 0.20) < 1e-6);
    CHECK(std::abs(mid.wheelSpeedMs[0] - 30.0) < 1e-6);
    CHECK(std::abs(mid.wheelSpeedMs[1] - 30.0) < 1e-6);
    CHECK(std::abs(mid.wheelSpeedMs[2] - 30.0) < 1e-6);
}
