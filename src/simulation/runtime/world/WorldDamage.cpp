// MS-7g's damage part in the world (docs/mission-systems.md, G3 - G7): a warhead going off and what it breaks on the
// aircraft near it, then, step by step, what that does as they fly on - their holed tanks leaking (and burning),
// what the damage takes off the aerodynamic force (World::preStep), each section's root against its strength left,
// a failed one leaving with its mass. The physics is ms/damage's; the chances are each vehicle's own damage stream.

#include "simulation/runtime/world/World.h"
#include "simulation/runtime/world/WorldLiquidMaterials.h"

#include "simulation/mission_systems/damage/Debris.h"
#include "simulation/mission_systems/damage/Impact.h"
#include "simulation/mission_systems/damage/MaterialContactHistoryV3.h"

#include "foundation/core/Log.h"
#include "foundation/core/Json.h"
#include "foundation/core/Units.h"
#include "foundation/io/AssetResolver.h"

#include <algorithm>
#include <cstring>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <map>
#include <stdexcept>
#include <set>

namespace fsim::session {

// One response retains its actual source/recipient and captured encounter.
// No Entry pointer survives collection; a commit rechecks both ID and generation.
struct WorldDamageResponseV1 {
    std::uint32_t recipient=0;
    std::uint64_t recipientGeneration=0,sourceGeneration=0;
    std::optional<std::uint32_t> sourceStreamSlot;
    Detonation source;
    ms::WeaponRecord correlation;
    ms::damage::Impact impact;
    sim::VehicleState encounter;
    std::array<double,3> cg{};
    double pressurePa=0,boundaryS=0;
    std::vector<ms::damage::VehicleDamage::PointImpulse> contact;
    bool materialOriginMoment=false,liquidAware=false,mechanical=false,carrierTraversal=false;
};

// Private, transient native-boundary application policy. Never published as
// a per-source Impact or installed SDK value.
struct WorldDamageApplicationV1 {
    bool captureImpact=true, publishHit=true;
    std::vector<const WorldDamageResponseV1*> componentDonors;
};


struct WorldDamageContinuationV1 {
    struct Pending {
        Detonation source;
        ms::WeaponRecord correlation;
        // Historical source reference for the existing Hit.target wire field.
        // The immutable correlation ID remains authoritative after slot reuse.
        std::optional<std::uint32_t> sourceStreamSlot;
        std::uint64_t sourceGeneration=0;
        std::string diagnosticName;
        double diagnosticExplosiveKg=0;
        std::uint32_t diagnosticTopology=0;
        ms::damage::FragmentFieldV1 field;
        ms::damage::MaterialContactHistoryV3 materialContactsV3;
        ms::damage::SceneEnvironmentV1 environment;
        double sampleTimeS=0,creationBoundaryS=0,lifetimeS=1;
        double lastPublicationS=std::numeric_limits<double>::quiet_NaN();
        bool carrierTraversal=false;
    };
    std::vector<Pending> pending;
    std::vector<WorldDamageResponseV1> contacts;
    std::vector<ms::damage::MaterialOwnerHandoffV3> materialHandoffsV3;
};

namespace {

// Optional referee observation of already-produced values only. No provider,
// RNG, flight integration or damage evaluation is invoked by these helpers.
core::Json effectVector(ms::damage::V3 v) {return core::Json::Array{v.x,v.y,v.z};}
core::Json effectTarget(const ms::damage::Target& t) {
    core::Json axes=core::Json::Array{};for(const auto v:t.bodyToEcef)axes.push(effectVector(v));
    return core::Json::Object{{"origin_ecef_m",effectVector(t.at)},{"origin_velocity_ecef_ms",effectVector(t.velocity)},
        {"body_axes_ecef",std::move(axes)},{"angular_velocity_ecef_rad_s",effectVector(t.angularVelocityEcef)},
        {"air_density_kg_m3",t.airDensity},{"air_pressure_pa",t.airPressurePa},{"air_temperature_k",t.airTemperatureK}};
}
core::Json effectGeometry(const ms::damage::AttachedGeometryView& g) {
    core::Json panels=core::Json::Array{},components=core::Json::Array{};
    for(const auto i:g.panelIndices())panels.push(std::to_string(i));
    for(const auto i:g.componentIndices())components.push(std::to_string(i));
    return core::Json::Object{{"airframe",g.airframe().aircraft},{"attached_panels",std::move(panels)},
        {"attached_components",std::move(components)}};
}
core::Json effectImpact(const ms::damage::Impact& v) {
    core::Json panels=core::Json::Array{},components=core::Json::Array{};
    for(const auto& h:v.panels)panels.push(core::Json::Object{{"panel",h.panel},{"hits",h.hits},{"perforations",h.perforations},
        {"hole_area_m2",h.holeAreaM2},{"overpressure_pa",h.overpressurePa},{"impulse_pas",h.impulsePas},{"momentum_body_ns",effectVector(h.momentumNs)}});
    for(const auto& h:v.components)components.push(core::Json::Object{{"component",h.component},{"hits",h.hits},
        {"energy_j",h.energyJ},{"fastest_ms",h.fastestMs},{"area_m2",h.areaM2}});
    return core::Json::Object{{"miss_origin_m",v.missM},{"from_body",effectVector(v.fromBody)},
        {"fragments_thrown",v.fragmentsThrown},{"fragments_striking",v.fragmentsStriking},
        {"impulse_body_ns",effectVector(v.impulseBody)},{"angular_impulse_body_nms",effectVector(v.angularImpulseBody)},
        {"panels",std::move(panels)},{"components",std::move(components)}};
}
core::Json effectParticle(const ms::damage::FragmentFieldV1::Projectile& p) {
    return core::Json::Object{{"ordinal",std::to_string(p.sourceOrdinalV1)},{"at_ecef_m",effectVector(p.at)},
        {"velocity_ecef_ms",effectVector(p.velocity)},{"mass_kg",p.massKg},{"area_m2",p.areaM2},{"cd",p.cd},
        {"segment",p.segment},{"end_ecef_m",effectVector(p.end)},{"end_velocity_ecef_ms",effectVector(p.endVelocity)},
        {"expansion_per_s",p.expansionPerS},{"breakup_age_s",p.breakupAgeS},{"material_length_m",p.materialLengthM}};
}
// Detailed continuation values are copied only under the additional referee
// diagnostic flag. Source emission rows and their existing shape stay unchanged.
core::Json effectParticleState(const ms::damage::FragmentFieldV1::Projectile& p) {
    auto row=effectParticle(p);
    core::Json crossed=core::Json::Array{},struck=core::Json::Array{};
    for(const auto& face:p.crossedFaces) {
        core::Json entry=core::Json::Array{};
        for(const auto value:face)entry.push(std::to_string(value));
        crossed.push(std::move(entry));
    }
    for(const auto& victim:p.struckVictims)
        struck.push(core::Json::Array{std::to_string(victim[0]),std::to_string(victim[1])});
    row.set("crossed_faces",std::move(crossed));row.set("struck_victims",std::move(struck));
    return row;
}
template<class Build> void traceExistingEffect(const std::string& store,std::uint32_t weapon,Build&& build) noexcept {
    const char* prefix=std::getenv("FSIM_ENGAGEMENT_TRACE");if(!prefix||!*prefix)return;
    try {
        core::Json doc=build();doc.set("schema","fsim.sim-m03.effects-observation.v1");
        doc.set("store",store);doc.set("weapon",std::to_string(weapon));
        const auto path=std::filesystem::path(std::string(prefix)+"-effects-"+store+"-"+std::to_string(weapon)+".jsonl");
        const auto data=doc.dump();std::error_code ec;const auto size=std::filesystem::file_size(path,ec);
        if(data.size()>8u*1024u*1024u||(!ec&&size+data.size()+1>64u*1024u*1024u))
            throw std::runtime_error("effect observer byte budget exhausted; observation incomplete");
        std::ofstream stream(path,std::ios::binary|std::ios::app);
        if(!stream)throw std::runtime_error("effect observer cannot open output; observation incomplete");
        stream<<data<<'\n';stream.close();
        if(!stream)throw std::runtime_error("effect observer cannot close output; observation incomplete");
    } catch(const std::exception& e){LOG_WARN("session")<<"effect observation refused: "<<e.what();}
      catch(...){LOG_WARN("session")<<"effect observation refused: unknown observer failure";}
}

constexpr std::uint64_t kDamageStream = 0x444D'4147ull; // "DMAG": a stream of its own, so no other draw moves
constexpr std::uint64_t kFragmentStream = 0x4652'4147ull; // "FRAG": one source population per physical release.
constexpr double kLbsToKg = 0.45359237, kLbfToN = 4.4482216152605, kPsfToPa = 47.880258888889;
constexpr double kSlugFt3ToKgM3 = 515.378818;
constexpr double kG = 9.80665;
constexpr double kRateReported = 0.1; ///< a fire's rate recorded again when it has moved by a tenth
constexpr double kSeparationMs = 5.0; ///< a failed section's push away from its root (an estimate: the break's spring)
/// A section a hit breaks off leaves with its own share of the hit's push, no faster than this from its aircraft (an
/// estimate: a light panel's share of a near burst would otherwise be hundreds of metres a second - it tears, it is
/// not thrown whole)
constexpr double kThrownMostMs = 60.0;
/// A holed tank's fuel is thrown out the way the fragments went through it (hydrodynamic ram: the spray leaves the far
/// wall) at this share of their speed (an estimate: some tens of metres a second behind fragments at 1.5 - 2 km/s)
constexpr double kRamSprayShare = 0.03;

ms::damage::V3 v3(const double* a) { return {a[0], a[1], a[2]}; }
ms::damage::V3 rotate(const sim::VehicleState& s, ms::damage::V3 v) {
    const auto* r=s.rotationBodyToEcef;
    return {r[0]*v.x+r[1]*v.y+r[2]*v.z,r[3]*v.x+r[4]*v.y+r[5]*v.z,r[6]*v.x+r[7]*v.y+r[8]*v.z};
}
ms::damage::V3 unrotate(const sim::VehicleState& s, ms::damage::V3 v) {
    const auto* r=s.rotationBodyToEcef;
    return {r[0]*v.x+r[3]*v.y+r[6]*v.z,r[1]*v.x+r[4]*v.y+r[7]*v.z,r[2]*v.x+r[5]*v.y+r[8]*v.z};
}


// a section's place in its model's structural frame (m: x aft, y right, z up) from body axes off its origin
void structural(const ms::damage::Airframe& a, const ms::damage::V3& body, double out[3]) {
    out[0] = a.originDesign.x - body.x;
    out[1] = a.originDesign.y + body.y;
    out[2] = a.originDesign.z - body.z;
}

void synchronizeDetachedFuel(sim::FlightModel& model,const ms::damage::VehicleDamage& damage) {
    const auto& frame=damage.airframe();double total=0;ms::damage::V3 weighted;
    std::set<int> used;
    for(const auto& section:frame.sections)for(const auto& tank:section.tanks)
        if(const auto contents=damage.detachedFuelKg(tank.index);contents&&used.insert(tank.index).second) {
            total+=*contents;weighted+=tank.centre*(*contents);
        }
    model.beginMassChange();model.property("inertia/pointmass-weight-lbs").set(total/kLbsToKg);
    if(total>0) {
        double location[3];structural(frame,weighted*(1/total),location);
        constexpr double inchesPerM=39.37007874015748;
        const char* axes[]={"X","Y","Z"};
        for(std::size_t axis=0;axis<3;++axis)
            model.property(std::string("inertia/pointmass-location-")+axes[axis]+"-inches").set(location[axis]*inchesPerM);
    }
    model.endMassChange(nullptr,nullptr);
}

// A boundary transaction has one real application pose and CG. Converting
// every donor before summation avoids adding angular impulses about unlike
// origins. This helper consumes no RNG and changes no source population.
struct PreparedDamageBoundaryV1 {
    ms::damage::Impact impact;
    sim::VehicleState encounter;
    std::array<double,3> cg{};
    double pressurePa=0;
    bool liquidAware=false;
    std::vector<ms::damage::VehicleDamage::PointImpulse> contact;
    WorldDamageApplicationV1 application;
};

int checkedDamageCountV1(int a,int b) {
    if(a<0||b<0||b>std::numeric_limits<int>::max()-a)
        throw std::overflow_error("boundary damage count exceeds native integer capacity");
    return a+b;
}
double checkedDamageNonnegativeV1(double value) {
    if(!std::isfinite(value)||value<0)
        throw std::overflow_error("boundary damage scalar is negative or nonfinite");
    return value;
}
double checkedDamageSumV1(double a,double b) {
    const auto sum=checkedDamageNonnegativeV1(a)+checkedDamageNonnegativeV1(b);
    if(!std::isfinite(sum))
        throw std::overflow_error("boundary damage scalar sum exceeds finite capacity");
    return sum;
}
ms::damage::V3 checkedDamageVectorV1(ms::damage::V3 value) {
    if(!std::isfinite(value.x)||!std::isfinite(value.y)||!std::isfinite(value.z))
        throw std::overflow_error("boundary damage vector is nonfinite");
    return value;
}

struct WorldDamageMomentV1 {ms::damage::V3 impulseEcef,torqueEcef;};

WorldDamageMomentV1 worldDamageMomentV1(const WorldDamageResponseV1& donor,const sim::VehicleState& now) {
    using namespace ms::damage;
    const auto& s=donor.encounter;const auto& hit=donor.impact;
    WorldDamageMomentV1 result;
    result.impulseEcef=rotate(s,hit.impulseBody);
    result.torqueEcef=rotate(s,hit.angularImpulseBody-cross(v3(donor.cg.data()),hit.impulseBody));
    const auto displacement=v3(s.positionEcef)-v3(now.positionEcef);
    if(donor.materialOriginMoment) {
        for(const auto& load:donor.contact)result.torqueEcef+=cross(displacement,rotate(s,load.momentumNs));
    } else result.torqueEcef+=cross(displacement,result.impulseEcef);
    return result;
}

// Same full-SPD Cholesky/refusal law as damage/Impact.cpp::inertiaSolve.
// It is needed only for the private virtual-C recipient between mechanical
// solves. No body geometry or guessed diagonal can replace unavailable inertia.
bool worldDamageInertiaSolveV1(const double* m,ms::damage::V3 rhs,ms::damage::V3& out) {
    double scale=0;
    for(int i=0;i<9;++i) {
        if(!std::isfinite(m[i]))return false;
        scale=std::max(scale,std::abs(m[i]));
    }
    const double roundoff=64*std::numeric_limits<double>::epsilon()*scale;
    if(std::abs(m[1]-m[3])>roundoff||std::abs(m[2]-m[6])>roundoff||std::abs(m[5]-m[7])>roundoff||!(m[0]>0))return false;
    const double l00=std::sqrt(m[0]),l10=m[3]/l00,l20=m[6]/l00;
    const double d11=m[4]-l10*l10;
    if(!(d11>0))return false;
    const double l11=std::sqrt(d11),l21=(m[7]-l20*l10)/l11;
    const double d22=m[8]-l20*l20-l21*l21;
    if(!(d22>0))return false;
    const double l22=std::sqrt(d22);
    const double y0=rhs.x/l00,y1=(rhs.y-l10*y0)/l11,y2=(rhs.z-l20*y0-l21*y1)/l22;
    out.z=y2/l22;out.y=(y1-l21*out.z)/l11;out.x=(y0-l10*out.y-l20*out.z)/l00;
    return std::isfinite(out.x)&&std::isfinite(out.y)&&std::isfinite(out.z);
}

PreparedDamageBoundaryV1 prepareDamageBoundaryV1(
    const std::vector<WorldDamageResponseV1>& journal,const std::vector<std::size_t>& donors,
    const sim::VehicleState& now,const std::array<double,3>& cg,
    const ms::damage::Airframe* airframe) {
    using namespace ms::damage;
    PreparedDamageBoundaryV1 result;result.encounter=now;result.cg=cg;
    result.application.captureImpact=false;result.application.publishHit=false;
    result.application.componentDonors.reserve(donors.size());
    struct ComponentTotal {int hits=0;double energy=0,area=0;};
    struct PanelTotal {int hits=0,perforations=0;double area=0,impulse=0;};
    std::vector<ComponentTotal> componentTotals(airframe?airframe->components.size():0);
    std::vector<PanelTotal> panelTotals(airframe?airframe->panels.size():0);
    V3 totalWorldImpulse,totalWorldTorque;
    std::size_t componentRows=0,panelRows=0,contactRows=0;
    const auto addSize=[](std::size_t& total,std::size_t size,std::size_t bound) {
        if(size>bound-total)
            throw std::length_error("boundary damage row capacity exceeded");
        total+=size;
    };
    for(const auto index:donors) {
        const auto& donor=journal.at(index);
        addSize(componentRows,donor.impact.components.size(),result.impact.components.max_size());
        addSize(panelRows,donor.impact.panels.size(),result.impact.panels.max_size());
        addSize(contactRows,donor.contact.size(),result.contact.max_size());
    }
    result.impact.components.reserve(componentRows);result.impact.panels.reserve(panelRows);result.contact.reserve(contactRows);
    for(const auto index:donors) {
        const auto& donor=journal.at(index);const auto& hit=donor.impact;const auto& s=donor.encounter;
        if(!std::isfinite(donor.pressurePa)||donor.pressurePa<0)
            throw std::runtime_error("boundary damage donor pressure invalid");
        result.pressurePa=std::max(result.pressurePa,donor.pressurePa);result.liquidAware|=donor.liquidAware;
        const auto moment=worldDamageMomentV1(donor,now);
        totalWorldImpulse=checkedDamageVectorV1(totalWorldImpulse+moment.impulseEcef);
        totalWorldTorque=checkedDamageVectorV1(totalWorldTorque+moment.torqueEcef);
        result.impact.fragmentsThrown=checkedDamageCountV1(result.impact.fragmentsThrown,hit.fragmentsThrown);
        result.impact.fragmentsStriking=checkedDamageCountV1(result.impact.fragmentsStriking,hit.fragmentsStriking);
        checkedDamageNonnegativeV1(hit.missM);checkedDamageVectorV1(hit.fromBody);
        for(const auto& row:hit.components) {
            checkedDamageCountV1(0,row.hits);checkedDamageNonnegativeV1(row.energyJ);
            checkedDamageNonnegativeV1(row.areaM2);checkedDamageNonnegativeV1(row.fastestMs);
            if(airframe) {
                if(row.component<0||static_cast<std::size_t>(row.component)>=componentTotals.size())
                    throw std::runtime_error("boundary damage component index outside source material");
                auto& total=componentTotals[static_cast<std::size_t>(row.component)];
                total.hits=checkedDamageCountV1(total.hits,row.hits);
                total.energy=checkedDamageSumV1(total.energy,row.energyJ);total.area=checkedDamageSumV1(total.area,row.areaM2);
            }
        }
        // Preserve source row order and each row's original hit-energy law.
        // Merging rows would change crack linking and the per-hit ignition law.
        result.impact.components.insert(result.impact.components.end(),hit.components.begin(),hit.components.end());
        const auto burst=hit.fromBody*hit.missM;
        for(const auto& original:hit.panels) {
            auto panel=original;
            checkedDamageCountV1(0,panel.hits);checkedDamageCountV1(0,panel.perforations);
            checkedDamageNonnegativeV1(panel.holeAreaM2);checkedDamageNonnegativeV1(panel.overpressurePa);
            checkedDamageNonnegativeV1(panel.impulsePas);checkedDamageVectorV1(panel.momentumNs);
            if(airframe) {
                if(panel.panel<0||static_cast<std::size_t>(panel.panel)>=panelTotals.size())
                    throw std::runtime_error("boundary damage panel index outside source material");
                auto& total=panelTotals[static_cast<std::size_t>(panel.panel)];
                total.hits=checkedDamageCountV1(total.hits,panel.hits);
                total.perforations=checkedDamageCountV1(total.perforations,panel.perforations);
                total.area=checkedDamageSumV1(total.area,panel.holeAreaM2);total.impulse=checkedDamageSumV1(total.impulse,panel.impulsePas);
            }
            if(airframe&&panel.panel>=0&&static_cast<std::size_t>(panel.panel)<airframe->panels.size()) {
                const auto& geometry=airframe->panels[static_cast<std::size_t>(panel.panel)];
                const auto physical=unrotate(now,rotate(s,original.momentumNs+panelBlastImpulse(geometry,burst,original.impulsePas)));
                // The shared State::apply reconstructs a burst for every row.
                // Subtract that reconstruction so its root/section sum is the
                // exact transported donor load. This private slot is NOT an
                // observed fragment momentum and must never be captured.
                panel.momentumNs=checkedDamageVectorV1(physical-panelBlastImpulse(geometry,{},panel.impulsePas));
            }
            result.impact.panels.push_back(panel);
        }
        for(const auto& original:donor.contact) {
            auto load=original;load.momentumNs=checkedDamageVectorV1(unrotate(now,rotate(s,load.momentumNs)));
            // pointBody names a material location; its axes stay those of the
            // same authored model. The native inertial torque is summed above.
            result.contact.push_back(load);
        }
        result.application.componentDonors.push_back(&donor);
    }
    result.impact.impulseBody=checkedDamageVectorV1(unrotate(now,totalWorldImpulse));
    result.impact.angularImpulseBody=checkedDamageVectorV1(unrotate(now,totalWorldTorque)+cross(v3(cg.data()),result.impact.impulseBody));
    // No invented aggregate burst location. Its zero reconstruction is exactly
    // compensated above and never escapes as source geometry or diagnostics.
    return result;
}

struct AirframeScale {
    double lengthM = 15.0;
    double spanM = 10.0;
    double heightM = 4.5;
    double sizeScale = 1.0;
    double massScale = 1.0;
    double wreckHalfM[3] = {5.4, 1.35, 1.48};
    double minBellyCgM = 1.55;
    double hitRadiusM = 5.5;
    double sectionOffsets[5][3] = {};
    double sectionHalfExtents[5][3] = {};
    bool hasSectionOffsets = false;
    bool hasSectionHalfExtents = false;
    std::uint8_t availableSectionsMask = 0x1Fu;
};

AirframeScale computeAirframeScale(const ms::damage::Airframe* frame, sim::FlightModel& model, double massKg) {
    AirframeScale out;
    const double safeMass = (std::isfinite(massKg) && massKg > 0.005) ? massKg : 8000.0;
    out.massScale = std::clamp(std::cbrt(safeMass / 10000.0), 0.015, 3.5);

    double cgBody[3] = {0.0, 0.0, 0.0};
    model.cgFromOriginBodyM(cgBody);

    if (frame && !frame->panels.empty()) {
        static constexpr const char* kNames[5] = {"nose", "centre", "left wing", "right wing", "tail"};
        int slotOfSection[32];
        std::fill(std::begin(slotOfSection), std::end(slotOfSection), -1);
        out.availableSectionsMask = 0;
        for (int si = 0; si < 5; ++si) {
            const int idx = frame->section(kNames[si]);
            if (idx >= 0 && static_cast<std::size_t>(idx) < frame->sections.size()) {
                out.availableSectionsMask |= static_cast<std::uint8_t>(1u << si);
                if (idx < 32) slotOfSection[idx] = si;
                const auto& sec = frame->sections[static_cast<std::size_t>(idx)];
                out.sectionOffsets[si][0] = sec.cg.x - cgBody[0];
                out.sectionOffsets[si][1] = sec.cg.y - cgBody[1];
                out.sectionOffsets[si][2] = sec.cg.z - cgBody[2];
                out.hasSectionOffsets = true;
            }
        }
        constexpr double kInf = 1e30;
        ms::damage::V3 allMin{kInf, kInf, kInf}, allMax{-kInf, -kInf, -kInf};
        ms::damage::V3 secMin[5], secMax[5];
        bool secHas[5] = {};
        for (int i = 0; i < 5; ++i) {
            secMin[i] = {kInf, kInf, kInf};
            secMax[i] = {-kInf, -kInf, -kInf};
        }
        const auto includePt = [&](const ms::damage::V3& p, int slot) {
            allMin.x = std::min(allMin.x, p.x); allMax.x = std::max(allMax.x, p.x);
            allMin.y = std::min(allMin.y, p.y); allMax.y = std::max(allMax.y, p.y);
            allMin.z = std::min(allMin.z, p.z); allMax.z = std::max(allMax.z, p.z);
            if (slot >= 0 && slot < 5) {
                secHas[slot] = true;
                secMin[slot].x = std::min(secMin[slot].x, p.x); secMax[slot].x = std::max(secMax[slot].x, p.x);
                secMin[slot].y = std::min(secMin[slot].y, p.y); secMax[slot].y = std::max(secMax[slot].y, p.y);
                secMin[slot].z = std::min(secMin[slot].z, p.z); secMax[slot].z = std::max(secMax[slot].z, p.z);
            }
        };
        for (const auto& p : frame->panels) {
            const int slot = (p.section >= 0 && p.section < 32) ? slotOfSection[p.section] : -1;
            if (p.surface) {
                for (const auto& c : p.corners) includePt(c, slot);
            } else {
                includePt(p.centre - p.half, slot);
                includePt(p.centre + p.half, slot);
            }
        }
        if (allMax.x > allMin.x) {
            out.lengthM = std::max(allMax.x - allMin.x, 0.1);
            out.spanM = std::max(allMax.y - allMin.y, 0.1);
            out.heightM = std::max(allMax.z - allMin.z, 0.08);
            const double charLen = std::cbrt(out.lengthM * out.spanM * out.heightM);
            out.sizeScale = std::clamp(charLen / 8.8, 0.04, 3.8);
            for (int si = 0; si < 5; ++si) {
                if (!secHas[si]) continue;
                out.sectionHalfExtents[si][0] = std::clamp(0.5 * (secMax[si].x - secMin[si].x), 0.04, 28.0);
                out.sectionHalfExtents[si][1] = std::clamp(0.5 * (secMax[si].y - secMin[si].y), 0.04, 28.0);
                out.sectionHalfExtents[si][2] = std::clamp(0.5 * (secMax[si].z - secMin[si].z), 0.03, 10.0);
                out.hasSectionHalfExtents = true;
            }
            out.wreckHalfM[0] = std::clamp(0.36 * out.lengthM, 0.04, 24.0);
            out.wreckHalfM[1] = secHas[1]
                                    ? std::clamp(0.5 * (secMax[1].y - secMin[1].y), 0.04, 6.0)
                                    : std::clamp(0.14 * out.spanM, 0.04, 5.0);
            // Body +Z points DOWN: allMax.z - cgBody[2] is the exact physical ventral belly depth below CG
            // (includes ventral intakes/chin scoops/fuselage belly without being inflated by tall vertical tails!).
            const double ventralDepth = allMax.z - cgBody[2];
            const double centreHalfZ = secHas[1] ? (0.5 * (secMax[1].z - secMin[1].z)) : (0.30 * out.heightM);
            const double bellyDepth = std::max({ventralDepth, centreHalfZ, 0.25 * out.heightM * (out.heightM < 6.0 ? 1.0 : 0.0)});
            out.wreckHalfM[2] = std::clamp(bellyDepth, 0.03, 4.5);
            out.minBellyCgM = std::clamp(out.wreckHalfM[2] + std::clamp(0.08 * out.wreckHalfM[2], 0.02, 0.25), 0.04, 5.0);
            out.hitRadiusM = std::clamp(0.5 * std::hypot(out.lengthM, out.spanM), 0.15, 38.0);
        }
        return out;
    }

    // Unsectioned rotorcraft / multirotor: derive exact dimensions from JSBSim wingspan/rotor diameter and mass.
    out.availableSectionsMask = 0;
    const auto bwProp = model.property("metrics/bw-ft");
    const double bwFt = bwProp.valid() ? bwProp.get() : 0.0;
    const double bwM = (std::isfinite(bwFt) && bwFt > 0.05)
                           ? (bwFt * 0.3048)
                           : std::clamp(std::cbrt(safeMass / 8.0), 0.08, 20.0);
    if (safeMass < 50.0) {
        out.lengthM = bwM;
        out.spanM = bwM;
        out.heightM = std::max(0.28 * bwM, 0.035);
        out.sizeScale = std::clamp(bwM / 8.8, 0.04, 0.65);
        out.wreckHalfM[0] = std::clamp(0.50 * bwM, 0.04, 1.2);
        out.wreckHalfM[1] = std::clamp(0.50 * bwM, 0.04, 1.2);
        out.wreckHalfM[2] = std::clamp(0.50 * out.heightM, 0.03, 0.45);
        out.minBellyCgM = std::clamp(out.wreckHalfM[2] + 0.02, 0.04, 0.55);
        out.hitRadiusM = std::clamp(0.75 * bwM, 0.15, 2.0);
    } else {
        out.lengthM = 0.92 * bwM;
        out.spanM = bwM;
        out.heightM = 0.25 * bwM;
        const double charLen = std::cbrt(out.lengthM * out.spanM * out.heightM);
        out.sizeScale = std::clamp(charLen / 8.8, 0.45, 2.8);
        out.wreckHalfM[0] = std::clamp(0.35 * out.lengthM, 1.2, 12.0);
        out.wreckHalfM[1] = std::clamp(0.085 * bwM, 0.7, 3.5);
        out.wreckHalfM[2] = std::clamp(0.10 * bwM, 0.7, 3.5);
        out.minBellyCgM = std::clamp(out.wreckHalfM[2] + 0.10, 0.8, 3.8);
        out.hitRadiusM = std::clamp(0.45 * bwM, 2.5, 16.0);
    }
    return out;
}

} // namespace

bool World::captureMatterInto(const Entry& e, sim::FlightModel& model, Entry::Matter& out) {
    const auto* source=dynamic_cast<const sim::RigidMassSourceV1*>(&model);
    out.rigid={};
    out.pressurePa=0; out.temperatureK=0; out.densityKgM3=0;
    out.tankFuelKg.clear();
    if (!source || !source->rigidMassPropertiesV1(out.rigid)) return false;
    static constexpr const char* paths[]={"atmosphere/P-psf","atmosphere/T-R","atmosphere/rho-slugs_ft3"};
    auto& reads=e.matterAtmosphere;
    for (std::size_t k=0;k<reads.size();++k)
        if (!reads[k].valid()) reads[k]=model.property(paths[k]);
    if (!reads[0].valid() || !reads[1].valid() || !reads[2].valid()) return false;
    out.pressurePa=reads[0].get()*kPsfToPa; out.temperatureK=reads[1].get()/1.8; out.densityKgM3=reads[2].get()*kSlugFt3ToKgM3;
    if (!(out.pressurePa>0) || !(out.temperatureK>0) || !(out.densityKgM3>=0) ||
        !std::isfinite(out.pressurePa) || !std::isfinite(out.temperatureK) || !std::isfinite(out.densityKgM3)) return false;
    if(!e.matterFuelBound) {
        std::map<std::size_t,sim::PropertyHandle> tanks;
        for(const auto& property:model.properties("propulsion")) {
            const auto& name=property.first;std::optional<std::size_t> index;
            if(name=="tank/contents-lbs")index=0;
            else if(name.compare(0,5,"tank[")==0) {
                const auto end=name.find(']',5);
                if(end!=std::string::npos&&end>5&&name.substr(end)=="]/contents-lbs") {
                    std::size_t value=0;bool valid=true;
                    for(std::size_t k=5;k<end;++k) {
                        if(name[k]<'0'||name[k]>'9'){valid=false;break;}
                        value=value*10+static_cast<std::size_t>(name[k]-'0');
                        if(value>65535){valid=false;break;}
                    }
                    if(valid)index=value;
                }
            }
            if(index)tanks.emplace(*index,model.property("propulsion/tank["+std::to_string(*index)+"]/contents-lbs"));
        }
        e.matterFuelReads.assign(tanks.begin(),tanks.end());e.matterFuelBound=true;
    }
    for(const auto& item:e.matterFuelReads) {
        if(out.tankFuelKg.size()<=item.first)out.tankFuelKg.resize(item.first+1);
        if(!item.second.valid())continue;
        const double contents=item.second.get()*kLbsToKg;
        if(std::isfinite(contents)&&contents>=0)out.tankFuelKg[item.first]=contents;
    }
    if(e.damage&&e.damageOwnedSection)for(const auto& tank:e.damage->airframe().sections[static_cast<std::size_t>(*e.damageOwnedSection)].tanks) {
        if(tank.index<0||tank.index>65535)continue;
        const auto index=static_cast<std::size_t>(tank.index);
        if(out.tankFuelKg.size()<=index)out.tankFuelKg.resize(index+1);
        // Detached fuel belongs to the real child damage state and native
        // point mass, rather than a tank absent from its dry piece XML.
        if(const auto contents=e.damage->detachedFuelKg(tank.index))out.tankFuelKg[index]=*contents;
    }
    else if(e.damageOwnedSection&&e.liquidMaterials) {
        // The generated native piece's first point mass is its fuel. Physical
        // reset restores that actual point mass to zero before lazy damage
        // state construction. A measured zero aggregate uniquely establishes
        // zero for each nonnegative owned tank; a positive unknown aggregate
        // cannot be split provisionally among native tank identities.
        std::optional<double> fuel;
        for(const auto& property:model.properties("inertia"))
            if(property.first=="pointmass-weight-lbs"||property.first=="pointmass-weight-lbs[0]")fuel=property.second;
        if(fuel&&*fuel==0)for(const auto& tank:e.liquidMaterials->tanks)
            if(tank.section==*e.damageOwnedSection) {
                const auto index=static_cast<std::size_t>(tank.index);
                if(out.tankFuelKg.size()<=index)out.tankFuelKg.resize(index+1);
                out.tankFuelKg[index]=0;
            }
    }
    return true;
}

void World::pushEngagementMatter(Entry& e, sim::FlightModel& model) {
    if (e.engagementMatterCount >= e.engagementMatter.size())
        e.engagementMatter.resize(e.engagementMatterCount + 1);
    auto& slot = e.engagementMatter[e.engagementMatterCount++];
    slot.valid = captureMatterInto(e, model, slot.value);
}

std::optional<World::Entry::Matter> World::captureMatter(const Entry& e, sim::FlightModel& model) {
    Entry::Matter out;
    if (!captureMatterInto(e, model, out)) return std::nullopt;
    return out;
}

std::optional<World::Entry::Matter> World::engagementMatterAt(const Entry& e, double offsetS) const {
    const auto& path=e.engagementPath; const auto& values=e.engagementMatter;
    if (!std::isfinite(offsetS) || offsetS<0 || e.engagementMatterCount!=path.size() ||
        e.engagementStates.size()!=path.size() || !ms::weapon::validMotionPath(path)) return std::nullopt;
    for (std::size_t i=0;i<path.size();++i) {
        if (i && offsetS>path[i-1].offsetS && !e.engagementStates.front().crashed &&
            (e.engagementStates[i].crashed || e.engagementStates[i].diverged)) return std::nullopt;
        if (offsetS==path[i].offsetS) return values[i].valid ? std::optional<Entry::Matter>{values[i].value} : std::nullopt;
        if (offsetS<path[i].offsetS) {
            if (!i || !values[i-1].valid || !values[i].valid) return std::nullopt;
            const double span=path[i].offsetS-path[i-1].offsetS;
            if (!(span>0)) return std::nullopt;
            const double f=(offsetS-path[i-1].offsetS)/span;
            const auto& a=values[i-1].value; const auto& b=values[i].value; auto out=a;
            const auto mix=[&](double x,double y){return std::fma(f,y-x,x);};
            out.rigid.massKg=mix(a.rigid.massKg,b.rigid.massKg);
            for (int k=0;k<9;++k) out.rigid.inertiaBodyKgM2[k]=mix(a.rigid.inertiaBodyKgM2[k],b.rigid.inertiaBodyKgM2[k]);
            out.pressurePa=mix(a.pressurePa,b.pressurePa); out.temperatureK=mix(a.temperatureK,b.temperatureK);
            out.densityKgM3=mix(a.densityKgM3,b.densityKgM3);
            out.tankFuelKg.assign(std::max(a.tankFuelKg.size(),b.tankFuelKg.size()),std::nullopt);
            for(std::size_t tank=0;tank<std::min(a.tankFuelKg.size(),b.tankFuelKg.size());++tank)
                if(a.tankFuelKg[tank]&&b.tankFuelKg[tank])out.tankFuelKg[tank]=mix(*a.tankFuelKg[tank],*b.tankFuelKg[tank]);
            return out;
        }
    }
    if (e.engagementStates.front().crashed && e.engagementStates.back().crashed && e.engagementMatterCount > 0)
        return values[e.engagementMatterCount - 1].valid ? std::optional<Entry::Matter>{values[e.engagementMatterCount - 1].value} : std::nullopt;
    return std::nullopt;
}

std::optional<World::ContactTransfer> World::contactTransfer(const Entry& weapon, std::uint32_t victimId,
    const ms::weapon::ContactFuzeResult& contact) const {
    const auto* victim=entry(victimId);
    if (!victim || !contact.valid || !contact.contact) return std::nullopt;
    const auto victimCg=engagementCgAt(*victim,contact.offsetS);
    if (!victimCg) return std::nullopt;
    const auto b=engagementStateAt(*victim,contact.offsetS);
    ContactTransfer out; out.victim=victimId; out.fraction=contact.fraction; out.pointBody=contact.pointBody;
    out.pointEcef=v3(b.positionEcef)+rotate(b,contact.pointBody-*victimCg);
    const auto frame=airframes_.find(victim->info.aircraft);
    if (frame==airframes_.end()) return std::nullopt;
    if (contact.kind==ms::weapon::ContactKind::Panel) {
        if (contact.index>=frame->second->panels.size()) return std::nullopt;
        out.section=frame->second->panels[contact.index].section;
    } else {
        if (contact.index>=frame->second->components.size()) return std::nullopt;
        out.section=frame->second->components[contact.index].section;
    }
    const auto body=[&](const sim::VehicleState& s,const Entry::Matter& matter) {
        ms::damage::ContactBody result; result.massKg=matter.rigid.massKg;
        result.velocity=rotate(s,v3(s.velocityBodyMs)); result.angularVelocity=rotate(s,v3(s.angularRateBodyRadS));
        result.arm=out.pointEcef-v3(s.positionEcef);
        const auto* r=s.rotationBodyToEcef; const auto* inertia=matter.rigid.inertiaBodyKgM2;
        for (int row=0;row<3;++row) for (int col=row;col<3;++col) {
            double value=0;
            for (int i=0;i<3;++i) for (int j=0;j<3;++j) value+=r[3*row+i]*inertia[3*i+j]*r[3*col+j];
            result.inertia[3*row+col]=result.inertia[3*col+row]=value;
        }
        return result;
    };
    // Detection uses captured geometry. Response is a discrete end-of-decision
    // solve using the actual application mass, inertia, velocities and common
    // world point. Moving an old impulse to new arms can create kinetic energy.
    const auto weaponMatter=captureMatter(weapon,pool_->vehicle(weapon.slot));
    const auto victimMatter=captureMatter(*victim,pool_->vehicle(victim->slot));
    if (!weaponMatter || !victimMatter) return std::nullopt;
    sim::VehicleState applicationA,applicationB;
    pool_->vehicle(weapon.slot).state(applicationA); pool_->vehicle(victim->slot).state(applicationB);
    const auto sourceBody=body(applicationA,*weaponMatter);
    auto recipientBody=body(applicationB,*victimMatter);
    const auto recipientBodyBefore=recipientBody;
    if(damageContinuation_) {
        ms::damage::V3 priorImpulse,priorTorque;bool priorContact=false;
        for(const auto& queued:damageContinuation_->contacts)
            if(queued.mechanical&&queued.recipient==victimId&&queued.recipientGeneration==victim->info.generation) {
                if(queued.boundaryS!=simTime_)
                    throw std::runtime_error("mechanical contact queue crossed an uncommitted native boundary");
                const auto moment=worldDamageMomentV1(queued,applicationB);
                priorImpulse+=moment.impulseEcef;priorTorque+=moment.torqueEcef;priorContact=true;
            }
        if(priorContact) {
            if(!(recipientBody.massKg>0)||!std::isfinite(recipientBody.massKg))return std::nullopt;
            ms::damage::V3 deltaOmega;
            if(!worldDamageInertiaSolveV1(recipientBody.inertia,priorTorque,deltaOmega))return std::nullopt;
            recipientBody.velocity+=priorImpulse*(1/recipientBody.massKg);
            recipientBody.angularVelocity+=deltaOmega;
        }
    }
    const auto impulse=ms::damage::inelasticBodyContact(sourceBody,recipientBody,rotate(b,contact.normalBody));
    if (!impulse.valid || !impulse.approaching) return std::nullopt;
    out.normalEcef=rotate(b,contact.normalBody);
    out.impulseEcef=impulse.impulseB; out.weaponImpulseEcef=impulse.impulseA; out.weaponAngularEcef=impulse.angularImpulseA;
    out.dissipatedJ=impulse.dissipatedJ; out.closingMs=impulse.closingMs;
    traceExistingEffect(weapon.origin.store,weapon.info.id,[&] {
        const auto observedBody=[](const ms::damage::ContactBody& value) {
            core::Json inertia=core::Json::Array{};
            for(const auto x:value.inertia)inertia.push(x);
            return core::Json::Object{{"mass_kg",value.massKg},{"inertia_ecef_kg_m2",std::move(inertia)},
                {"velocity_ecef_ms",effectVector(value.velocity)},{"angular_velocity_ecef_rad_s",effectVector(value.angularVelocity)},
                {"arm_ecef_m",effectVector(value.arm)}};
        };
        return core::Json::Object{{"kind","mechanical_contact_solve"},{"world_time_s",simTime_},
            {"application_epoch_s",simTime_},{"contact_epoch_s",simTime_-options_.dt*options_.frameSkip+contact.offsetS},
            {"source_model_time_s",applicationA.simTime},{"recipient_model_time_s",applicationB.simTime},
            {"source_slot",std::to_string(weapon.slot)},{"next_combat_serial",std::to_string(nextCombatSerial_)},
            {"generation",std::to_string(weapon.info.generation)},
            {"target",std::to_string(victim->info.id)},{"target_generation",std::to_string(victim->info.generation)},
            {"source_cg_ecef_m",effectVector(v3(applicationA.positionEcef))},
            {"recipient_cg_ecef_m",effectVector(v3(applicationB.positionEcef))},
            {"source_c_input",observedBody(sourceBody)},{"recipient_pre_virtual_c_input",observedBody(recipientBodyBefore)},
            {"recipient_post_virtual_c_input",observedBody(recipientBody)},
            {"normal_ecef",effectVector(rotate(b,contact.normalBody))},{"point_ecef_m",effectVector(out.pointEcef)},
            {"impulse_a_ns",effectVector(impulse.impulseA)},{"impulse_b_ns",effectVector(impulse.impulseB)},
            {"angular_impulse_a_nms",effectVector(impulse.angularImpulseA)},
            {"angular_impulse_b_nms",effectVector(impulse.angularImpulseB)},
            {"closing_ms",impulse.closingMs},{"effective_mass_kg",impulse.effectiveMassKg},{"dissipated_j",impulse.dissipatedJ}};
    });
    return out;
}

void World::contactReaction(Entry& weapon,const ContactTransfer& contact) {
    sim::VehicleState now; pool_->vehicle(weapon.slot).state(now);
    const auto j=unrotate(now,contact.weaponImpulseEcef);
    const auto l=unrotate(now,ms::damage::cross(contact.pointEcef-v3(now.positionEcef),contact.weaponImpulseEcef));
    const double linear[]={j.x,j.y,j.z}, angular[]={l.x,l.y,l.z};
    pool_->vehicle(weapon.slot).applyImpulse(linear,angular);
    pool_->refreshState(weapon.slot);
    LOG_INFO("session") << "body contact weapon=" << weapon.info.id << " victim=" << contact.victim
        << " closing_m_s=" << contact.closingMs << " dissipated_j=" << contact.dissipatedJ
        << " impulse_n_s=" << ms::damage::length(contact.impulseEcef);
}

void World::contactDamage(Entry& weapon,const ContactTransfer& contact) {
    auto* victim=entry(contact.victim);
    const double offset=contact.fraction*options_.dt*options_.frameSkip;
    if (!victim) return;
    const auto cg=engagementCgAt(*victim,offset);
    const auto matter=engagementMatterAt(*victim,offset);
    if (!cg || !matter || !ensureDamage(*victim)) return;
    const auto s=engagementStateAt(*victim,offset);
    const auto j=unrotate(s,contact.impulseEcef);
    ms::damage::Impact impact;
    impact.impulseBody=j; impact.angularImpulseBody=ms::damage::cross(contact.pointBody,j);
    if(!damageContinuation_)damageContinuation_=std::make_shared<WorldDamageContinuationV1>();
    WorldDamageResponseV1 response;response.recipient=victim->info.id;response.recipientGeneration=victim->info.generation;
    response.source.weapon=weapon.info.id;response.source.store=weapon.origin.store;
    response.correlation=weapon.origin;response.correlation.id=weapon.info.id;response.correlation.launcher=weapon.info.launcher;
    response.sourceGeneration=weapon.info.generation;response.sourceStreamSlot=static_cast<std::uint32_t>(weapon.slot);
    const auto& weaponState=pool_->states()[weapon.slot];
    std::copy_n(weaponState.positionEcef,3,response.source.positionEcef);ms::geom::velocityEcef(weaponState,response.source.velocityEcef);
    response.impact=std::move(impact);response.encounter=s;response.cg={cg->x,cg->y,cg->z};
    response.pressurePa=matter->pressurePa;response.boundaryS=simTime_;response.contact={{contact.section,contact.pointBody,j}};response.mechanical=true;
    damageContinuation_->contacts.push_back(std::move(response));
}

ipc::EngagementEvent World::engagementEvent(const Entry& e, ipc::EngagementKind kind, const std::string& name) const {
    ipc::EngagementEvent ev;
    ev.kind = static_cast<std::uint8_t>(kind);
    ev.slot = static_cast<std::uint32_t>(e.slot);
    ev.simTime = simTime_;
    const sim::VehicleState& s = pool_->states()[e.slot];
    for (int k = 0; k < 3; ++k) ev.positionEcef[k] = s.positionEcef[k];
    // (its velocity in ECEF: the body's, turned by its attitude - the rotation's columns are the body axes)
    const double* R = s.rotationBodyToEcef;
    for (int r = 0; r < 3; ++r) ev.velocityEcef[r] = R[3 * r] * s.velocityBodyMs[0] + R[3 * r + 1] * s.velocityBodyMs[1] + R[3 * r + 2] * s.velocityBodyMs[2];
    std::snprintf(ev.name, sizeof ev.name, "%s", name.c_str());
    return ev;
}

void World::damageFlight(Entry& e, ms::damage::Flight& f) {
    auto& r = e.damageReads;
    const double weightN = r.weight.get() * kLbfToN;
    for (int k = 0; k < 3; ++k) {
        (&f.aeroForceN.x)[k] = r.aero[static_cast<std::size_t>(k)].get() * kLbfToN;
        (&f.specificForceMs2.x)[k] = weightN > 0.0 ? r.total[static_cast<std::size_t>(k)].get() * kLbfToN / (weightN / kG) : 0.0;
        (&f.rateDotRadS2.x)[k] = e.angularAcceleration[static_cast<std::size_t>(k)].get();
    }
    const sim::VehicleState& s = e.working;
    f.airVelocityBodyMs={s.airspeedTrueMs*std::cos(s.alphaRad)*std::cos(s.betaRad),
        s.airspeedTrueMs*std::sin(s.betaRad),s.airspeedTrueMs*std::sin(s.alphaRad)*std::cos(s.betaRad)};
    f.rateRadS = v3(s.angularRateBodyRadS);
    f.dynamicPressurePa = r.qbar.get() * kPsfToPa;
    f.tankKg.resize(r.tanks.size());
    for (std::size_t t = 0; t < r.tanks.size(); ++t) f.tankKg[t] = r.tanks[t].get() * kLbsToKg;
    if(e.info.role==ms::Role::Debris&&e.damage)
        for(const auto& section:e.damage->airframe().sections)for(const auto& tank:section.tanks)
            if(const auto contents=e.damage->detachedFuelKg(tank.index)) {
                const auto index=static_cast<std::size_t>(tank.index);
                if(f.tankKg.size()<=index)f.tankKg.resize(index+1);
                f.tankKg[index]=*contents;
            }
}

std::vector<ipc::EngagementEvent> World::applyDamage(Entry& e, const Detonation& d,
    const ms::damage::Impact& impact, const sim::VehicleState& s, const double* cg,
    double pressurePa, const std::vector<ms::damage::VehicleDamage::PointImpulse>& contact,
    bool materialOriginMoment,bool liquidAware) {
    const Entry* weapon=entry(d.weapon);
    return applyDamageWithSource(e,d,impact,s,cg,pressurePa,contact,
        weapon?std::optional<std::uint32_t>{static_cast<std::uint32_t>(weapon->slot)}:std::nullopt,
        weapon?weapon->info.generation:0,materialOriginMoment,liquidAware);
}

std::vector<ipc::EngagementEvent> World::applyDamageWithSource(Entry& e, const Detonation& d,
    const ms::damage::Impact& impact, const sim::VehicleState& s, const double* cg,
    double pressurePa, const std::vector<ms::damage::VehicleDamage::PointImpulse>& contact,
    std::optional<std::uint32_t> sourceStreamSlot,std::uint64_t sourceGeneration,
    bool materialOriginMoment,bool liquidAware) {
    return applyDamagePreparedV1(e,d,impact,s,cg,pressurePa,contact,sourceStreamSlot,sourceGeneration,
        materialOriginMoment,liquidAware,nullptr);
}

std::vector<ipc::EngagementEvent> World::applyDamagePreparedV1(Entry& e, const Detonation& d,
    const ms::damage::Impact& impact, const sim::VehicleState& s, const double* cg,
    double pressurePa, const std::vector<ms::damage::VehicleDamage::PointImpulse>& contact,
    std::optional<std::uint32_t> sourceStreamSlot,std::uint64_t sourceGeneration,
    bool materialOriginMoment,bool liquidAware,const WorldDamageApplicationV1* prepared) {
    std::vector<ipc::EngagementEvent> out;
    auto& model=pool_->vehicle(e.slot);
    const auto af=airframes_.find(e.info.aircraft);
    if(af==airframes_.end()||!af->second||!e.damage) {
        if(!e.liquidMaterials||e.liquidMaterials->tanks.empty()||
           std::any_of(e.liquidMaterials->tanks.begin(),e.liquidMaterials->tanks.end(),[](const auto& tank){return tank.section!=-1;}))return out;
        // Liquid-only work has no authored skin/components/failure/fire model.
        // Apply the same scene-origin impulse convention to the real native body.
        sim::VehicleState now;model.state(now);
        const auto inCurrentBody=[&](ms::damage::V3 value) {
            const double body[3]={value.x,value.y,value.z};double ecef[3],current[3];
            ms::geom::toEcef(s,body,ecef);ms::geom::toBody(now,ecef,current);return v3(current);
        };
        const auto impulse=inCurrentBody(impact.impulseBody);
        const auto angular=inCurrentBody(impact.angularImpulseBody-ms::damage::cross(v3(cg),impact.impulseBody));
        const double linear[3]={impulse.x,impulse.y,impulse.z},torque[3]={angular.x,angular.y,angular.z};
        model.applyImpulse(linear,torque);
        pool_->refreshState(e.slot);
        return out;
    }
    const auto* R=s.rotationBodyToEcef;
    // where the burst was from its origin (body axes), and what struck each section's own panels: the fragments'
    // momentum, and the blast's impulse on each face, away from the burst
    const ms::damage::V3 burstBody = impact.fromBody * impact.missM;
    std::vector<ms::damage::V3> sectionImpulse(af->second->sections.size());
    for (const auto& ph : impact.panels) {
        if (ph.panel < 0 || static_cast<std::size_t>(ph.panel) >= af->second->panels.size()) continue;
        const auto& panel = af->second->panels[static_cast<std::size_t>(ph.panel)];
        if (panel.section < 0 || static_cast<std::size_t>(panel.section) >= sectionImpulse.size()) continue;
        sectionImpulse[static_cast<std::size_t>(panel.section)] +=
            ph.momentumNs + ms::damage::panelBlastImpulse(panel,burstBody,ph.impulsePas);
    }
    for (const auto& load : contact)
        if (load.section>=0 && static_cast<std::size_t>(load.section)<sectionImpulse.size())
            sectionImpulse[static_cast<std::size_t>(load.section)] += load.momentumNs;
    if(!prepared||prepared->captureImpact)captureWeaponImpactDiagnosticsV1(d.weapon,sourceGeneration,e,impact);
    const double hitKg = model.energy().massKg;
    // Assessment vectors are in the encounter-time body frame. Apply their
    // inertial direction in the model's current body frame after the batch.
    sim::VehicleState currentState; model.state(currentState);
    double applicationCg[3];
    const bool hasApplicationCg=model.cgFromOriginBodyM(applicationCg);
    const auto currentBody=[&](ms::damage::V3 v) {
        const double body[3]={v.x,v.y,v.z}; double ecef[3],now[3];
        ms::geom::toEcef(s,body,ecef); ms::geom::toBody(currentState,ecef,now);
        return v3(now);
    };
    const auto currentImpulse=currentBody(impact.impulseBody);
    {
        // the blast and the fragments push and turn it (about its CG: the impulse's moment about the origin less
        // the CG's offset's)
        const ms::damage::V3 J = currentImpulse;
        auto worldTorque=rotate(s,impact.angularImpulseBody-ms::damage::cross(v3(cg),impact.impulseBody));
        const auto displacement=v3(s.positionEcef)-v3(currentState.positionEcef);
        if(materialOriginMoment) {
            // Scene moments already follow each moving material origin. A
            // fixed-world translation here would turn delayed orbital motion
            // into spin. Explicit mechanical contact retains its own previous
            // fixed-point transport even when combined with a scene burst.
            for(const auto& load:contact)
                worldTorque+=ms::damage::cross(displacement,rotate(s,load.momentumNs));
        } else {
            // Existing assess providers and direct collision callers retain
            // their historical fixed-world encounter-point convention.
            worldTorque+=ms::damage::cross(displacement,rotate(s,impact.impulseBody));
        }
        const ms::damage::V3 L = unrotate(currentState,worldTorque);
        const double linear[3] = {J.x, J.y, J.z}, angular[3] = {L.x, L.y, L.z};
        model.applyImpulse(linear, angular);
    }
    if (impact.fragmentsStriking > 0 && (!prepared||prepared->publishHit)) {
        auto hit = engagementEvent(e, ipc::EngagementKind::Hit, d.store);
        hit.target = sourceStreamSlot ? *sourceStreamSlot + 1u : 0u;
        hit.index = static_cast<std::uint32_t>(impact.fragmentsStriking);
        out.push_back(hit);
    }
    ms::damage::Flight f;
    damageFlight(e, f);
    const auto& a = *af->second;
    sim::VehicleState afterImpulse; model.state(afterImpulse);
    std::vector<ms::damage::Change> changes;
    std::vector<const WorldDamageResponseV1*> changeDonors;
    if(prepared&&!prepared->componentDonors.empty()) {
        for(const auto* donor:prepared->componentDonors) {
            ms::damage::Impact components;components.components=donor->impact.components;
            auto individual=e.damage->apply(components,donor->pressurePa,e.damageRng,{});
            if(donor->liquidAware) {
                auto later=e.damage->applyLiquidEnergyV1(components,donor->pressurePa,e.damageRng);
                individual.insert(individual.end(),later.begin(),later.end());
            }
            changes.insert(changes.end(),individual.begin(),individual.end());
            changeDonors.insert(changeDonors.end(),individual.size(),donor);
        }
        auto structural=impact;structural.components.clear();
        auto roots=e.damage->apply(structural,pressurePa,e.damageRng,contact);
        changes.insert(changes.end(),roots.begin(),roots.end());changeDonors.insert(changeDonors.end(),roots.size(),nullptr);
    } else {
        changes=e.damage->apply(impact,pressurePa,e.damageRng,contact);
        if(liquidAware) {
            auto later=e.damage->applyLiquidEnergyV1(impact,pressurePa,e.damageRng);
            changes.insert(changes.end(),later.begin(),later.end());
        }
    }
    int newlySeparated = 0;
    int panelsTorn = 0;
    int killedEngineComp = -1;
    double killedEngineEnergyJ = 0.0;
    const bool isGunSource = (d.store == "gun");
    for (std::size_t changeIndex=0;changeIndex<changes.size();++changeIndex) {
        const auto& c=changes[changeIndex];
        const auto* donor=changeDonors.empty()?nullptr:changeDonors[changeIndex];
        using K = ms::damage::Change::Kind;
        const std::string component = c.component >= 0 ? a.components[static_cast<std::size_t>(c.component)].name : std::string();
        switch (c.kind) {
        case K::Fire: {
            auto ev = engagementEvent(e, ipc::EngagementKind::Fire, component);
            if (c.component >= 0) { // (where its component is on it)
                const auto& centre = a.components[static_cast<std::size_t>(c.component)].centre;
                // Component coordinates are relative to the fixed model
                // origin, not the CG. Keep pose, CG and rigid-point velocity
                // at the same captured encounter epoch as the assessment.
                const auto point=donor?ms::weapon::materialPoint(donor->encounter,v3(donor->cg.data()),centre):
                    ms::weapon::materialPoint(s,v3(cg),centre);
                if(!point.valid) {LOG_WARN("session") << "fire component point unavailable for " << e.info.name;break;}
                for(int k=0;k<3;++k) {
                    ev.positionEcef[k]=(&point.position.x)[k];
                    ev.velocityEcef[k]=(&point.velocity.x)[k];
                }
            }
            const double rawSpillKg = c.tank>=0&&static_cast<std::size_t>(c.tank)<f.tankKg.size()?
                std::min(c.spillKg,f.tankKg[static_cast<std::size_t>(c.tank)]):c.spillKg;
            double actualSpillKg = rawSpillKg;
            double fastest = 0.0;
            double hitEnergy = 0.0;
            double hitAreaM2 = 0.0;
            double localBlastPa = 0.0;
            if (c.component >= 0) {
                const auto& sourceImpact = donor ? donor->impact : impact;
                for (const auto& h : sourceImpact.components) {
                    if (h.component == c.component) {
                        fastest = std::max(fastest, h.fastestMs);
                        hitEnergy += h.energyJ;
                        hitAreaM2 += h.areaM2;
                    }
                }
                const int compSec = a.components[static_cast<std::size_t>(c.component)].section;
                for (const auto& ph : sourceImpact.panels) {
                    if (ph.panel >= 0 && static_cast<std::size_t>(ph.panel) < a.panels.size() &&
                        a.panels[static_cast<std::size_t>(ph.panel)].section == compSec) {
                        localBlastPa = std::max(localBlastPa, ph.overpressurePa);
                    }
                }
            }
            if (destructionMode_ == DestructionModeV1::LightweightDebris && c.tank >= 0 && rawSpillKg > 0.0) {
                // Physical damage-grade mapping:
                // - A single 20/30 mm bullet hole cannot instantaneously atomize 50 kg of JP-8 into a 21 m missile fireball;
                //   it ignites a realistic streaming fuel-leak flame + dark smoke (actualSpillKg = 0).
                // - Warhead fragment hits scale instantaneous tank-breach flash strictly by actual fragment energy,
                //   hole area, and local blast overpressure (glancing Grade 2 hits ignite cleanly without a fake fireball).
                if (isGunSource) {
                    actualSpillKg = 0.0;
                } else {
                    const double rupture = std::clamp(hitEnergy / 65000.0 + localBlastPa / 260000.0 + hitAreaM2 / 0.025, 0.0, 1.0);
                    if (rupture < 0.25) {
                        actualSpillKg = 0.0;
                    } else if (rupture < 0.65) {
                        actualSpillKg = rawSpillKg * (rupture - 0.15) * 0.45;
                    } else {
                        actualSpillKg = rawSpillKg * rupture;
                    }
                }
            }
            ev.amountKg = actualSpillKg;
            if (actualSpillKg > 0.0 && c.component >= 0) {
                // what it throws out at once goes the way the fragments went through it - from the burst, through
                // the tank, out of its far side - on top of the aircraft's own motion: the fireball is laid along
                // the aircraft's path, and off it to the side away from the burst
                const auto& sourceImpact=donor?donor->impact:impact;
                const auto actualBurst=donor?sourceImpact.fromBody*sourceImpact.missM:burstBody;
                const double tankFuelNow = (c.tank >= 0 && static_cast<std::size_t>(c.tank) < f.tankKg.size())
                                               ? f.tankKg[static_cast<std::size_t>(c.tank)]
                                               : std::max(actualSpillKg * 20.0, 20.0);
                const double spraySpeed = destructionMode_ == DestructionModeV1::LightweightDebris
                                              ? ms::damage::hydrodynamicRamSpraySpeedMs(hitEnergy, fastest, tankFuelNow)
                                              : (kRamSprayShare * fastest);
                const ms::damage::V3 through = ms::damage::normalized(a.components[static_cast<std::size_t>(c.component)].centre - actualBurst) *
                                               spraySpeed;
                const auto* sourceR=donor?donor->encounter.rotationBodyToEcef:R;
                for (int r = 0; r < 3; ++r) ev.velocityEcef[r] += sourceR[3 * r] * through.x + sourceR[3 * r + 1] * through.y + sourceR[3 * r + 2] * through.z;
            }
            if (c.tank >= 0 && static_cast<std::size_t>(c.tank) < f.tankKg.size()) {
                // what it throws out at once leaves its tank; what leaks on burns on
                const double kg = std::max(f.tankKg[static_cast<std::size_t>(c.tank)] - actualSpillKg, 0.0);
                if(e.damage->detachedFuelKg(c.tank)) {
                    e.damage->removeDetachedFuelKg(c.tank,actualSpillKg);
                    synchronizeDetachedFuel(model,*e.damage);
                } else e.damageReads.tanks[static_cast<std::size_t>(c.tank)].set(kg/kLbsToKg);
                ev.massKg = e.damage->leakKgS(c.tank, kg, donor?donor->encounter.loadFactor:s.loadFactor, f.dynamicPressurePa);
                ev.rateKgS = std::min(ev.massKg, ms::damage::kBurnMostKgS); // (what burns of it; the rest its mist)
                e.fireRates[c.tank] = ev.massKg;
                e.leakMistRates.erase(c.tank);
            } else if (c.engine >= 0) {
                // an engine's fire: the fuel its feed was flowing as it failed (an estimate: until it is shut off)
                ev.rateKgS = model.property("propulsion/engine[" + std::to_string(c.engine) + "]/fuel-flow-rate-pps").get() * kLbsToKg;
                if (destructionMode_ == DestructionModeV1::LightweightDebris) {
                    // Realistic turbine manifold/oil fire (0.45-0.78 kg/s): streaming flame licking out
                    // of the engine bay transitioning cleanly into billowing dark smoke (NO fake explosion fireball!).
                    ev.rateKgS = std::clamp(ev.rateKgS * 0.45, 0.45, 0.78);
                    ev.amountKg = 0.0;
                    e.destruction.engineFireActive = true;
                    e.destruction.engineFireSection = c.component >= 0 ? a.components[static_cast<std::size_t>(c.component)].section : -1;
                    e.destruction.engineFireRateKgS = ev.rateKgS;
                    e.engineFireComponent = component;
                    e.engineFireElapsedS = 0.0;
                }
                ev.massKg = ev.rateKgS;
            }
            out.push_back(ev);
            break;
        }
        case K::EngineOut: {
            model.seizeEngine(c.engine);
            if (destructionMode_ == DestructionModeV1::LightweightDebris && c.component >= 0) {
                const auto& sourceImpact = donor ? donor->impact : impact;
                double eJ = 0.0;
                for (const auto& h : sourceImpact.components)
                    if (h.component == c.component) eJ += h.energyJ;
                if (eJ > killedEngineEnergyJ) {
                    killedEngineEnergyJ = eJ;
                    killedEngineComp = c.component;
                }
            }
            auto ev = engagementEvent(e, ipc::EngagementKind::EngineOut, component);
            ev.index = static_cast<std::uint32_t>(std::max(c.engine, 0));
            out.push_back(ev);
            break;
        }
        case K::ControlLost: {
            const int n = model.failChannel(c.channel);
            if (n == 0) LOG_WARN("session") << e.info.name << ": no actuator of its '" << c.channel << "' channel to fail";
            out.push_back(engagementEvent(e, ipc::EngagementKind::ControlLost, c.channel));
            break;
        }
        case K::CrewLost:
            e.crewLost = true;
            out.push_back(engagementEvent(e, ipc::EngagementKind::CrewLost, component));
            break;
        case K::Separated: { // (the blast's impulse broke its root at once)
            Thrown thrown;
            if (hasApplicationCg) thrown.sharedCgFromOriginBodyM=v3(applicationCg);
            const auto J = currentBody(sectionImpulse[static_cast<std::size_t>(c.section)]);
            thrown.impulseBody[0] = J.x, thrown.impulseBody[1] = J.y, thrown.impulseBody[2] = J.z;
            if (std::isfinite(hitKg) && hitKg > 0.0)
                for (int k = 0; k < 3; ++k) thrown.sharedBody[k] = (&currentImpulse.x)[k] / hitKg;
            for (int k=0;k<3;++k) thrown.sharedAngularBody[k]=afterImpulse.angularRateBodyRadS[k]-currentState.angularRateBodyRadS[k];
            separatedAt(e, c.section, nullptr, &thrown, &out);
            ++newlySeparated;
            break;
        }
        case K::PanelTorn: {
            ++panelsTorn;
            auto ev = engagementEvent(e, ipc::EngagementKind::PanelTorn, a.sections[static_cast<std::size_t>(c.section)].name);
            ev.index = static_cast<std::uint32_t>(c.panel);
            out.push_back(ev);
            break;
        }
        default:
            break;
        }
    }
    // VIS-M11b: High-energy turbine case perforation ignites hot fuel/oil feed lines in LightweightDebris mode
    // using the independent destructionRng stream (preserving damageRng bit-identity for LegacyCompatible).
    if (destructionMode_ == DestructionModeV1::LightweightDebris && !e.destruction.engineFireActive &&
        killedEngineComp >= 0 && killedEngineEnergyJ >= 12000.0 &&
        static_cast<std::size_t>(killedEngineComp) < a.components.size()) {
        const double pIgnite = std::clamp(0.45 + (killedEngineEnergyJ - 12000.0) / 45000.0, 0.45, 0.88);
        if (e.destructionRng.uniform() < pIgnite) {
            const auto& comp = a.components[static_cast<std::size_t>(killedEngineComp)];
            auto ev = engagementEvent(e, ipc::EngagementKind::Fire, comp.name);
            const auto point = ms::weapon::materialPoint(s, v3(cg), comp.centre);
            if (point.valid) {
                for (int k = 0; k < 3; ++k) {
                    ev.positionEcef[k] = (&point.position.x)[k];
                    ev.velocityEcef[k] = (&point.velocity.x)[k];
                }
            }
            const double rate = std::clamp(0.45 + killedEngineEnergyJ / 120000.0, 0.45, 0.78);
            ev.amountKg = 0.0; // streaming turbine fire, never a fake spherical explosion fireball
            ev.rateKgS = rate;
            ev.massKg = rate;
            e.destruction.engineFireActive = true;
            e.destruction.engineFireSection = comp.section;
            e.destruction.engineFireRateKgS = rate;
            e.engineFireComponent = comp.name;
            e.engineFireElapsedS = 0.0;
            out.push_back(ev);
        }
    }
    evaluateEntryDestruction(e, &impact, pressurePa, newlySeparated, 0.0, &out);
    // VIS-M11b: Non-catastrophic fragment hits emit grade-scaled localized sparks/tiny flakes at the struck location
    // and immediately publish un-ignited kerosene fuel-mist leak trails for Grade 1 holed tanks.
    if (destructionMode_ == DestructionModeV1::LightweightDebris && impact.fragmentsStriking > 0 && !e.destruction.hullRetired) {
        ms::damage::V3 hitPosSum{};
        double hitWeight = 0.0;
        for (const auto& ch : impact.components) {
            if (ch.hits > 0 && ch.component >= 0 && static_cast<std::size_t>(ch.component) < a.components.size()) {
                const double w = static_cast<double>(ch.hits) * 2.0;
                hitPosSum += a.components[static_cast<std::size_t>(ch.component)].centre * w;
                hitWeight += w;
            }
        }
        for (const auto& ph : impact.panels) {
            if (ph.hits > 0 && ph.panel >= 0 && static_cast<std::size_t>(ph.panel) < a.panels.size()) {
                const double w = static_cast<double>(ph.hits);
                hitPosSum += a.panels[static_cast<std::size_t>(ph.panel)].middle() * w;
                hitWeight += w;
            }
        }
        const ms::damage::V3 hitBody = hitWeight > 0.0 ? (hitPosSum * (1.0 / hitWeight)) : (impact.fromBody * 2.0);
        const auto hitPt = ms::weapon::materialPoint(s, v3(cg), hitBody);
        if (hitPt.valid) {
            const ms::damage::V3 exitEcef = rotate(s, ms::damage::normalized(hitBody - burstBody));
            const AirframeScale hbScale = computeAirframeScale(&a, model, hitKg);
            HitBurstSpawn hb;
            hb.ownerVehicleId = e.info.id;
            hb.positionEcef[0] = hitPt.position.x; hb.positionEcef[1] = hitPt.position.y; hb.positionEcef[2] = hitPt.position.z;
            hb.velocityEcef[0] = hitPt.velocity.x; hb.velocityEcef[1] = hitPt.velocity.y; hb.velocityEcef[2] = hitPt.velocity.z;
            hb.exitDirEcef[0] = exitEcef.x; hb.exitDirEcef[1] = exitEcef.y; hb.exitDirEcef[2] = exitEcef.z;
            hb.sizeScale = hbScale.sizeScale;
            hb.fragmentsStriking = impact.fragmentsStriking;
            hb.panelsTorn = panelsTorn;
            hb.grade = e.destruction.grade;
            hb.fiery = e.destruction.grade >= ms::damage::DamageGrade::FireAndStall;
            hb.isGunHit = isGunSource;
            debrisField_.spawnHitBurst(hb, debrisRng_);
        }
        // Emit initial un-ignited fuel-mist trail for perforated tanks that did not ignite.
        for (const auto& [tankIdx, tankState] : e.damage->tanks()) {
            if (tankState.burning || !(tankState.holeM2 > 0.0)) continue;
            if (tankIdx < 0 || static_cast<std::size_t>(tankIdx) >= f.tankKg.size()) continue;
            const double kg = f.tankKg[static_cast<std::size_t>(tankIdx)];
            const double leak = e.damage->leakKgS(tankIdx, kg, s.loadFactor, f.dynamicPressurePa);
            if (!(leak > 0.02)) continue;
            const int compIdx = tankState.component;
            if (compIdx < 0 || static_cast<std::size_t>(compIdx) >= a.components.size()) continue;
            const auto& comp = a.components[static_cast<std::size_t>(compIdx)];
            auto ev = engagementEvent(e, ipc::EngagementKind::Fire, comp.name);
            const auto pt = ms::weapon::materialPoint(s, v3(cg), comp.centre);
            if (pt.valid) {
                for (int k = 0; k < 3; ++k) {
                    ev.positionEcef[k] = (&pt.position.x)[k];
                    ev.velocityEcef[k] = (&pt.velocity.x)[k];
                }
            }
            ev.amountKg = 0.0;
            ev.rateKgS = 0.0; // un-ignited: pure white kerosene mist!
            ev.massKg = leak;
            e.leakMistRates[tankIdx] = leak;
            out.push_back(ev);
        }
    }
    pool_->refreshState(e.slot);
    // Optional read-only native application witness. Its phase is post-apply,
    // not an assumed pre-release label; an actual release event/serial proves
    // ordering in the referee fixture. No RNG, integration, delivery or consume.
    traceExistingEffect(d.store,d.weapon,[&] {
        sim::VehicleState observed;model.state(observed);
        double observedCg[3];const bool cgAvailable=model.cgFromOriginBodyM(observedCg);
        const auto array=[](const double* values,std::size_t count)->core::Json {
            core::Json result=core::Json::Array{};
            for(std::size_t i=0;i<count;++i) {
                if(!std::isfinite(values[i]))return nullptr;
                result.push(values[i]);
            }
            return result;
        };
        auto position=array(observed.positionEcef,3),velocity=array(observed.velocityNedMs,3);
        auto bodyVelocity=array(observed.velocityBodyMs,3),omega=array(observed.angularRateBodyRadS,3);
        auto euler=array(observed.eulerRad,3),rotation=array(observed.rotationBodyToEcef,9);
        const bool poseAvailable=!position.isNull()&&!velocity.isNull()&&!bodyVelocity.isNull()&&
            !omega.isNull()&&!euler.isNull()&&!rotation.isNull();
        auto observedCgJson=cgAvailable?array(observedCg,3):core::Json(nullptr);
        const auto observedEnergy=model.energy();
        const double mass=observedEnergy.massKg;const bool massAvailable=std::isfinite(mass)&&mass>0;
        double rawCachedNed[3]{};bool rawCachedNedAvailable=true;
        const char* rawPaths[]={"velocities/v-north-fps","velocities/v-east-fps","velocities/v-down-fps"};
        for(unsigned i=0;i<3;++i) {
            const auto property=model.property(rawPaths[i]);
            if(!property.valid()) {rawCachedNedAvailable=false;continue;}
            rawCachedNed[i]=property.get()*.3048;
            if(!std::isfinite(rawCachedNed[i]))rawCachedNedAvailable=false;
        }
        return core::Json::Object{{"kind","response_application"},{"phase","native_post_apply"},
            {"association_scope","whole_recipient_application_not_independent_source_work"},
            {"world_time_s",simTime_},{"model_time_s",std::isfinite(observed.simTime)?core::Json(observed.simTime):core::Json(nullptr)},
            {"velocity_ned_source","native_VehicleState.velocityNedMs"},{"velocity_body_source","native_VehicleState.velocityBodyMs"},
            {"raw_native_cache_ned_source","native_velocities_v_north_east_down_fps_properties"},
            {"raw_native_cache_ned_available",rawCachedNedAvailable},
            {"raw_native_cache_ned_ms",rawCachedNedAvailable?array(rawCachedNed,3):core::Json(nullptr)},
            {"generation",std::to_string(sourceGeneration)},
            {"target",std::to_string(e.info.id)},{"target_generation",std::to_string(e.info.generation)},
            {"next_combat_serial",std::to_string(nextCombatSerial_)},
            {"pose_available",poseAvailable},{"cg_available",!observedCgJson.isNull()},{"mass_available",massAvailable},
            {"position_ecef_m",std::move(position)},{"velocity_ned_ms",std::move(velocity)},
            {"velocity_body_ms",std::move(bodyVelocity)},{"angular_rate_body_rad_s",std::move(omega)},
            {"euler_rad",std::move(euler)},{"body_to_ecef",std::move(rotation)},
            {"cg_from_origin_body_m",std::move(observedCgJson)},{"mass_kg",massAvailable?core::Json(mass):core::Json(nullptr)},
            // Already-captured native C values from the unchanged impulse path;
            // no extra flight or counterfactual simulation is invoked.
            {"pre_impulse_velocity_ned_ms",array(currentState.velocityNedMs,3)},
            {"pre_impulse_velocity_body_ms",array(currentState.velocityBodyMs,3)},
            {"pre_impulse_angular_rate_body_rad_s",array(currentState.angularRateBodyRadS,3)},
            {"pre_impulse_euler_rad",array(currentState.eulerRad,3)},
            {"post_impulse_velocity_ned_ms",array(afterImpulse.velocityNedMs,3)},
            {"post_impulse_angular_rate_body_rad_s",array(afterImpulse.angularRateBodyRadS,3)},
            {"application_cg_from_origin_body_m",hasApplicationCg?array(applicationCg,3):core::Json(nullptr)},
            {"current_native_tank_fuel_kg",std::isfinite(observedEnergy.fuelKg)?core::Json(observedEnergy.fuelKg):core::Json(nullptr)},
            {"application_mass_kg",std::isfinite(hitKg)&&hitKg>0?core::Json(hitKg):core::Json(nullptr)}};
    });
    return out;
}

std::vector<ipc::EngagementEvent> World::detonate(const Detonation& d) { return detonateAt(d,nullptr); }

std::vector<ipc::EngagementEvent> World::detonateCapturedV1(const Detonation& d) {
    const auto* source=entry(d.weapon);
    if(!source||source->info.role!=ms::Role::Weapon||!std::isfinite(d.stepFraction)||d.stepFraction<0||d.stepFraction>1||
       !ms::weapon::validMotionPath(source->engagementPath)||
       (source->warheadAdapter&&!dynamic_cast<const ms::damage::WarheadSceneExecutionV2*>(source->warheadAdapter.get()))) {
        LOG_WARN("session") << "captured detonation requires a live scene-capable weapon and captured native fraction";return {};
    }
    return detonateAt(d,nullptr,true);
}

std::vector<ipc::EngagementEvent> World::detonateAt(const Detonation& d, const ContactTransfer* contact,bool causalRequested) {
    std::vector<ipc::EngagementEvent> out;
    if (storeCards_.empty()) {
        std::vector<std::string> errors;
        if (const auto library = io::AssetResolver{}.find("stores")) {
            storeCards_ = ms::readStoreLibrary(*library, errors);
            for (const auto& [id,card]:storeCards_) {
                std::string error;
                if (!bindPayloadProfile(card,*library,error)) errors.push_back(id+": "+error);
            }
        }
        for (const auto& error : errors) LOG_WARN("session") << "stores: " << error;
    }
    const auto card = storeCards_.find(d.store);
    const Entry* weapon = entry(d.weapon);
    std::unique_ptr<ms::damage::WarheadAdapter> scriptedAdapter;
    const ms::damage::WarheadAdapter* adapter=weapon && weapon->origin.store==d.store ? weapon->warheadAdapter.get() : nullptr;
    if (!adapter && card!=storeCards_.end()) {
        std::string error;
        const auto profile=payloadProfile(*card->second,error);
        if (!profile) {LOG_WARN("session") << "detonate component profile: " << error;return out;}
        if (profile->explicitProfile()) {
            ms::components::ProviderContextV1 context{*card->second,*profile,{},std::nullopt};
            scriptedAdapter=payloadProviders_.warhead.create(*profile->find("warhead"),context,error);
            if (!scriptedAdapter) {LOG_WARN("session") << "detonate component selection: " << error;return out;}
            adapter=scriptedAdapter.get();
        }
    }
    const auto warhead = adapter ? std::optional<ms::damage::Warhead>{adapter->model()}
        : card == storeCards_.end() ? std::nullopt : ms::damage::warheadOf(*card->second);
    if (!warhead) {
        LOG_WARN("session") << "detonate: '" << d.store << "' has no warhead on its card";
        return out;
    }
    ipc::EngagementEvent burst;
    burst.kind = static_cast<std::uint8_t>(ipc::EngagementKind::Detonation);
    burst.slot = weapon ? static_cast<std::uint32_t>(weapon->slot) : 0u;
    burst.simTime = simTime_;
    for (int k = 0; k < 3; ++k) burst.positionEcef[k] = d.positionEcef[k], burst.velocityEcef[k] = d.velocityEcef[k];
    burst.amountKg = warhead->tntKg, burst.massKg = warhead->totalKg;
    std::snprintf(burst.name, sizeof burst.name, "%s", d.store.c_str());
    const std::size_t burstAt = out.size();
    out.push_back(burst);
    double nearest = std::numeric_limits<double>::infinity();

    ms::damage::Burst b;
    b.at = v3(d.positionEcef), b.velocity = v3(d.velocityEcef), b.axis = v3(d.axisEcef);
    if (weapon && std::isfinite(d.stepFraction))
        if (const auto point=weaponPointAt(*weapon,std::clamp(d.stepFraction,0.0,1.0)*options_.dt*options_.frameSkip,
                                         weapon->burstFromOriginBodyM))
            b.angularVelocityEcef={point->angularVelocity.x,point->angularVelocity.y,point->angularVelocity.z};
    const auto liveStates = pool_->states();
    std::vector<sim::VehicleState> states(liveStates.begin(), liveStates.end());
    if (std::isfinite(d.stepFraction)) {
        const double f=std::clamp(d.stepFraction,0.0,1.0);
        for(std::size_t slot=0;slot<states.size() && slot<stepStates_.size();++slot) {
            const auto* e=entries_[slot].get();
            if (e && ms::weapon::validMotionPath(e->engagementPath))
                states[slot]=engagementStateAt(*e,f*options_.dt*options_.frameSkip);
        }
    }
    struct DamageSnapshot {
        Entry* entry=nullptr;
        sim::VehicleState state;
        std::array<double,3> cg{};
        ms::damage::Target target;
    };
    const auto* sceneProvider=dynamic_cast<const ms::damage::WarheadSceneExecutionV2*>(adapter);
    const bool sharedScene=!adapter||sceneProvider;
    const bool causal=causalRequested&&sharedScene&&weapon&&weapon->info.role==ms::Role::Weapon&&std::isfinite(d.stepFraction);
    std::vector<DamageSnapshot> capturedVictims;
    std::vector<ms::damage::SceneVictimV1> sceneVictims;
    std::vector<ms::damage::SceneLiquidOnlyVictimV2> liquidOnlyVictims;
    std::vector<ms::damage::SceneLiquidOnlyWorkV2> liquidOnlyWork;
    ms::damage::SceneLiquidInputsV1 liquids;
    // Freeze the entire eligible set before any impulse/structural consequence
    // can create another body or remove geometry from the existing scene.
    for (std::size_t slot = 0; slot < states.size(); ++slot) {
        Entry* e = entries_[slot].get();
        if (!e || e == weapon || (e->info.role!=ms::Role::Aircraft&&e->info.role!=ms::Role::Debris)) continue;
        const auto af = airframes_.find(e->info.aircraft);
        const bool unsectioned=af==airframes_.end()&&sharedScene&&e->liquidMaterials&&!e->liquidMaterials->tanks.empty();
        if(af==airframes_.end()&&!unsectioned)continue;
        const sim::VehicleState& s = states[slot];
        const ms::damage::V3 at = v3(s.positionEcef);
        const double miss = ms::damage::length(b.at - at);
        // Retained external assess adapters keep their original dispatch
        // radius. A shared finite flight field uses actual material paths;
        // distance from its birth position is not a physical broad phase.
        if (!std::isfinite(miss)||(!sharedScene&&!(miss < kDamageReachM))) continue;
        auto& model = pool_->vehicle(slot);
        if(!unsectioned&&!ensureDamage(*e))continue;
        ms::damage::Target t;
        const double* R = s.rotationBodyToEcef;
        for (std::size_t k = 0; k < 3; ++k) t.bodyToEcef[k] = {R[k], R[3 + k], R[6 + k]};
        // (its model's origin, which its airframe's places are from: the state is at its CG)
        double cg[3];
        const bool liveCg=model.cgFromOriginBodyM(cg);
        // Reconstruct attached geometry and its impulse lever at the same
        // captured epoch as the encounter pose. Only a burst without an
        // explicit historical fraction requests the current native CG.
        if (std::isfinite(d.stepFraction)) {
            const auto captured=engagementCgAt(*e,std::clamp(d.stepFraction,0.0,1.0)*options_.dt*options_.frameSkip);
            if (!captured) {LOG_WARN("session") << "damage encounter CG unavailable for " << e->info.name;continue;}
            cg[0]=captured->x; cg[1]=captured->y; cg[2]=captured->z;
        } else if (!liveCg) continue;
        t.at = at - ms::damage::V3{R[0] * cg[0] + R[1] * cg[1] + R[2] * cg[2], R[3] * cg[0] + R[4] * cg[1] + R[5] * cg[2],
                                   R[6] * cg[0] + R[7] * cg[1] + R[8] * cg[2]};
        for (int r = 0; r < 3; ++r)
            (&t.velocity.x)[r] = R[3 * r] * s.velocityBodyMs[0] + R[3 * r + 1] * s.velocityBodyMs[1] + R[3 * r + 2] * s.velocityBodyMs[2];
        if (warhead->modelVersion==1 || warhead->modelVersion==2) {
            const auto origin=ms::weapon::materialPoint(s,v3(cg),{});
            if (!origin.valid) continue;
            t.at=origin.position; t.velocity=origin.velocity;
        }
        const auto matter=std::isfinite(d.stepFraction)
            ? engagementMatterAt(*e,std::clamp(d.stepFraction,0.0,1.0)*options_.dt*options_.frameSkip) : captureMatter(*e,model);
        if (!matter) { LOG_WARN("session") << "damage encounter atmosphere unavailable for " << e->info.name; continue; }
        t.airPressurePa=matter->pressurePa; t.airTemperatureK=matter->temperatureK; t.airDensity=matter->densityKgM3;
        t.angularVelocityEcef=rotate(s,v3(s.angularRateBodyRadS));
        std::string materialError;
        if(unsectioned) {
            if((!causal||liquidMaterialDiagnosticStateV1_)&&!appendUnsectionedLiquidMaterialV2(*e,s,*matter,liquids,materialError)) {
                LOG_WARN("session") << "standalone liquid material refused for " << e->info.name << ": " << materialError;return out;
            }
            liquidOnlyVictims.push_back({e->info.id,e->info.generation,t,{}});
        } else {
            const auto attached=e->damage->attachedGeometry();
            if(sharedScene&&(!causal||liquidMaterialDiagnosticStateV1_)&&!appendLiquidMaterialV1(*e,s,*matter,attached,liquids,materialError)) {
                LOG_WARN("session") << "damage encounter liquid material refused for " << e->info.name << ": " << materialError;return out;
            }
            sceneVictims.push_back({e->info.id,attached,t,e->info.generation});
        }
        capturedVictims.push_back({e,s,{cg[0],cg[1],cg[2]},t});
        if (miss < nearest) nearest = miss, out[burstAt].target = static_cast<std::uint32_t>(slot) + 1;
    }
    if(causalRequested&&!sharedScene) {LOG_WARN("session") << "selected warhead provider has no causal scene capability";return {};}
    ms::damage::SceneAssessmentV1 assessment;
    if(sharedScene&&(!capturedVictims.empty()||causal)) {
        const auto ordinal=d.weapon?static_cast<std::uint64_t>(d.weapon):++scriptedDetonationSequence_;
        auto fragmentRng=Rng::forVehicle(options_.seed,kFragmentStream,ordinal);
        const auto field=sceneProvider?sceneProvider->emitScene(b,fragmentRng):ms::damage::emitFragmentFieldV1(*warhead,b,fragmentRng);
        ms::damage::SceneEnvironmentV1 environment;
        const auto closest=std::min_element(capturedVictims.begin(),capturedVictims.end(),[&](const auto& left,const auto& right) {
            const double a=ms::damage::length(left.target.at-b.at),c=ms::damage::length(right.target.at-b.at);
            return a<c||(a==c&&left.entry->info.id<right.entry->info.id);
        });
        // Scripted bursts have no native projectile atmosphere. Use the nearest
        // captured recipient's local native air as the declared frozen field.
        if(closest!=capturedVictims.end())environment.airDensity=closest->target.airDensity;
        if(weapon) {
            const auto matter=std::isfinite(d.stepFraction)?engagementMatterAt(*weapon,std::clamp(d.stepFraction,0.0,1.0)*options_.dt*options_.frameSkip):
                captureMatter(*weapon,pool_->vehicle(weapon->slot));
            if(matter)environment.airDensity=matter->densityKgM3;
        }
        const auto atmosphereSlot=weapon?weapon->slot:closest->entry->slot;
        if(const auto* source=dynamic_cast<const sim::NativePositionSourceV1*>(&pool_->vehicle(atmosphereSlot))) {
            sim::NativePositionV1 position;
            if(source->nativePositionV1(d.positionEcef,position)) {
                const double direction=units::degreesToRadians(environment_.windDirectionDeg);
                const double north=-environment_.windSpeedMs*std::cos(direction),east=-environment_.windSpeedMs*std::sin(direction);
                const double sl=std::sin(position.latitudeRad),cl=std::cos(position.latitudeRad),so=std::sin(position.longitudeRad),co=std::cos(position.longitudeRad);
                environment.airVelocity={-north*sl*co-east*so,-north*sl*so+east*co,north*cl};
                environment.gravityEcef={-kG*cl*co,-kG*cl*so,-kG*sl};
            }
        }
        if(causal) {
            if(!field.valid) {LOG_WARN("session") << "detonate: causal physical fragment source refused " << d.store;return out;}
            if(!damageContinuation_)damageContinuation_=std::make_shared<WorldDamageContinuationV1>();
            WorldDamageContinuationV1::Pending pending;
            pending.source=d;pending.correlation=weapon->origin;
            pending.sourceStreamSlot=static_cast<std::uint32_t>(weapon->slot);
            pending.sourceGeneration=weapon->info.generation;
            if(options_.publish)pending.diagnosticName=weapon->info.name;
            pending.diagnosticExplosiveKg=warhead->explosiveKg;
            pending.diagnosticTopology=static_cast<std::uint32_t>(warhead->fragmentSource);
            pending.correlation.id=weapon->info.id;pending.correlation.launcher=weapon->info.launcher;
            pending.correlation.store=d.store;pending.field=field;pending.environment=environment;
            const double dt=options_.dt*options_.frameSkip;
            pending.sampleTimeS=simTime_-dt*(1-std::clamp(d.stepFraction,0.0,1.0));
            pending.creationBoundaryS=simTime_;pending.lifetimeS=environment.maxFlightTimeS;

            traceExistingEffect(d.store,d.weapon,[&] {
                if(field.projectiles.size()>8192)throw std::runtime_error("effect observer source budget exhausted; observation incomplete");
                core::Json particles=core::Json::Array{},targets=core::Json::Array{},zones=core::Json::Array{},fuze;
                for(const auto& p:field.projectiles)particles.push(effectParticle(p));
                for(const auto& c:capturedVictims) {
                    auto row=effectTarget(c.target);row.set("identity",std::to_string(c.entry->info.id));
                    row.set("generation",std::to_string(c.entry->info.generation));row.set("native_model",c.entry->info.aircraft);
                    row.set("captured_cg_body_m",effectVector(v3(c.cg.data())));row.set("captured_cg_ecef_m",effectVector(v3(c.state.positionEcef)));
                    const auto g=std::find_if(sceneVictims.begin(),sceneVictims.end(),[&](const auto& v){return v.identity==c.entry->info.id;});
                    if(g!=sceneVictims.end())row.set("geometry",effectGeometry(g->geometry));
                    targets.push(std::move(row));
                }
                for(const auto& z:warhead->zones)zones.push(core::Json::Array{z.fromDeg,z.toDeg,z.share});
                if(weapon->fuzeAdapter) {
                    const auto& f=weapon->fuzeAdapter->spec();
                    fuze=core::Json::Object{{"implementation",std::string(weapon->fuzeAdapter->implementationId())},
                        {"model_version",static_cast<int>(f.fuzeModelVersion)},{"algorithm",static_cast<int>(f.fuzeAlgorithm)},
                        {"radius_m",f.fuzeM},{"arming_s",f.armingS},{"life_s",f.lifeS},{"delay_s",f.fuzeDelayS},
                        {"authored_station_structural_m",f.fuzeStationStructuralM?effectVector({f.fuzeStationStructuralM->x,f.fuzeStationStructuralM->y,f.fuzeStationStructuralM->z}):core::Json()}};
                }
                return core::Json::Object{{"kind","source"},{"generation",std::to_string(pending.sourceGeneration)},
                    {"world_time_s",simTime_},{"burst_time_s",pending.sampleTimeS},{"step_fraction",d.stepFraction},
                    {"outer_dt_s",dt},{"launch_time_s",weapon->info.launchTimeS},{"fuze",std::move(fuze)},
                    {"warhead_implementation",adapter?std::string(adapter->implementationId()):std::string("native.direct")},
                    {"warhead_model_version",static_cast<int>(warhead->modelVersion)},{"fragment_source",static_cast<int>(warhead->fragmentSource)},
                    {"warhead_kind",warhead->kind==ms::damage::Warhead::Kind::Rod?"rod":"fragmentation"},
                    {"case_kg",warhead->caseKg},{"charge_kg",warhead->explosiveKg},{"tnt_kg",warhead->tntKg},
                    {"case_diameter_m",warhead->diameterM},{"case_length_m",warhead->lengthM},{"case_thickness_m",warhead->caseThicknessM},
                    {"source_speed_ms",warhead->speedMs},{"fragment_area_m2",warhead->fragmentAreaM2},{"zones",std::move(zones)},
                    {"authored_warhead_station_structural_m",warhead->stationStructuralM?effectVector(*warhead->stationStructuralM):core::Json()},
                    {"sensor_from_origin_body_m",weapon->fuzeFromOriginBodyM?effectVector(*weapon->fuzeFromOriginBodyM):core::Json()},
                    {"burst_from_origin_body_m",weapon->burstFromOriginBodyM?effectVector(*weapon->burstFromOriginBodyM):core::Json()},
                    {"burst_at_ecef_m",effectVector(b.at)},{"burst_velocity_ecef_ms",effectVector(b.velocity)},
                    {"burst_axis_ecef",effectVector(b.axis)},{"burst_angular_velocity_ecef_rad_s",effectVector(b.angularVelocityEcef)},
                    {"air_density_kg_m3",environment.airDensity},{"air_velocity_ecef_ms",effectVector(environment.airVelocity)},
                    {"gravity_ecef_ms2",effectVector(environment.gravityEcef)},{"max_native_substep_s",environment.maxSubstepS},
                    {"field_lifetime_s",pending.lifetimeS},{"field_valid",field.valid},{"field_apply_blast",field.applyBlast},{"field_age_s",field.ageS},{"field_emitted_count",std::to_string(field.emittedCount)},{"particles",std::move(particles)},{"targets",std::move(targets)}};
            });

            captureWeaponFragmentDiagnosticsV1(d.weapon,pending.sourceGeneration,field,pending.sampleTimeS,
                pending.sampleTimeS,pending.diagnosticName,d.store,pending.diagnosticExplosiveKg,pending.diagnosticTopology);
            const double carrierSampleTimeS=pending.sampleTimeS;
            const double carrierLifetimeS=pending.lifetimeS;
            damageContinuation_->pending.push_back(std::move(pending));
            if (destructionMode_ == DestructionModeV1::LightweightDebris)
                evaluateUnsectionedDetonationTargets(d, *warhead, b.at, states, weapon, out);
            for(const auto& event:out)engage(event); // The burst is published once; future hits are not.
            if(contact) {
                // Direct armed body-contact: if the residual non-warhead carrier
                // perforates the victim's entry skin at TOI via THOR, propagate
                // it through the native material/liquid/component solver instead
                // of double-counting a non-perforating rigid-wall bounce impulse.
                // Otherwise retain the rigid-body contact impulse path.
                bool carrierAdmitted=false;
                if(weapon&&card!=storeCards_.end()) {
                    if(const auto* victimEntry=entry(contact->victim)) {
                        const double contactOffset=std::clamp(contact->fraction,0.0,1.0)*dt;
                        if(const auto weaponMatterToi=engagementMatterAt(*weapon,contactOffset)) {
                            const auto weaponStateToi=engagementStateAt(*weapon,contactOffset);
                            const auto victimStateToi=engagementStateAt(*victimEntry,contactOffset);
                            double entrySkinM=0.0;
                            if(const auto victimFrame=airframes_.find(victimEntry->info.aircraft);
                               victimFrame!=airframes_.end()&&victimFrame->second)
                                entrySkinM=victimFrame->second->skinThicknessM(contact->section);
                            ms::damage::CarrierTraversalInputV1 carrierInput;
                            carrierInput.contactPointEcef=contact->pointEcef;
                            carrierInput.contactNormalEcef=contact->normalEcef;
                            carrierInput.weaponVelocityEcef=rotate(weaponStateToi,v3(weaponStateToi.velocityBodyMs));
                            carrierInput.victimVelocityEcef=rotate(victimStateToi,v3(victimStateToi.velocityBodyMs));
                            carrierInput.weaponAxisEcef=rotate(weaponStateToi,{1.0,0.0,0.0});
                            carrierInput.weaponImpulseEcef={0.0,0.0,0.0};
                            carrierInput.weaponMassToiKg=weaponMatterToi->rigid.massKg;
                            carrierInput.warheadTotalKg=warhead->totalKg;
                            carrierInput.bodyDiameterM=card->second->value("diameter_m",0.0);
                            carrierInput.entrySkinThicknessM=entrySkinM;
                            carrierInput.bodyCd=1.3;
                            const auto carrierField=ms::damage::buildContactCarrierFieldV1(carrierInput);
                            if(carrierField.valid) {
                                WorldDamageContinuationV1::Pending carrierPending;
                                carrierPending.source=d;carrierPending.correlation=weapon->origin;
                                carrierPending.sourceStreamSlot=static_cast<std::uint32_t>(weapon->slot);
                                carrierPending.sourceGeneration=weapon->info.generation;
                                if(options_.publish)carrierPending.diagnosticName=weapon->info.name;
                                carrierPending.diagnosticExplosiveKg=0.0;carrierPending.diagnosticTopology=0u;
                                carrierPending.correlation.id=weapon->info.id;carrierPending.correlation.launcher=weapon->info.launcher;
                                carrierPending.correlation.store=d.store;carrierPending.field=carrierField;
                                carrierPending.environment=environment;carrierPending.sampleTimeS=carrierSampleTimeS;
                                carrierPending.creationBoundaryS=simTime_;carrierPending.lifetimeS=carrierLifetimeS;
                                carrierPending.carrierTraversal=true;
                                damageContinuation_->pending.push_back(std::move(carrierPending));
                                carrierAdmitted=true;
                            }
                        }
                    }
                }
                if(!carrierAdmitted)if(auto* live=entry(d.weapon))contactDamage(*live,*contact);
            }
            return out;
        }
        if(liquids.recipients.empty())assessment=ms::damage::assessSceneV1(field,sceneVictims,environment);
        else {
            auto combined=ms::damage::assessSceneLiquidsV2(field,sceneVictims,liquidOnlyVictims,environment,liquids);
            assessment=std::move(combined.scene);liquidOnlyWork=std::move(combined.liquidOnlyWork);
        }
        if(!assessment.valid) {LOG_WARN("session") << "detonate: shared physical fragment assessment refused " << d.store;return out;}
        // The synchronous diagnostic retains the actual emitted source at
        // birth; its future assessed positions are not published as present.
        if(weapon&&weapon->info.role==ms::Role::Weapon) {
            const double epoch=std::isfinite(d.stepFraction)?simTime_-options_.dt*options_.frameSkip*(1-std::clamp(d.stepFraction,0.,1.)):simTime_;
            captureWeaponFragmentDiagnosticsV1(d.weapon,weapon->info.generation,field,epoch,epoch,
                weapon->info.name,d.store,warhead->explosiveKg,static_cast<std::uint32_t>(warhead->fragmentSource));
        }
    }
    for(const auto& captured:capturedVictims) {
        Entry* e=captured.entry;
        if(!e){LOG_WARN("session") << "damage consequence has no captured recipient";continue;}
        const auto& s=captured.state;const double* cg=captured.cg.data();const auto& t=captured.target;
        const auto af=airframes_.find(e->info.aircraft);
        if(af==airframes_.end()||!af->second) {
            if(sharedScene) {
                const auto row=std::find_if(assessment.victims.begin(),assessment.victims.end(),[&](const auto& value){return value.identity==e->info.id;});
                if(row!=assessment.victims.end()) {
                    captureLiquidAssessmentV1(*e,row->impact,d.weapon,weapon?weapon->info.generation:0,liquidOnlyWork,assessment.continuation);
                    const auto changes=applyDamage(*e,d,row->impact,s,cg,t.airPressurePa,{},true,true);
                    out.insert(out.end(),changes.begin(),changes.end());
                }
            }
            continue;
        }
        // applyDamage may create a first piece type and rehash airframes_.
        // Retain the actual shared frame, not an iterator across that call.
        const auto frame=af->second;
        ms::damage::Impact impact;
        if(sharedScene) {
            const auto row=std::find_if(assessment.victims.begin(),assessment.victims.end(),[&](const auto& value){return value.identity==e->info.id;});
            if(row==assessment.victims.end())continue;
            impact=row->impact;
        } else {
            // Existing external adapters retain their explicitly supplied assess
            // behavior; absence of the additive capability never selects a
            // different native physical model behind their vtable.
            impact=adapter->assess(b,e->damage->attachedGeometry(),t,e->damageRng);
        }
        std::vector<ms::damage::VehicleDamage::PointImpulse> contactLoads;
        if (contact && contact->victim==e->info.id) {
            const auto j=unrotate(s,contact->impulseEcef);
            impact.impulseBody+=j;
            impact.angularImpulseBody+=ms::damage::cross(contact->pointBody,j);
            contactLoads.push_back({contact->section,contact->pointBody,j});
        }
        const bool liquidAware=sharedScene&&std::any_of(liquids.recipients.begin(),liquids.recipients.end(),
            [&](const auto& value){return value.identity==e->info.id;});
        captureLiquidAssessmentV1(*e,impact,d.weapon,weapon?weapon->info.generation:0,liquidOnlyWork,assessment.continuation);
        const auto changes=applyDamage(*e,d,impact,s,cg,t.airPressurePa,contactLoads,sharedScene,liquidAware);
        out.insert(out.end(),changes.begin(),changes.end());
        LOG_INFO("session") << e->info.name << " hit by " << d.store << " at " << impact.missM << " m: " << impact.fragmentsStriking << " of "
                            << impact.fragmentsThrown << " fragments struck";
        for (std::size_t k = 0; k < frame->sections.size(); ++k)
            if (frame->sections[k].hasRoot)
                LOG_INFO("session") << "  its " << frame->sections[k].name << ": strength left " << e->damage->sections()[k].strength
                                    << ", the blast's and the fragments' kick " << e->damage->sections()[k].kick << " of it";
    }
    if (destructionMode_ == DestructionModeV1::LightweightDebris) {
        evaluateUnsectionedDetonationTargets(d, *warhead, b.at, states, weapon, out);
        // B-59 follow-up: surface / near-ground munition detonation spawns a persistent scorched blast crater,
        // ballistic ejecta, grounded burning embers, and Flow ground-colliding residual crater fire/smoke
        // (or hydrodynamic ocean geyser + foam collar over water).
        if (warhead->tntKg >= 0.5) {
            double lat = 0.0, lon = 0.0, altM = 0.0;
            ms::damage::geodetic(b.at, lat, lon, altM);
            const double groundH = ground_ ? ground_->heightAboveEllipsoidM(lat, lon) : 0.0;
            const double aglM = altM - groundH;
            const double blastReachM = std::max(18.0, 9.0 * std::cbrt(warhead->tntKg));
            if (std::isfinite(aglM) && aglM <= blastReachM) {
                const ms::damage::V3 up{std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat)};
                const ms::damage::V3 surfPos = b.at - up * aglM;
                const ms::damage::V3 normal = terrainNormalAt(lat, lon);
                ms::damage::SurfaceKind surface = ms::damage::SurfaceKind::Soil;
                if (impactSurfaceOverride_) {
                    surface = *impactSurfaceOverride_;
                } else if (terrain_ && ground_ && std::isfinite(groundH) && groundH <= 0.25) {
                    surface = ms::damage::SurfaceKind::Water;
                } else {
                    const double cosSlope = std::clamp(ms::damage::dot(normal, up), 0.0, 1.0);
                    if (cosSlope <= 0.92718385 || (ground_ && groundH >= 1800.0 && cosSlope <= 0.9781476)) {
                        surface = ms::damage::SurfaceKind::Rock;
                    }
                }
                MunitionCraterSpawn crater;
                crater.ownerVehicleId = d.weapon;
                crater.positionEcef[0] = surfPos.x; crater.positionEcef[1] = surfPos.y; crater.positionEcef[2] = surfPos.z;
                crater.normalEcef[0] = normal.x; crater.normalEcef[1] = normal.y; crater.normalEcef[2] = normal.z;
                crater.incomingVelocityEcef[0] = d.velocityEcef[0];
                crater.incomingVelocityEcef[1] = d.velocityEcef[1];
                crater.incomingVelocityEcef[2] = d.velocityEcef[2];
                crater.tntKg = warhead->tntKg;
                crater.surface = surface;
                debrisField_.spawnMunitionCrater(crater, debrisRng_);

                if (surface != ms::damage::SurfaceKind::Water) {
                    ipc::EngagementEvent craterFire{};
                    craterFire.kind = static_cast<std::uint8_t>(ipc::EngagementKind::Fire);
                    craterFire.slot = weapon ? static_cast<std::uint32_t>(weapon->slot) : 0u;
                    craterFire.simTime = simTime_;
                    craterFire.positionEcef[0] = surfPos.x;
                    craterFire.positionEcef[1] = surfPos.y;
                    craterFire.positionEcef[2] = surfPos.z;
                    craterFire.normalEcef[0] = normal.x;
                    craterFire.normalEcef[1] = normal.y;
                    craterFire.normalEcef[2] = normal.z;
                    craterFire.amountKg = std::clamp(warhead->tntKg * 1.15, 8.0, 160.0);
                    craterFire.rateKgS = std::clamp(warhead->tntKg * 0.032, 0.45, 2.8);
                    std::snprintf(craterFire.name, sizeof craterFire.name, "crater");
                    out.push_back(craterFire);
                }
            }
        }
    }
    for (const auto& ev : out) engage(ev);
    retireDestroyedVehicles();
    return out;
}

bool World::pendingDetonationEffects() const noexcept {
    return damageContinuation_&&(!damageContinuation_->pending.empty()||!damageContinuation_->contacts.empty());
}

void World::advanceDetonationEffects() {
    if(!pendingDetonationEffects())return;
    for(const auto& queued:damageContinuation_->contacts)
        if(queued.boundaryS!=simTime_)
            throw std::runtime_error("mechanical contact queue crossed an uncommitted native boundary");
    if(damageContinuation_->contacts.empty()&&std::all_of(damageContinuation_->pending.begin(),damageContinuation_->pending.end(),
        [&](const auto& effect){return effect.lastPublicationS==simTime_;}))return;
    const double nativeDuration=options_.dt*options_.frameSkip;
    struct Snapshot {Entry* entry=nullptr;sim::VehicleState state;std::array<double,3> cg{};ms::damage::Target target;};
    auto& pending=damageContinuation_->pending;
    // Bound the journal by the actual finite cohort before moving any contact
    // or evaluating a field. Exhaustion refuses explicitly; nothing is dropped.
    std::vector<WorldDamageResponseV1> journal;
    const auto contacts=damageContinuation_->contacts.size();
    if(contacts>journal.max_size()||(!entries_.empty()&&pending.size()>(journal.max_size()-contacts)/entries_.size()))
        throw std::length_error("boundary damage journal exceeds native capacity");
    journal.reserve(contacts+pending.size()*entries_.size());
    for(const auto& contact:damageContinuation_->contacts)journal.push_back(contact);
    struct ContinuationUpdate {
        bool processed=false;std::optional<ms::damage::FragmentFieldV1> field;std::optional<double> capturedEpoch;
        std::optional<ms::damage::MaterialContactHistoryV3> materialContactsV3;
    };
    std::vector<ContinuationUpdate> continuationUpdates(pending.size());
    // Cache frozen liquid recipients per (vehicleId, sampleOffset) across
    // overlapping detonations at the same native step boundary when no
    // per-call diagnostic observer is active (0-ULP identical state).
    struct FrozenLiquidCacheEntry {
        bool valid=false;
        bool hasRecipient=false;
        ms::damage::SceneLiquidRecipientV1 recipient;
        std::string error;
    };
    std::map<std::pair<std::uint32_t,double>,FrozenLiquidCacheEntry> frozenLiquidCache;
    std::map<std::uint32_t,double> entryMaxRadiusCache;
    const char* traceEnv=std::getenv("FSIM_ENGAGEMENT_TRACE");
    const bool traceActive=traceEnv&&*traceEnv;
    const auto entryMaxRadius=[&](const Entry& e,bool unsectioned)->double {
        if(const auto it=entryMaxRadiusCache.find(e.info.id);it!=entryMaxRadiusCache.end())return it->second;
        double rad=0.0;
        if(!unsectioned&&e.damage) {
            const auto geom=e.damage->attachedGeometry();
            const auto& frame=geom.airframe();
            for(const auto index:geom.panelIndices()) {
                const auto& panel=frame.panels[index];
                if(panel.surface)for(const auto corner:panel.corners)rad=std::max(rad,ms::damage::length(corner)+std::abs(panel.thicknessM));
                else if(const auto* mesh=frame.contactGeometry?frame.contactGeometry->panel(index):nullptr)
                    for(const auto vertex:mesh->vertices)rad=std::max(rad,ms::damage::length(vertex));
                else rad=std::max(rad,ms::damage::length(panel.centre)+ms::damage::length(panel.half));
            }
            for(const auto index:geom.componentIndices()) {
                const auto& comp=frame.components[index];
                rad=std::max(rad,ms::damage::length(comp.centre)+ms::damage::length(comp.half));
            }
        }
        if(e.liquidMaterials) {
            for(const auto& cell:e.liquidMaterials->cells) {
                const auto lo=cell.bodyBounds.low-e.liquidOriginShiftBodyM;
                const auto hi=cell.bodyBounds.high-e.liquidOriginShiftBodyM;
                rad=std::max(rad,ms::damage::length({std::max(std::abs(lo.x),std::abs(hi.x)),
                    std::max(std::abs(lo.y),std::abs(hi.y)),std::max(std::abs(lo.z),std::abs(hi.z))}));
            }
        }
        return entryMaxRadiusCache[e.info.id]=rad;
    };
    for(std::size_t effectIndex=0;effectIndex<pending.size();++effectIndex) {
        auto& effect=pending[effectIndex];auto& update=continuationUpdates[effectIndex];
        if(effect.lastPublicationS==simTime_)continue;
        const double offset=effect.creationBoundaryS==simTime_?
            std::clamp(effect.source.stepFraction,0.0,1.0)*nativeDuration:0;
        const double duration=std::min(nativeDuration-offset,effect.lifetimeS-effect.field.ageS);
        update.processed=true;
        if(!(duration>0))continue;
        const double endOffset=std::min(nativeDuration,offset+duration);
        // Conservative per-projectile swept AABBs over [0, duration].
        // Using individual projectile boxes (rather than one hollow-shell AABB
        // over the entire expanding sphere) avoids false-positive liquid/skin
        // rebuilds once fragments have passed outward beyond an aircraft.
        struct ProjBox {ms::damage::V3 lo,hi;};
        std::vector<ProjBox> projBoxes;
        bool cloudBoundsValid=!effect.field.projectiles.empty();
        if(cloudBoundsValid) {
            projBoxes.reserve(effect.field.projectiles.size());
            const double gNorm=ms::damage::length(effect.environment.gravityEcef);
            const double airNorm=ms::damage::length(effect.environment.airVelocity);
            const double gravPad=0.5*gNorm*duration*duration+1.0;
            const auto makePointBounds=[&](ms::damage::V3 pt,ms::damage::V3 vel,ms::damage::V3& lo,ms::damage::V3& hi) {
                const double relV=ms::damage::length(vel-effect.environment.airVelocity);
                const double reach=(relV+airNorm+gNorm*duration)*duration+gravPad;
                if(!std::isfinite(pt.x)||!std::isfinite(pt.y)||!std::isfinite(pt.z)||!std::isfinite(reach)){cloudBoundsValid=false;return;}
                lo.x=std::min(lo.x,pt.x-reach);lo.y=std::min(lo.y,pt.y-reach);lo.z=std::min(lo.z,pt.z-reach);
                hi.x=std::max(hi.x,pt.x+reach);hi.y=std::max(hi.y,pt.y+reach);hi.z=std::max(hi.z,pt.z+reach);
            };
            for(const auto& p:effect.field.projectiles) {
                ms::damage::V3 lo{std::numeric_limits<double>::infinity(),std::numeric_limits<double>::infinity(),std::numeric_limits<double>::infinity()};
                ms::damage::V3 hi{-std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()};
                makePointBounds(p.at,p.velocity,lo,hi);
                if(p.segment)makePointBounds(p.end,p.endVelocity,lo,hi);
                if(!cloudBoundsValid)break;
                projBoxes.push_back({lo,hi});
            }
        }
        std::vector<Snapshot> snapshots;std::vector<ms::damage::SceneVictimV1> victims;
        std::vector<ms::damage::SceneLiquidOnlyVictimV2> liquidOnlyVictims;
        ms::damage::SceneLiquidInputsV1 liquids;
        bool materialAdmitted=true;
        // Borrowed Entry pointers exist only inside this serialized native
        // operation. The retained field owns immutable IDs/generations instead.
        for(auto& owned:entries_)if(auto* e=owned.get();e&&(e->info.role==ms::Role::Aircraft||e->info.role==ms::Role::Debris)) {
            const bool structural=ensureDamage(*e);
            const bool unsectioned=!structural&&e->liquidMaterials&&!e->liquidMaterials->tanks.empty();
            if(e->info.id==effect.correlation.id||(!structural&&!unsectioned)||!ms::weapon::validMotionPath(e->engagementPath)||
               e->engagementPath.front().offsetS>offset||e->engagementPath.back().offsetS<endOffset)continue;
            const auto initial=engagementStateAt(*e,offset);
            ms::damage::SceneLiquidOnlyVictimV2 victim{e->info.id,e->info.generation,{},{}};
            std::array<double,3> firstCg{};bool admitted=true;
            ms::damage::V3 vLow{std::numeric_limits<double>::infinity(),std::numeric_limits<double>::infinity(),std::numeric_limits<double>::infinity()};
            ms::damage::V3 vHigh{-std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()};
            for(double local=0;;local=std::min(duration,local+effect.environment.maxSubstepS)) {
                const double sampleOffset=local==duration?endOffset:offset+local;
                const auto state=engagementStateAt(*e,sampleOffset);
                const auto cg=engagementCgAt(*e,sampleOffset);const auto matter=engagementMatterAt(*e,sampleOffset);
                if(!cg||!matter){admitted=false;break;}
                const auto origin=ms::weapon::materialPoint(state,*cg,{});if(!origin.valid){admitted=false;break;}
                ms::damage::Target target;target.at=origin.position;target.velocity=origin.velocity;
                for(std::size_t axis=0;axis<3;++axis)
                    target.bodyToEcef[axis]={state.rotationBodyToEcef[axis],state.rotationBodyToEcef[axis+3],state.rotationBodyToEcef[axis+6]};
                target.airPressurePa=matter->pressurePa;target.airTemperatureK=matter->temperatureK;target.airDensity=matter->densityKgM3;
                target.angularVelocityEcef=rotate(state,v3(state.angularRateBodyRadS));
                vLow.x=std::min(vLow.x,target.at.x);vLow.y=std::min(vLow.y,target.at.y);vLow.z=std::min(vLow.z,target.at.z);
                vHigh.x=std::max(vHigh.x,target.at.x);vHigh.y=std::max(vHigh.y,target.at.y);vHigh.z=std::max(vHigh.z,target.at.z);
                if(local==0){victim.target=target;firstCg={cg->x,cg->y,cg->z};}
                victim.motion.push_back({local,target});if(local==duration)break;
            }
            if(admitted) {
                const auto matter=engagementMatterAt(*e,offset);
                std::string materialError;
                bool canReach=true;
                if(cloudBoundsValid&&!effect.field.applyBlast&&!liquidMaterialDiagnosticStateV1_&&!traceActive&&!unsectioned) {
                    const double rad=entryMaxRadius(*e,false)+1.0;
                    if(std::isfinite(rad)) {
                        const double vxLo=vLow.x-rad,vxHi=vHigh.x+rad;
                        const double vyLo=vLow.y-rad,vyHi=vHigh.y+rad;
                        const double vzLo=vLow.z-rad,vzHi=vHigh.z+rad;
                        bool anyHit=false;
                        for(const auto& pb:projBoxes) {
                            if(!(vxHi<pb.lo.x||vxLo>pb.hi.x||vyHi<pb.lo.y||vyLo>pb.hi.y||vzHi<pb.lo.z||vzLo>pb.hi.z)) {
                                anyHit=true;break;
                            }
                        }
                        if(!anyHit)canReach=false;
                    }
                }
                bool material=bool(matter);
                if(material&&!canReach) {
                    // Provably unreachable by all fragments in this step: validate
                    // fuel tank bounds in O(tanks) without rebuilding/bisecting
                    // tens of thousands of liquid voxel cells for distant aircraft.
                    if(e->liquidMaterials) {
                        const auto& data=*e->liquidMaterials;
                        const auto geom=e->damage->attachedGeometry();
                        if(data.tanks.empty()) {
                            for(const auto index:geom.componentIndices())
                                if(geom.airframe().components[index].kind=="fuel"){material=false;materialError="Liquid-inapplicable product still declares a fuel component";break;}
                        } else {
                            for(const auto index:geom.componentIndices()) {
                                const auto& comp=geom.airframe().components[index];
                                if(comp.kind!="fuel")continue;
                                const int tankId=comp.tank;
                                const auto found=std::find_if(data.tanks.begin(),data.tanks.end(),[&](const auto& row){return row.index==tankId;});
                                if(found==data.tanks.end()||tankId<0||static_cast<std::size_t>(tankId)>=matter->tankFuelKg.size()||
                                   !matter->tankFuelKg[static_cast<std::size_t>(tankId)].has_value()) {
                                    material=false;materialError="Required captured native fuel contents are unavailable";break;
                                }
                                const double mass=*matter->tankFuelKg[static_cast<std::size_t>(tankId)];
                                const double targetVol=mass/found->densityKgM3;
                                const double capVol=found->capacityKg/found->densityKgM3;
                                const double tol=liquids.controls.absoluteVolumeToleranceM3+liquids.controls.relativeTolerance*std::max(targetVol,capVol);
                                if(!std::isfinite(mass)||mass<0||!std::isfinite(targetVol)||targetVol>capVol+tol) {
                                    material=false;materialError="Native fuel exceeds its owned geometric capacity";break;
                                }
                            }
                        }
                    }
                } else if(material) {
                    const bool useCache=!liquidMaterialDiagnosticStateV1_;
                    const auto cacheKey=std::make_pair(e->info.id,offset);
                    if(useCache) {
                        auto it=frozenLiquidCache.find(cacheKey);
                        if(it==frozenLiquidCache.end()) {
                            ms::damage::SceneLiquidInputsV1 single;
                            single.controls=liquids.controls;
                            FrozenLiquidCacheEntry ce;
                            ce.valid=unsectioned?appendUnsectionedLiquidMaterialV2(*e,initial,*matter,single,ce.error):
                                appendLiquidMaterialV1(*e,initial,*matter,e->damage->attachedGeometry(),single,ce.error);
                            if(ce.valid&&!single.recipients.empty()) {
                                ce.hasRecipient=true;
                                ce.recipient=std::move(single.recipients.front());
                            }
                            it=frozenLiquidCache.emplace(cacheKey,std::move(ce)).first;
                        }
                        material=it->second.valid;
                        materialError=it->second.error;
                        if(material&&it->second.hasRecipient)liquids.recipients.push_back(it->second.recipient);
                    } else {
                        material=unsectioned?appendUnsectionedLiquidMaterialV2(*e,initial,*matter,liquids,materialError):
                            appendLiquidMaterialV1(*e,initial,*matter,e->damage->attachedGeometry(),liquids,materialError);
                    }
                }
                if(!material) {
                    LOG_WARN("session") << "causal fragment liquid material refused for " << e->info.name << ": " << materialError;
                    materialAdmitted=false;break;
                }
                snapshots.push_back({e,initial,firstCg,victim.target});
                if(unsectioned)liquidOnlyVictims.push_back(std::move(victim));
                else victims.push_back({e->info.id,e->damage->attachedGeometry(),victim.target,e->info.generation,std::move(victim.motion)});
            }
        }
        auto environment=effect.environment;environment.maxFlightTimeS=duration;
        if(!materialAdmitted){update.field=effect.field;update.field->projectiles.clear();continue;}
        ms::damage::SceneLiquidAssessmentV2 combined;
        auto materialContactsV3=effect.materialContactsV3;
        for(const auto& handoff:damageContinuation_->materialHandoffsV3) {
            const auto victim=std::find_if(victims.begin(),victims.end(),[&](const auto& value){
                return value.identity==handoff.to&&value.generation==handoff.toGeneration;});
            if(victim!=victims.end()&&!ms::damage::rebindMaterialContactOwnerV3(materialContactsV3,handoff,victim->target))
                throw std::runtime_error("material contact pre-assessment handoff refused");
        }
        if(liquids.recipients.empty())combined.scene=ms::damage::assessSceneMaterialContactsV3(effect.field,victims,environment,materialContactsV3);
        else combined=ms::damage::assessSceneLiquidsMaterialContactsV3(effect.field,victims,liquidOnlyVictims,environment,liquids,materialContactsV3);
        const auto& result=combined.scene;

        traceExistingEffect(effect.source.store,effect.correlation.id,[&] {
            core::Json impacts=core::Json::Array{},targets=core::Json::Array{},remaining=core::Json::Array{};
            for(const auto& v:result.victims){auto row=effectImpact(v.impact);row.set("identity",std::to_string(v.identity));impacts.push(std::move(row));}
            for(const auto& v:victims) {
                auto row=effectTarget(v.target);row.set("identity",std::to_string(v.identity));row.set("generation",std::to_string(v.generation));
                row.set("geometry",effectGeometry(v.geometry));core::Json motion=core::Json::Array{};
                for(const auto& s:v.motion){auto pose=effectTarget(s.target);pose.set("offset_s",s.offsetS);motion.push(std::move(pose));}
                row.set("motion",std::move(motion));targets.push(std::move(row));
            }
            for(const auto& p:result.continuation.projectiles)remaining.push(std::to_string(p.sourceOrdinalV1));
            core::Json row=core::Json::Object{{"kind",effect.carrierTraversal?"carrier_traversal_assessment":"assessment"},{"generation",std::to_string(effect.sourceGeneration)},
                {"world_time_s",simTime_},{"birth_time_s",effect.sampleTimeS},{"window_offset_s",offset},{"duration_s",duration},
                {"field_age_before_s",effect.field.ageS},{"field_age_after_s",result.continuation.ageS},{"valid",result.valid},
                {"input_projectiles",std::to_string(effect.field.projectiles.size())},{"remaining_projectiles",std::move(remaining)},
                {"remaining_mass_kg",result.remainingMassKg},{"absorbed_mass_kg",result.absorbedMassKg},
                {"transferred_momentum_ecef_ns",effectVector(result.transferredMomentumEcef)},
                {"air_momentum_ecef_ns",effectVector(result.airMomentumEcef)},{"remaining_momentum_ecef_ns",effectVector(result.remainingMomentumEcef)},
                {"retained_momentum_ecef_ns",effectVector(result.retainedMomentumEcef)},{"gravity_impulse_ecef_ns",effectVector(result.gravityImpulseEcef)},
                {"projectiles_striking",static_cast<int>(result.projectilesStriking)},
                {"first_strike_age_s",result.firstStrikeAgeS?core::Json(*result.firstStrikeAgeS):core::Json()},
                {"targets",std::move(targets)},{"impacts",std::move(impacts)}};
            const char* flag=std::getenv("FSIM_ENGAGEMENT_TRACE_PROJECTILE_STATES");
            const bool enabled=flag&&std::strcmp(flag,"1")==0;
            row.set("projectile_states_enabled",enabled);
            row.set("projectile_states_complete",enabled);
            row.set("projectile_states_count",enabled?std::to_string(result.continuation.projectiles.size()):"0");
            row.set("projectile_states_native_valid",enabled&&result.valid&&result.continuation.valid);
            row.set("projectile_states_field_age_s",enabled?core::Json(result.continuation.ageS):core::Json());
            if(enabled) {
                core::Json states=core::Json::Array{};
                for(const auto& p:result.continuation.projectiles)states.push(effectParticleState(p));
                row.set("projectile_states",std::move(states));
            } else row.set("projectile_states",core::Json());
            return row;
        });
        if(!result.valid) {
            LOG_WARN("session") << "causal fragment continuation refused weapon=" << effect.correlation.id;
            update.field=effect.field;update.field->projectiles.clear();continue;
        }
        for(const auto& snapshot:snapshots) {
            const auto row=std::find_if(result.victims.begin(),result.victims.end(),[&](const auto& impact){return impact.identity==snapshot.entry->info.id;});
            if(row==result.victims.end())continue;
            captureLiquidAssessmentV1(*snapshot.entry,row->impact,effect.correlation.id,effect.sourceGeneration,combined.liquidOnlyWork,result.continuation);
            Detonation cause=effect.source;cause.stepFraction=std::numeric_limits<double>::quiet_NaN();
            WorldDamageResponseV1 response;response.recipient=snapshot.entry->info.id;
            response.recipientGeneration=snapshot.entry->info.generation;response.sourceGeneration=effect.sourceGeneration;
            response.sourceStreamSlot=effect.sourceStreamSlot;response.source=std::move(cause);response.correlation=effect.correlation;
            response.impact=row->impact;response.encounter=snapshot.state;response.cg=snapshot.cg;
            response.pressurePa=snapshot.target.airPressurePa;response.boundaryS=simTime_;response.materialOriginMoment=true;
            response.carrierTraversal=effect.carrierTraversal;
            response.liquidAware=std::any_of(liquids.recipients.begin(),liquids.recipients.end(),
                [&](const auto& value){return value.identity==snapshot.entry->info.id;});
            journal.push_back(std::move(response));
        }
        update.field=result.continuation;
        update.materialContactsV3=std::move(materialContactsV3);
        update.capturedEpoch=simTime_-(nativeDuration-endOffset);
    }
    // All old/new fields have now seen the pre-commit owners. Build EVERY
    // aggregate before mutating any native recipient, so arithmetic/capacity
    // refusal cannot publish a partially prepared topology transaction.
    struct Group {
        std::uint32_t recipient=0;std::uint64_t generation=0;
        std::vector<std::size_t> donors;
        std::optional<PreparedDamageBoundaryV1> prepared;
    };
    std::vector<Group> groups;groups.reserve(std::min(journal.size(),entries_.size()));
    std::map<std::pair<std::uint32_t,std::uint64_t>,std::size_t> groupIndex;
    for(std::size_t i=0;i<journal.size();++i) {
        const auto& donor=journal[i];
        const auto key=std::make_pair(donor.recipient,donor.recipientGeneration);
        const auto [found,inserted]=groupIndex.emplace(key,groups.size());
        if(inserted)groups.push_back({donor.recipient,donor.recipientGeneration,{},{}});
        groups[found->second].donors.push_back(i);
    }
    for(auto& group:groups)if(group.donors.size()>1) {
        auto* victim=entry(group.recipient);
        if(!victim||victim->info.generation!=group.generation)
            throw std::runtime_error("boundary damage recipient lifetime changed during collection");
        sim::VehicleState now;auto& model=pool_->vehicle(victim->slot);model.state(now);
        std::array<double,3> cg{};
        if(!model.cgFromOriginBodyM(cg.data()))throw std::runtime_error("boundary damage application CG unavailable");
        const auto af=airframes_.find(victim->info.aircraft);
        group.prepared=prepareDamageBoundaryV1(journal,group.donors,now,cg,af==airframes_.end()?nullptr:af->second.get());
    }
    damageContinuation_->contacts.clear(); // All preparation has succeeded; begin commit.
    // Preserve all individual original component observations. The compensated
    // aggregate's panel slots must never enter a source's diagnostics cache.
    for(const auto& donor:journal) {
        auto* victim=entry(donor.recipient);
        if(!victim||victim->info.generation!=donor.recipientGeneration)
            throw std::runtime_error("boundary damage recipient lifetime changed before commit");
        captureWeaponImpactDiagnosticsV1(donor.source.weapon,donor.sourceGeneration,*victim,donor.impact);
    }
    for(auto& group:groups) {
        auto* victim=entry(group.recipient);
        if(!victim||victim->info.generation!=group.generation)
            throw std::runtime_error("boundary damage recipient lifetime changed at commit");
        const auto& primary=journal[group.donors.front()];
        std::vector<ipc::EngagementEvent> changes;
        if(group.prepared) {
            const auto& prepared=*group.prepared;
            changes=applyDamagePreparedV1(*victim,primary.source,prepared.impact,prepared.encounter,prepared.cg.data(),
                prepared.pressurePa,prepared.contact,primary.sourceStreamSlot,primary.sourceGeneration,true,prepared.liquidAware,&prepared.application);
            // A source's Hit retains ONLY its own actual observed warhead fragment count.
            for(const auto index:group.donors) {
                const auto& donor=journal[index];
                if(donor.impact.fragmentsStriking>0&&!donor.carrierTraversal) {
                    auto hit=engagementEvent(*victim,ipc::EngagementKind::Hit,donor.source.store);
                    hit.target=donor.sourceStreamSlot?*donor.sourceStreamSlot+1u:0u;
                    hit.index=static_cast<std::uint32_t>(donor.impact.fragmentsStriking);engage(hit);
                }
            }
        } else {
            // Identical original arithmetic/defaults for one contributor; its
            // diagnostic was captured above, so suppress only its second copy.
            WorldDamageApplicationV1 observed;observed.captureImpact=false;
            if(primary.carrierTraversal)observed.publishHit=false;
            // Empty componentDonors retains the old fire/RNG/material branches;
            // suppress only the already-recorded diagnostic copy.
            changes=applyDamagePreparedV1(*victim,primary.source,primary.impact,primary.encounter,primary.cg.data(),
                primary.pressurePa,primary.contact,primary.sourceStreamSlot,primary.sourceGeneration,
                primary.materialOriginMoment,primary.liquidAware,&observed);
        }
        for(const auto& event:changes)engage(event);
        // Legacy outcome has one source field. It names the stable first
        // contributor, not a proof that this source alone caused the transition.
        if(!changes.empty()||std::any_of(group.donors.begin(),group.donors.end(),[&](auto i){return journal[i].mechanical;})) {
            ms::EngagementEvent event;event.serial=nextCombatSerial_++;event.timeS=simTime_;
            event.kind="damage";event.reason=primary.mechanical?"body_contact":"warhead";
            event.entity=primary.correlation.id;event.launcher=primary.correlation.launcher;
            event.target=victim->info.id;event.destroyed=victim->crewLost;
            std::copy_n(primary.source.positionEcef,3,event.positionEcef);std::copy_n(primary.source.velocityEcef,3,event.velocityEcef);
            recordWeaponEventGenerationV1(event,primary.sourceGeneration,victim->info.generation);combatEvents_.push_back(std::move(event));
        }
        // One optional group receipt, rather than quadratically repeating
        // the full contributor list in each donor's file. Each original donor
        // assessment remains in its own existing source observation.
        traceExistingEffect(primary.source.store,primary.source.weapon,[&] {
            core::Json contributors=core::Json::Array{};
            for(const auto member:group.donors) {
                const auto& donor=journal[member];
                contributors.push(core::Json::Object{{"weapon",std::to_string(donor.source.weapon)},
                    {"generation",std::to_string(donor.sourceGeneration)},{"mechanical",donor.mechanical},
                    {"original_impact",effectImpact(donor.impact)}});
            }
            return core::Json::Object{{"kind","response_commit"},{"world_time_s",simTime_},
                {"generation",std::to_string(primary.sourceGeneration)},{"target",std::to_string(group.recipient)},
                {"target_generation",std::to_string(group.generation)},{"contributors",std::move(contributors)}};
        });
    }

    // Structural births above supplied authoritative material ownership maps.
    // Rebind staged history only after all prepared responses have committed.
    // No names, guessed triangle identities or borrowed Entry survive this loop.
    for(const auto& handoff:damageContinuation_->materialHandoffsV3) {
        auto* child=entry(static_cast<std::uint32_t>(handoff.to));
        if(!child||child->info.generation!=handoff.toGeneration)
            throw std::runtime_error("material contact handoff child lifetime changed");
        auto& model=pool_->vehicle(child->slot);sim::VehicleState state;model.state(state);
        std::array<double,3> cg{};
        if(!model.cgFromOriginBodyM(cg.data()))throw std::runtime_error("material contact handoff CG unavailable");
        const auto origin=ms::weapon::materialPoint(state,{cg[0],cg[1],cg[2]},{});
        if(!origin.valid)throw std::runtime_error("material contact handoff pose unavailable");
        ms::damage::Target target;target.at=origin.position;target.velocity=origin.velocity;
        for(std::size_t axis=0;axis<3;++axis)
            target.bodyToEcef[axis]={state.rotationBodyToEcef[axis],state.rotationBodyToEcef[axis+3],state.rotationBodyToEcef[axis+6]};
        target.angularVelocityEcef=rotate(state,v3(state.angularRateBodyRadS));
        for(std::size_t i=0;i<pending.size();++i) {
            auto& update=continuationUpdates[i];
            if(!update.materialContactsV3)update.materialContactsV3=pending[i].materialContactsV3;
            if(!ms::damage::rebindMaterialContactOwnerV3(*update.materialContactsV3,handoff,target))
                throw std::runtime_error("material contact ownership handoff refused");
        }
    }
    for(std::size_t i=0;i<pending.size();++i) {
        auto& update=continuationUpdates[i];auto& effect=pending[i];
        if(!update.processed) {
            if(update.materialContactsV3)effect.materialContactsV3=std::move(*update.materialContactsV3);
            continue;
        }
        effect.lastPublicationS=simTime_;
        if(update.field)effect.field=std::move(*update.field);
        if(update.materialContactsV3)effect.materialContactsV3=std::move(*update.materialContactsV3);
        else if(update.field)effect.materialContactsV3={};
        if(update.capturedEpoch&&!effect.carrierTraversal)captureWeaponFragmentDiagnosticsV1(effect.correlation.id,effect.sourceGeneration,effect.field,*update.capturedEpoch,
            effect.sampleTimeS,effect.diagnosticName,effect.source.store,effect.diagnosticExplosiveKg,effect.diagnosticTopology);
    }

    damageContinuation_->materialHandoffsV3.clear();
    pending.erase(std::remove_if(pending.begin(),pending.end(),[&](const auto& effect) {
        return effect.field.projectiles.empty()||effect.field.ageS>=effect.lifetimeS;
    }),pending.end());
}

void World::stepDamage() {
    advanceDetonationEffects();
    const double dt = options_.dt * options_.frameSkip;
    // a ground strike's fire, burnt out (legacy fixed timer when LightweightDebris fuel draw-down is inactive)
    for (auto& entry : entries_)
        if (Entry* e = entry.get(); e && e->wreckFireUntilS > 0.0 &&
            !(destructionMode_ == DestructionModeV1::LightweightDebris && e->destruction.wreckBurnRateKgS > 0.0) &&
            simTime_ >= e->wreckFireUntilS) {
            engage(engagementEvent(*e, ipc::EngagementKind::Fire, e->wreckFireName)); // (its rate 0: it is out)
            e->wreckFireUntilS = 0.0;
        }
    for (std::size_t slot = 0; slot < entries_.size(); ++slot) {
        Entry* e = entries_[slot].get();
        if (!e || !e->damage) continue;
        auto& model = pool_->vehicle(slot);
        (void)model;
        e->working = pool_->states()[slot];
        ms::damage::Flight f;
        damageFlight(*e, f);
        // the holed tanks leak; a burning one's rate recorded as it changes, its end when it is dry
        bool hasBurningTank = false;
        double activeFireRateKgS = 0.0;
        ms::damage::V3 emberBodyPos{};
        bool haveEmberPos = false;
        for (const auto& [tank, state] : e->damage->tanks()) {
            if (tank < 0 || static_cast<std::size_t>(tank) >= f.tankKg.size()) continue;
            const double kg = f.tankKg[static_cast<std::size_t>(tank)];
            const double leak = std::min(e->damage->leakKgS(tank, kg, e->working.loadFactor, f.dynamicPressurePa),kg/dt);
            if(leak>0) {
                if(e->damage->detachedFuelKg(tank))e->damage->removeDetachedFuelKg(tank,leak*dt);
                else if(static_cast<std::size_t>(tank)<e->damageReads.tanks.size())
                    e->damageReads.tanks[static_cast<std::size_t>(tank)].set(std::max(kg-leak*dt,0.0)/kLbsToKg);
            }
            if (!state.burning) {
                if (destructionMode_ == DestructionModeV1::LightweightDebris && e->info.role == ms::Role::Aircraft &&
                    state.holeM2 > 0.0 && state.component >= 0 &&
                    static_cast<std::size_t>(state.component) < e->damage->airframe().components.size()) {
                    const double mistNow = leak > 0.02 ? leak : 0.0;
                    const auto lastMist = e->leakMistRates.find(tank);
                    const double prevMist = lastMist == e->leakMistRates.end() ? 0.0 : lastMist->second;
                    if (std::abs(mistNow - prevMist) > kRateReported * std::max(prevMist, 0.05) &&
                        !(prevMist == 0.0 && mistNow == 0.0)) {
                        const auto& comp = e->damage->airframe().components[static_cast<std::size_t>(state.component)];
                        auto ev = engagementEvent(*e, ipc::EngagementKind::Fire, comp.name);
                        double cg[3];
                        if (model.cgFromOriginBodyM(cg)) {
                            const auto point = ms::weapon::materialPoint(e->working, v3(cg), comp.centre);
                            if (point.valid) {
                                for (int k = 0; k < 3; ++k) {
                                    ev.positionEcef[k] = (&point.position.x)[k];
                                    ev.velocityEcef[k] = (&point.velocity.x)[k];
                                }
                            }
                        }
                        ev.amountKg = 0.0;
                        ev.rateKgS = 0.0;
                        ev.massKg = mistNow;
                        engage(ev);
                        e->leakMistRates[tank] = mistNow;
                    }
                }
                continue;
            }
            if (kg > 0.0) {
                hasBurningTank = true;
                activeFireRateKgS += std::min(leak, ms::damage::kBurnMostKgS);
                if (!haveEmberPos && state.component >= 0 &&
                    static_cast<std::size_t>(state.component) < e->damage->airframe().components.size()) {
                    emberBodyPos = e->damage->airframe().components[static_cast<std::size_t>(state.component)].centre;
                    haveEmberPos = true;
                }
            }
            const auto last = e->fireRates.find(tank);
            const double before = last == e->fireRates.end() ? 0.0 : last->second;
            if (std::abs(leak - before) > kRateReported * std::max(before, 1e-3) && !(before == 0.0 && leak == 0.0)) {
                const auto& comp = e->damage->airframe().components[static_cast<std::size_t>(std::max(state.component, 0))];
                auto ev = engagementEvent(*e, ipc::EngagementKind::Fire, comp.name);
                double cg[3];
                if(!model.cgFromOriginBodyM(cg)) {LOG_WARN("session") << "fire component CG unavailable for " << e->info.name;continue;}
                const auto point=ms::weapon::materialPoint(e->working,v3(cg),comp.centre);
                if(!point.valid) {LOG_WARN("session") << "fire component point unavailable for " << e->info.name;continue;}
                for(int k=0;k<3;++k) {
                    ev.positionEcef[k]=(&point.position.x)[k];
                    ev.velocityEcef[k]=(&point.velocity.x)[k];
                }
                ev.massKg = leak;
                ev.rateKgS = std::min(leak, ms::damage::kBurnMostKgS);
                engage(ev);
                e->fireRates[tank] = leak;
            }
        }
        // VIS-M11b: Persistent in-flight engine-bay fire draws real fuel from remaining tanks and extinguishes when dry/spent.
        if (destructionMode_ == DestructionModeV1::LightweightDebris && e->info.role == ms::Role::Aircraft &&
            e->destruction.engineFireActive && !e->destruction.hullRetired) {
            e->engineFireElapsedS += dt;
            double burned = 0.0;
            const double wantKg = e->destruction.engineFireRateKgS * dt;
            double rem = wantKg;
            for (auto& tankProp : e->damageReads.tanks) {
                if (!(rem > 0.0) || !tankProp.valid()) continue;
                const double curKg = std::max(0.0, tankProp.get() * kLbsToKg);
                const double take = std::min(curKg, rem);
                tankProp.set((curKg - take) / kLbsToKg);
                rem -= take;
                burned += take;
            }
            if (burned <= 1e-4 || e->engineFireElapsedS > 22.0) {
                e->destruction.engineFireActive = false;
                e->destruction.engineFireRateKgS = 0.0;
                if (!e->engineFireComponent.empty()) {
                    engage(engagementEvent(*e, ipc::EngagementKind::Fire, e->engineFireComponent));
                }
            } else {
                activeFireRateKgS += e->destruction.engineFireRateKgS;
                if (!haveEmberPos) {
                    for (const auto& comp : e->damage->airframe().components) {
                        if (comp.name == e->engineFireComponent) {
                            emberBodyPos = comp.centre;
                            haveEmberPos = true;
                            break;
                        }
                    }
                }
            }
        }
        // Shed periodic incandescent sparks/embers from in-flight burning engine or fuel bays (Grade 2-3).
        if (destructionMode_ == DestructionModeV1::LightweightDebris && e->info.role == ms::Role::Aircraft &&
            haveEmberPos && activeFireRateKgS > 0.25 && !e->destruction.hullRetired) {
            e->fireEmberAccumS += dt;
            if (e->fireEmberAccumS >= 0.09) {
                e->fireEmberAccumS = 0.0;
                double cg[3];
                if (model.cgFromOriginBodyM(cg)) {
                    const auto pt = ms::weapon::materialPoint(e->working, v3(cg), emberBodyPos);
                    if (pt.valid) {
                        const AirframeScale emScale = computeAirframeScale(&e->damage->airframe(), model, model.energy().massKg);
                        DamageEmberSpawn es;
                        es.ownerVehicleId = e->info.id;
                        es.positionEcef[0] = pt.position.x; es.positionEcef[1] = pt.position.y; es.positionEcef[2] = pt.position.z;
                        es.velocityEcef[0] = pt.velocity.x; es.velocityEcef[1] = pt.velocity.y; es.velocityEcef[2] = pt.velocity.z;
                        es.intensity = std::clamp(activeFireRateKgS / 4.0, 0.3, 1.0);
                        es.sizeScale = emScale.sizeScale;
                        debrisField_.spawnDamageEmbers(es, debrisRng_);
                    }
                }
            }
        }
        if(e->info.role==ms::Role::Debris) {
            synchronizeDetachedFuel(model,*e->damage);
        }
        // each section's root against its strength left: one that fails leaves, with its mass and its tanks' fuel.
        // In LightweightDebris mode, already-crashed surface wrecks are owned by JoltPhysics / stepWreckSlidesAndFuel
        // rather than frozen JSBSim ground-contact spring spikes.
        const bool postSurfaceImpact = (destructionMode_ == DestructionModeV1::LightweightDebris &&
                                        (e->destruction.tier == ms::damage::DestructionTier::GroundWreck ||
                                         e->destruction.tier == ms::damage::DestructionTier::WaterImpact));
        int stepSeparated = 0;
        if (!postSurfaceImpact) {
            for (const auto& c : e->damage->loads(f)) {
                separated(*e, c.section);
                ++stepSeparated;
            }
            if (destructionMode_ == DestructionModeV1::LightweightDebris && e->info.role == ms::Role::Aircraft &&
                (hasBurningTank || e->destruction.engineFireActive || stepSeparated > 0)) {
                evaluateEntryDestruction(*e, nullptr, f.airPressurePa, stepSeparated, dt, nullptr);
            }
        }
    }
    stepWreckSlidesAndFuel(dt);
    retireDestroyedVehicles();
}

bool World::ensureDamage(Entry& e) {
    if (e.damage) return true;
    const auto af = airframes_.find(e.info.aircraft);
    if (af == airframes_.end() || (e.info.role!=ms::Role::Aircraft&&
        !(e.info.role==ms::Role::Debris&&e.damageOwnedSection))) return false;
    auto& model = pool_->vehicle(e.slot);
    e.damage=e.damageOwnedSection?std::make_unique<ms::damage::VehicleDamage>(af->second,*e.damageOwnedSection):
        std::make_unique<ms::damage::VehicleDamage>(af->second);
    if(e.damageOwnedSection)for(const auto& tank:af->second->sections[static_cast<std::size_t>(*e.damageOwnedSection)].tanks)
        e.damage->setDetachedFuelKg(tank.index,0); // Native physical reset restores the empty piece model.
    e.damageRng = Rng::forVehicle(options_.seed, kDamageStream, e.info.id);
    e.destructionRng = Rng::forVehicle(options_.seed, 0x4453'5452ull, e.info.id); // "DSTR": independent stream
    auto& r = e.damageReads;
    const char* axes[3] = {"x", "y", "z"};
    for (std::size_t k = 0; k < 3; ++k) {
        r.aero[k] = model.property(std::string("forces/fb") + axes[k] + "-aero-lbs");
        r.total[k] = model.property(std::string("forces/fb") + axes[k] + "-total-lbs");
    }
    r.weight = model.property("inertia/weight-lbs");
    r.qbar = model.property("aero/qbar-psf");
    int tanks = 0; // (its tanks: as many as it lists - the first's name has no index)
    for (const auto& [name, value] : model.properties("propulsion")) { // (names below the prefix)
        (void)value;
        if (name == "tank/contents-lbs") tanks = std::max(tanks, 1);
        const auto close = name.find(']');
        if (name.rfind("tank[", 0) == 0 && close != std::string::npos && name.compare(close, std::string::npos, "]/contents-lbs") == 0)
            tanks = std::max(tanks, std::stoi(name.substr(5, close - 5)) + 1);
    }
    for (int k = 0; k < tanks; ++k) r.tanks.push_back(model.property("propulsion/tank[" + std::to_string(k) + "]/contents-lbs"));
    return true;
}

void World::separated(Entry& e, int section, const sim::VehicleState* as, const Thrown* thrown) {
    separatedAt(e,section,as,thrown,nullptr);
}

void World::separatedAt(Entry& e, int section, const sim::VehicleState* as, const Thrown* thrown,
                         std::vector<ipc::EngagementEvent>* events, bool forceBurning) {
    const auto& a = e.damage->airframe();
    const auto& sec = a.sections[static_cast<std::size_t>(section)];
    auto& model = pool_->vehicle(e.slot);
    // the aircraft as it was, and where its CG is from its model's origin (the section's place is from that)
    Parting part;
    if (as) part.before=*as;
    else model.state(part.before);
    model.cgFromOriginBodyM(part.cgFromOrigin);
    // Copy accumulated holes, fire and component state before clearing parent
    // tank contents. The piece's empty native origin is this section's CG.
    auto inherited=e.damage->detachedState(section,sec.cg);
    // what leaves with it: its structure, its tanks' fuel, its stations' stores - off the aircraft at once, so its CG,
    // its inertia and its state move to what is left (FlightModel::endMassChange)
    model.beginMassChange();
    double at[3];
    structural(a, sec.cg, at);
    model.removeMass(sec.massKg, at);
    for (const auto& t : sec.tanks)
        if (t.index >= 0 && static_cast<std::size_t>(t.index) < e.damageReads.tanks.size()) {
            auto& contents = e.damageReads.tanks[static_cast<std::size_t>(t.index)];
            const double kg=contents.get()*kLbsToKg;part.fuelKg+=kg;
            if(inherited)inherited->setDetachedFuelKg(t.index,kg);
            contents.set(0.0);
        }
    double storesKg = 0.0;
    for (const int station : sec.stations) {
        const double stKg = e.ms.loseStation(station, simTime_);
        part.stations.emplace_back(station, stKg);
        storesKg += stKg;
    }
    applyStoreMasses(e);
    model.endMassChange(sec.inertia.data(), nullptr);

    const auto emit=[&](ipc::EngagementEvent event){ if (events) events->push_back(event); else engage(event); };
    bool sectionBurning = forceBurning;
    if (inherited) {
        for (const auto& [tank, state] : inherited->tanks())
            if (state.burning) sectionBurning = true;
    }

    // Build shared breakup geometry for DebrisField (used in both LightweightDebris and passive shard emission).
    const double partTotalKg = std::max(sec.massKg + part.fuelKg + storesKg, 1.0);
    const ms::damage::V3 relCg = sec.cg - v3(part.cgFromOrigin);
    const ms::damage::V3 relRoot = sec.root - v3(part.cgFromOrigin);
    const ms::damage::V3 secPosEcef = v3(part.before.positionEcef) + rotate(part.before, relCg);
    const ms::damage::V3 rootPosEcef = v3(part.before.positionEcef) + rotate(part.before, relRoot);
    ms::damage::V3 pushBody = ms::damage::normalized(sec.cg - sec.root) * kSeparationMs;
    if (thrown) {
        const auto referenceCg = thrown->sharedCgFromOriginBodyM.value_or(v3(part.cgFromOrigin));
        auto extra = v3(thrown->impulseBody) * (1.0 / partTotalKg) - v3(thrown->sharedBody) -
                     ms::damage::cross(v3(thrown->sharedAngularBody), sec.cg - referenceCg);
        if (const double speed = ms::damage::length(extra); speed > kThrownMostMs) extra = extra * (kThrownMostMs / speed);
        pushBody += extra;
    }
    const ms::damage::V3 secVelEcef =
        rotate(part.before, v3(part.before.velocityBodyMs) + ms::damage::cross(v3(part.before.angularRateBodyRadS), relCg) + pushBody);

    SectionBreakupSpawn debrisSpawn;
    debrisSpawn.ownerVehicleId = e.info.id;
    if (sec.name == "nose") debrisSpawn.partTag = ipc::DebrisPartTagV1::SectionNose;
    else if (sec.name == "centre") debrisSpawn.partTag = ipc::DebrisPartTagV1::SectionCentre;
    else if (sec.name == "left wing") debrisSpawn.partTag = ipc::DebrisPartTagV1::SectionLeftWing;
    else if (sec.name == "right wing") debrisSpawn.partTag = ipc::DebrisPartTagV1::SectionRightWing;
    else if (sec.name == "tail") debrisSpawn.partTag = ipc::DebrisPartTagV1::SectionTail;
    debrisSpawn.rootPositionEcef[0] = rootPosEcef.x; debrisSpawn.rootPositionEcef[1] = rootPosEcef.y; debrisSpawn.rootPositionEcef[2] = rootPosEcef.z;
    debrisSpawn.sectionPositionEcef[0] = secPosEcef.x; debrisSpawn.sectionPositionEcef[1] = secPosEcef.y; debrisSpawn.sectionPositionEcef[2] = secPosEcef.z;
    debrisSpawn.sectionVelocityEcef[0] = secVelEcef.x; debrisSpawn.sectionVelocityEcef[1] = secVelEcef.y; debrisSpawn.sectionVelocityEcef[2] = secVelEcef.z;
    std::copy_n(part.before.rotationBodyToEcef, 9, debrisSpawn.rotationBodyToEcef);
    std::copy_n(part.before.angularRateBodyRadS, 3, debrisSpawn.angularRateBodyRadS);
    const AirframeScale sepScale = computeAirframeScale(&a, model, model.energy().massKg);
    debrisSpawn.sectionMassKg = partTotalKg;
    debrisSpawn.fuelKg = part.fuelKg;
    debrisSpawn.spanM = std::max(ms::damage::length(sec.cg - sec.root) * 2.0, 0.35 * sepScale.sizeScale);
    debrisSpawn.sizeScale = sepScale.sizeScale;
    debrisSpawn.surface = e.destruction.surface;
    debrisSpawn.isWing = sec.name.find("wing") != std::string::npos || sec.name.find("tail") != std::string::npos;
    debrisSpawn.burning = sectionBurning;

    if (destructionMode_ == DestructionModeV1::LightweightDebris) {
        // VIS-M11: Zero jsbsim:<piece> child vehicles spawned! Equal/opposite separation impulse is
        // applied directly to the remaining parent airframe and the departing section + ragged shards
        // enter the lightweight 6-DOF DebrisField.
        if (inherited) {
            for (const auto& [tank, state] : inherited->tanks()) {
                if (!state.burning) continue;
                const auto component = static_cast<std::size_t>(std::max(state.component, 0));
                if (component < a.components.size()) emit(engagementEvent(e, ipc::EngagementKind::Fire, a.components[component].name));
                e.fireRates[tank] = 0.0;
            }
        }
        sim::VehicleState restState;
        model.state(restState);
        const auto impulseEcef = rotate(part.before, pushBody * partTotalKg);
        const auto restImpulse = unrotate(restState, impulseEcef * (-1.0));
        const auto restArm = unrotate(restState, secPosEcef - v3(restState.positionEcef));
        const auto restAngular = ms::damage::cross(restArm, restImpulse);
        const double restNs[] = {restImpulse.x, restImpulse.y, restImpulse.z};
        const double restNms[] = {restAngular.x, restAngular.y, restAngular.z};
        model.applyImpulse(restNs, restNms);
        debrisSpawn.spawnPrimaryChunk = true;
        debrisField_.spawnSectionBreakup(debrisSpawn, debrisRng_);
        // Localized fiery snap at the torn root if fuel/fire was present in the sheared section (Grade 3 visual punch).
        if (!e.destruction.hullRetired && (part.fuelKg > 10.0 || sectionBurning)) {
            ipc::EngagementEvent rootFlash = engagementEvent(e, ipc::EngagementKind::Fire, sec.name);
            rootFlash.positionEcef[0] = rootPosEcef.x;
            rootFlash.positionEcef[1] = rootPosEcef.y;
            rootFlash.positionEcef[2] = rootPosEcef.z;
            rootFlash.velocityEcef[0] = secVelEcef.x;
            rootFlash.velocityEcef[1] = secVelEcef.y;
            rootFlash.velocityEcef[2] = secVelEcef.z;
            rootFlash.amountKg = std::clamp(part.fuelKg * 0.14, 7.0, 24.0);
            rootFlash.rateKgS = 0.0;
            rootFlash.massKg = 0.0;
            emit(rootFlash);
        }
    } else {
        // LegacyCompatible mode: retain jsbsim:<piece> child vehicles & MaterialOwnerHandoffV3 for SIM-M02/M03 tests,
        // while also populating passive fracture shards in DebrisField.
        const auto pieceId=launchPiece(e,section,part);
        if(auto* piece=entry(pieceId);piece&&inherited) {
            piece->damageOwnedSection=section;
            piece->damage=std::move(inherited);piece->damageRng=Rng::forVehicle(options_.seed,kDamageStream,pieceId);
            if(damageContinuation_&&!damageContinuation_->pending.empty()) {
                ms::damage::MaterialOwnerHandoffV3 handoff;
                handoff.from=e.info.id;handoff.fromGeneration=e.info.generation;
                handoff.to=piece->info.id;handoff.toGeneration=piece->info.generation;
                if(!ms::damage::prepareMaterialOwnerHandoffV3(handoff,a,piece->damage->attachedGeometry()))
                    throw std::runtime_error("material contact ownership preparation refused");
                damageContinuation_->materialHandoffsV3.push_back(std::move(handoff));
            }
            piece->liquidMaterials=e.liquidMaterials;
            piece->liquidOriginShiftBodyM=e.liquidOriginShiftBodyM+sec.cg;
            piece->crewLost=piece->damage->crewLost();
            airframes_[piece->info.aircraft]=std::make_shared<ms::damage::Airframe>(piece->damage->airframe());
            auto& pieceModel=pool_->vehicle(piece->slot);auto& reads=piece->damageReads;
            const char* axes[]={"x","y","z"};
            for(std::size_t i=0;i<3;++i) {
                reads.aero[i]=pieceModel.property(std::string("forces/fb")+axes[i]+"-aero-lbs");
                reads.total[i]=pieceModel.property(std::string("forces/fb")+axes[i]+"-total-lbs");
            }
            reads.weight=pieceModel.property("inertia/weight-lbs");reads.qbar=pieceModel.property("aero/qbar-psf");
            synchronizeDetachedFuel(pieceModel,*piece->damage);
            for(const auto& [tank,state]:piece->damage->tanks())if(state.burning) {
                const auto component=static_cast<std::size_t>(std::max(state.component,0));
                if(component<a.components.size()) emit(engagementEvent(e,ipc::EngagementKind::Fire,a.components[component].name));
                e.fireRates[tank]=0;
            }
        }
        if (const auto* piece=entry(pieceId)) {
            auto& pieceModel=pool_->vehicle(piece->slot);
            auto& restModel=pool_->vehicle(e.slot);
            sim::VehicleState pieceState,restState;
            pieceModel.state(pieceState); restModel.state(restState);
            const double partKg=pieceModel.energy().massKg;
            if (std::isfinite(partKg) && partKg>0) {
                const auto loadedArm=unrotate(part.before,v3(pieceState.positionEcef)-v3(part.before.positionEcef));
                const auto loadedCg=v3(part.cgFromOrigin)+loadedArm;
                ms::damage::V3 push=ms::damage::normalized(sec.cg-sec.root)*kSeparationMs;
                if (thrown) {
                    const auto referenceCg=thrown->sharedCgFromOriginBodyM.value_or(v3(part.cgFromOrigin));
                    auto extra=v3(thrown->impulseBody)*(1/partKg)-v3(thrown->sharedBody)-
                        ms::damage::cross(v3(thrown->sharedAngularBody),loadedCg-referenceCg);
                    if (const double speed=ms::damage::length(extra); speed>kThrownMostMs) extra=extra*(kThrownMostMs/speed);
                    push+=extra;
                }
                const auto impulseEcef=rotate(part.before,push*partKg);
                const auto pieceImpulse=unrotate(pieceState,impulseEcef);
                const auto restImpulse=unrotate(restState,impulseEcef*(-1));
                const auto restArm=unrotate(restState,v3(pieceState.positionEcef)-v3(restState.positionEcef));
                const auto restAngular=ms::damage::cross(restArm,restImpulse);
                const double pieceNs[]={pieceImpulse.x,pieceImpulse.y,pieceImpulse.z};
                const double restNs[]={restImpulse.x,restImpulse.y,restImpulse.z};
                const double restNms[]={restAngular.x,restAngular.y,restAngular.z};
                pieceModel.applyImpulse(pieceNs,nullptr);
                restModel.applyImpulse(restNs,restNms);
                pool_->refreshState(piece->slot);
            } else LOG_WARN("session") << e.info.name << ": departing section mass unavailable for its internal impulse";
        }
        debrisSpawn.spawnPrimaryChunk = false;
        debrisField_.spawnSectionBreakup(debrisSpawn, debrisRng_);
    }

    for (const auto& change : e.damage->detachComponents(section)) {
        const auto& component=a.components[static_cast<std::size_t>(change.component)];
        using K=ms::damage::Change::Kind;
        if (change.kind==K::CrewLost) {
            e.crewLost=true; emit(engagementEvent(e,ipc::EngagementKind::CrewLost,component.name));
        } else if (change.kind==K::EngineOut) {
            model.seizeEngine(change.engine); emit(engagementEvent(e,ipc::EngagementKind::EngineOut,component.name));
        } else if (change.kind==K::ControlLost) {
            model.failChannel(change.channel); emit(engagementEvent(e,ipc::EngagementKind::ControlLost,change.channel));
        }
    }
    emit(engagementEvent(e, ipc::EngagementKind::Separated, sec.name));
    if (e.destruction.tier < ms::damage::DestructionTier::StructuralBreakup)
        e.destruction.tier = ms::damage::DestructionTier::StructuralBreakup;
    pool_->refreshState(e.slot);
    LOG_INFO("session") << e.info.name << ": its " << sec.name << " failed at its root and left";
}

bool World::separateSection(std::uint32_t id, const std::string& section) {
    Entry* e = entry(id);
    if (!e || !ensureDamage(*e)) return false;
    const int s = e->damage->airframe().section(section);
    if (s < 0 || !e->damage->separate(s)) return false;
    separated(*e, s);
    return true;
}

std::uint32_t World::launchPiece(Entry& from, int section, const Parting& part) {
    const auto& a = from.damage->airframe();
    const auto& sec = a.sections[static_cast<std::size_t>(section)];
    const auto dir = aircraftDirs_.find(from.info.aircraft);
    std::string slug = sec.name;
    for (char& c : slug)
        if (c == ' ') c = '-';
    const std::string piece = from.info.aircraft + "-" + slug;
    if (dir == aircraftDirs_.end() || !std::filesystem::is_regular_file(dir->second / "pieces" / piece / (piece + ".xml"))) {
        // (it has left all the same - its mass, fuel and stores off the aircraft - flown by nothing)
        LOG_WARN("session") << from.info.name << ": no flight model for its " << sec.name << " (hangar's pieces/" << piece << ")";
        return 0;
    }
    const sim::VehicleState& s = part.before;
    const double* R = s.rotationBodyToEcef;
    auto toEcef = [&](const ms::damage::V3& b) {
        return ms::damage::V3{R[0] * b.x + R[1] * b.y + R[2] * b.z, R[3] * b.x + R[4] * b.y + R[5] * b.z, R[6] * b.x + R[7] * b.y + R[8] * b.z};
    };
    // where its centre was (from the aircraft's CG, which the state is at: the section's place is from the model's
    // origin), as it moved there (the aircraft's velocity and its rotation's), pushed off its root
    const ms::damage::V3 r = sec.cg - v3(part.cgFromOrigin);
    const ms::damage::V3 at = v3(s.positionEcef) + toEcef(r);
    const ms::damage::V3 rate = v3(s.angularRateBodyRadS);
    const ms::damage::V3 dv = toEcef(ms::damage::cross(rate, r) + v3(part.pushBody));
    const auto* coordinateSource=dynamic_cast<const sim::NativePositionSourceV1*>(&pool_->vehicle(from.slot));
    sim::NativePositionV1 position;
    const double ecef[]={at.x,at.y,at.z};
    if (!coordinateSource || !coordinateSource->nativePositionV1(ecef,position)) {
        LOG_WARN("session") << from.info.name << ": native position conversion unavailable for its " << sec.name;
        return 0;
    }
    const double lat=position.latitudeRad,lon=position.longitudeRad;
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    const ms::damage::V3 north{-sl * co, -sl * so, cl}, east{-so, co, 0.0}, down{-cl * co, -cl * so, -sl};
    VehicleSpec spec;
    spec.name = from.info.name + " " + sec.name;
    spec.type = "jsbsim:" + piece;
    spec.aircraftDir = dir->second / "pieces";
    spec.model = from.info.model;
    spec.initial.latitudeDeg = units::radiansToDegrees(lat);
    spec.initial.longitudeDeg = units::radiansToDegrees(lon);
    spec.initial.altitudeMslM=position.altitudeMslM;
    // Local NED axes change at the piece's position. Preserve the inherited
    // inertial attitude and velocity instead of copying the old local values.
    const ms::damage::V3 bx{R[0],R[3],R[6]},by{R[1],R[4],R[7]},bz{R[2],R[5],R[8]};
    spec.initial.rollDeg=units::radiansToDegrees(std::atan2(ms::damage::dot(down,by),ms::damage::dot(down,bz)));
    spec.initial.pitchDeg=units::radiansToDegrees(std::asin(std::clamp(-ms::damage::dot(down,bx),-1.,1.)));
    spec.initial.headingDeg=units::radiansToDegrees(std::atan2(ms::damage::dot(east,bx),ms::damage::dot(north,bx)));
    const auto velocityEcef=toEcef(v3(s.velocityBodyMs))+dv;
    spec.initial.velocityNedMs[0]=ms::damage::dot(velocityEcef,north);
    spec.initial.velocityNedMs[1]=ms::damage::dot(velocityEcef,east);
    spec.initial.velocityNedMs[2]=ms::damage::dot(velocityEcef,down);
    spec.initial.airspeedTrueMs = s.airspeedTrueMs;
    for (int k = 0; k < 3; ++k) spec.initial.bodyRatesRadS[k] = s.angularRateBodyRadS[k];
    const std::uint32_t id = createVehicle(spec);
    Entry* p = entry(id);
    if (!p) return 0;
    p->info.role = ms::Role::Debris;
    p->info.launcher = from.info.id;
    p->info.launchTimeS = simTime_;
    for (std::size_t c = 0; c < p->catalog->size(); ++c)
        p->host.setAvailability(c, control::Availability::Unavailable, control::Reason::Restricted);
    p->inputs = sim::ControlInputs{};
    poolInputs_[p->slot] = p->inputs;
    // what it took with it: its tanks' fuel (at their middle), each station's stores (at its place) - its own CG and
    // state then moved to all of it, as the aircraft's were (each part moving as its point of the aircraft did)
    auto& model = pool_->vehicle(p->slot);
    model.beginMassChange();
    model.property("inertia/pointmass-weight-lbs").set(part.fuelKg / kLbsToKg); // ("fuel")
    double storesKg = 0.0;
    for (std::size_t k = 0; k < part.stations.size(); ++k) {
        model.property("inertia/pointmass-weight-lbs[" + std::to_string(k + 1) + "]").set(part.stations[k].second / kLbsToKg);
        storesKg += part.stations[k].second;
    }
    model.endMassChange(nullptr, nullptr);
    // drawn as its aircraft's model, its section alone: the model's origin from the piece's CG (its structure's
    // centre and what it carries)
    double shift[3];
    model.cgFromOriginBodyM(shift);
    char offset[96];
    std::snprintf(offset, sizeof offset, ":%.4f,%.4f,%.4f", -(sec.cg.x + shift[0]), -(sec.cg.y + shift[1]), -(sec.cg.z + shift[2]));
    p->info.type = "debris:" + from.info.aircraft + ":" + sec.name + offset;
    publishVehicle(*p); // (recorded, and its row told to a live viewer: its type is what it is drawn by)
    LOG_INFO("session") << "piece " << id << " '" << spec.name << "': " << sec.massKg + part.fuelKg + storesKg << " kg (" << part.fuelKg
                        << " of fuel, " << storesKg << " of stores)";
    return id;
}

void World::impacted(Entry& e, const sim::VehicleState& fallback, const sim::VehicleState& after) {
    namespace dmg = ms::damage;
    auto& model = pool_->vehicle(e.slot);
    sim::VehicleState before = fallback;
    sim::TerrainStrikeSnapshotV1 incoming;
    const auto* source = dynamic_cast<const sim::TerrainStrikeSourceV1*>(&model);
    const bool captured = source && source->terrainStrikeSnapshotV1(incoming);
    if (captured) before = incoming.state;
    // the local axes there (ECEF), and the ground's normal: its slope over its data's spacing
    const double lat = after.latitudeRad, lon = after.longitudeRad;
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    const dmg::V3 north{-sl * co, -sl * so, cl}, east{-so, co, 0.0}, down{-cl * co, -cl * so, -sl};
    const dmg::V3 normal = terrainNormalAt(lat, lon);
    // Incoming NED axes belong to that sample's position, not the stopped CG.
    const double bs = std::sin(before.latitudeRad), bc = std::cos(before.latitudeRad);
    const double bo = std::sin(before.longitudeRad), bco = std::cos(before.longitudeRad);
    const dmg::V3 beforeNorth{-bs * bco, -bs * bo, bc}, beforeEast{-bo, bco, 0.0}, beforeDown{-bc * bco, -bc * bo, -bs};
    auto ecef = [&](const double ned[3]) { return beforeNorth * ned[0] + beforeEast * ned[1] + beforeDown * ned[2]; };
    dmg::GroundStrike strike;
    strike.velocity = ecef(before.velocityNedMs);
    strike.normal = normal;
    const sim::EnergyOnBoard aboard = model.energy();
    const double impactMass = captured ? incoming.massKg : aboard.massKg;
    strike.massKg = std::isfinite(impactMass) ? impactMass : 0.0;
    // Fuel describes what remains when this native strike is applied. Fuel
    // already consumed/leaked during contact cannot burn a second time.
    strike.fuelKg = std::isfinite(aboard.fuelKg) ? std::max(aboard.fuelKg, 0.0) : 0.0;
    // a store that was released ends where it strikes (World removes it): nothing of it burns on. A tank's fuel is
    // stored in its axial fuel pointmasses (hangar's storemodels.py: 3 compartments for tanks, 0 for cargo/pods).
    const bool stays = e.info.role != ms::Role::Weapon;
    if (!stays) {
        const auto nComp = model.property("fsim/store/fuel-compartments");
        if (nComp.valid()) {
            const int count = std::max(0, static_cast<int>(std::lround(nComp.get())));
            double fuelKg = 0.0;
            for (int c = 0; c < count; ++c) {
                const std::string prop = c == 0 ? "inertia/pointmass-weight-lbs"
                                                : ("inertia/pointmass-weight-lbs[" + std::to_string(c) + "]");
                if (const auto p = model.property(prop); p.valid()) fuelKg += std::max(p.get() * kLbsToKg, 0.0);
            }
            strike.fuelKg = fuelKg;
        } else if (const auto fuel = model.property("inertia/pointmass-weight-lbs"); fuel.valid()) {
            strike.fuelKg = std::max(fuel.get() * kLbsToKg, 0.0);
        }
    }
    if (destructionMode_ == DestructionModeV1::LightweightDebris)
        strike.surface = detectImpactSurface(after, &normal);
    dmg::StrikeOutcome o = dmg::groundStrike(strike);
    const dmg::ImpactRegime impactRegime =
        (stays && e.info.role == ms::Role::Aircraft && destructionMode_ == DestructionModeV1::LightweightDebris)
            ? dmg::classifyImpactRegime(o, strike.massKg)
            : dmg::ImpactRegime::HighEnergyBreakup;
    if (stays && e.info.role == ms::Role::Aircraft && destructionMode_ == DestructionModeV1::LightweightDebris) {
        if (impactRegime == dmg::ImpactRegime::DeformOnly) {
            // Low-speed / low-momentum crash: airframe crumples plastically without igniting fuel or exploding.
            o.fireballKg = 0.0;
            o.poolKg = 0.0;
            o.poolKgS = 0.0;
        } else if (impactRegime == dmg::ImpactRegime::HeavyDeformOrLocalFire) {
            // Medium-energy impact: heavy deformation + localized post-crash fire on dry ground, no shock fireball.
            o.fireballKg = 0.0;
            if (o.surface == dmg::SurfaceKind::Water) {
                o.poolKg = 0.0;
                o.poolKgS = 0.0;
            } else {
                const double tLocal = std::clamp((o.severityMs - 20.0) / 12.0, 0.0, 1.0);
                const double localShare = tLocal * tLocal * (3.0 - 2.0 * tLocal);
                o.poolKg *= localShare;
                o.poolKgS *= localShare;
            }
        }
    }
    const auto afScaleIt = airframes_.find(e.info.aircraft);
    const AirframeScale impactScale = computeAirframeScale(
        e.damage ? &e.damage->airframe() : (afScaleIt != airframes_.end() ? afScaleIt->second.get() : nullptr),
        model, strike.massKg);

    // its sections against the strike's load, as against a flight's: what an accelerometer read through the crush, in
    // its body axes as it struck - a root that cannot hold its section against that fails, and the section goes on
    // with what the strike left it (the wreck itself is stopped where it lies)
    int broke = 0;
    if (o.normalMs > 0.0 && e.info.role == ms::Role::Aircraft && ensureDamage(e)) {
        const double* R = before.rotationBodyToEcef; // (row-major, columns the body axes: its transpose turns ECEF to body)
        const dmg::V3 f = o.specificForce;
        dmg::Flight flight;
        flight.specificForceMs2 = {R[0] * f.x + R[3] * f.y + R[6] * f.z, R[1] * f.x + R[4] * f.y + R[7] * f.z, R[2] * f.x + R[5] * f.y + R[8] * f.z};
        flight.rateRadS = v3(before.angularRateBodyRadS);
        flight.tankKg.resize(e.damageReads.tanks.size());
        for (std::size_t t = 0; t < e.damageReads.tanks.size(); ++t) flight.tankKg[t] = e.damageReads.tanks[t].get() * kLbsToKg;
        // (thrown from where it lies, a little clear of the ground, as it flew in but with the strike's velocity)
        sim::VehicleState thrown = before;
        const double clear = 0.5 * o.crushM;
        for (int k = 0; k < 3; ++k) thrown.positionEcef[k] = after.positionEcef[k] + (&normal.x)[k] * clear;
        thrown.latitudeRad = after.latitudeRad, thrown.longitudeRad = after.longitudeRad;
        thrown.velocityNedMs[0] = dmg::dot(o.after, north), thrown.velocityNedMs[1] = dmg::dot(o.after, east), thrown.velocityNedMs[2] = dmg::dot(o.after, down);
        // launchPiece consumes body velocity. Keep every representation of
        // this same post-impact vector consistent; retaining the incoming
        // body velocity discards the native rebound and immediately drives
        // detached pieces back into the terrain.
        for (int k = 0; k < 3; ++k)
            thrown.velocityBodyMs[k] = R[k] * o.after.x + R[3 + k] * o.after.y + R[6 + k] * o.after.z;
        thrown.airspeedTrueMs = dmg::length(o.after);
        for (const auto& c : e.damage->loads(flight)) {
            separated(e, c.section, &thrown);
            ++broke;
        }
    }

    ipc::EngagementEvent ev = engagementEvent(e, ipc::EngagementKind::Impact,
                                              o.surface == dmg::SurfaceKind::Water ? "water" : "ground");
    for (int k = 0; k < 3; ++k) {
        ev.velocityEcef[k] = (&strike.velocity.x)[k];
        ev.normalEcef[k] = (&normal.x)[k];
    }
    ev.massKg = strike.massKg;
    ev.energyJ = o.energyJ;
    ev.angleRad = o.angleRad;
    ev.loadG = o.decelMs2 / kG;
    ev.index = static_cast<std::uint32_t>(broke);
    ev.amountKg = o.fireballKg;
    ev.rateKgS = stays ? std::min(o.poolKgS, dmg::kBurnMostKgS) : 0.0;
    engage(ev);
    LOG_INFO("session") << e.info.name << " struck the " << (o.surface == dmg::SurfaceKind::Water ? "water" : "ground")
                        << " at " << o.speedMs << " m/s, " << o.angleRad * 57.29577951308232
                        << " deg below it: " << ev.loadG << " g across it, " << broke << " section(s) broke off, " << o.fireballKg
                        << " kg of fuel burnt at once, " << o.poolKg << " kg burns on";

    if (stays && e.info.role == ms::Role::Aircraft) {
        const bool lw = (destructionMode_ == DestructionModeV1::LightweightDebris);
        dmg::applyGroundOrWaterDestruction(e.destruction, o, strike.fuelKg, lw, strike.massKg);
        if (lw) {
            // Populate directional per-section plastic deformation weighting from impact attitude (pitch/bank)
            // so nose-down strikes crush the nose heavily and banked strikes bend the low wing.
            if (!e.destruction.hullRetired) {
                const double pitchDown = std::clamp(-before.eulerRad[1] / 0.55, 0.0, 1.0);
                const double bank = std::clamp(before.eulerRad[0] / 0.65, -1.0, 1.0);
                const double baseD = std::clamp(e.destruction.overallDamage, 0.15, 0.95);
                if (e.destruction.sectionCount < 5) e.destruction.sectionCount = 5;
                e.destruction.sectionDamage[0] = std::clamp(baseD * (0.85 + 0.45 * pitchDown), 0.15, 1.0); // nose
                e.destruction.sectionDamage[1] = std::clamp(baseD * 0.95, 0.15, 1.0);                      // centre
                e.destruction.sectionDamage[2] = std::clamp(baseD * (0.72 + 0.45 * std::max(-bank, 0.0)), 0.12, 1.0); // left wing
                e.destruction.sectionDamage[3] = std::clamp(baseD * (0.72 + 0.45 * std::max(bank, 0.0)), 0.12, 1.0);  // right wing
                e.destruction.sectionDamage[4] = std::clamp(baseD * (0.60 + 0.30 * (1.0 - pitchDown)), 0.10, 1.0);    // tail
            }
            // B-54 fuel conservation: deduct immediate fireball fuel from actual JSBSim tanks now;
            // residual pool fuel burns down step-by-step in stepWreckSlidesAndFuel().
            if (o.fireballKg > 0.0 && ensureDamage(e)) {
                double rem = o.fireballKg;
                for (auto& tankProp : e.damageReads.tanks) {
                    if (!(rem > 0.0) || !tankProp.valid()) continue;
                    const double curKg = std::max(0.0, tankProp.get() * kLbsToKg);
                    const double take = std::min(curKg, rem);
                    tankProp.set((curKg - take) / kLbsToKg);
                    rem -= take;
                }
            }
            // High-energy shallow ground crash: shear off one wing cleanly if no other airframe section already separated!
            if (impactRegime >= dmg::ImpactRegime::HeavyDeformOrLocalFire &&
                e.destruction.groundSliding && o.surface != dmg::SurfaceKind::Water && o.speedMs > 95.0 && ensureDamage(e)) {
                bool anySeparated = false;
                for (const auto& s : e.damage->sections())
                    if (s.separated) { anySeparated = true; break; }
                const int lwIdx = anySeparated ? -1 : e.damage->airframe().section("left wing");
                if (lwIdx >= 0 && static_cast<std::size_t>(lwIdx) < e.damage->sections().size() &&
                    !e.damage->sections()[static_cast<std::size_t>(lwIdx)].separated) {
                    if (e.damage->separate(lwIdx)) {
                        sim::VehicleState wingSrc = after;
                        const double* R = wingSrc.rotationBodyToEcef;
                        for (int k = 0; k < 3; ++k)
                            wingSrc.velocityBodyMs[k] = R[k] * o.after.x + R[3 + k] * o.after.y + R[6 + k] * o.after.z;
                        wingSrc.airspeedTrueMs = dmg::length(o.after);
                        separated(e, lwIdx, &wingSrc);
                        if (static_cast<std::size_t>(lwIdx) < e.destruction.sectionDamage.size())
                            e.destruction.sectionDamage[static_cast<std::size_t>(lwIdx)] = 1.0;
                    }
                }
            }
            // B-54 post-impact belly slide along terrain driven by real JoltPhysics 5.3 6-DOF rigid body!
            if (e.destruction.groundSliding) {
                const dmg::V3 tangVel = o.after - normal * dmg::dot(o.after, normal);
                e.slidePoseActive = true;
                e.slideState = after;
                e.slideMinBellyCgM = impactScale.minBellyCgM;
                e.slideSizeScale = impactScale.sizeScale;
                e.slideMassKg = std::max(strike.massKg, 0.02);
                for (int k = 0; k < 3; ++k) {
                    e.slidePositionEcef[k] = after.positionEcef[k];
                    e.slideVelocityEcef[k] = (&tangVel.x)[k];
                    e.slideNormalEcef[k] = (&normal.x)[k];
                }
                GroundWreckSpawn gws;
                gws.ownerVehicleId = e.info.id;
                std::copy_n(after.positionEcef, 3, gws.positionEcef);
                gws.velocityEcef[0] = tangVel.x; gws.velocityEcef[1] = tangVel.y; gws.velocityEcef[2] = tangVel.z;
                gws.normalEcef[0] = normal.x; gws.normalEcef[1] = normal.y; gws.normalEcef[2] = normal.z;
                std::copy_n(after.rotationBodyToEcef, 9, gws.rotationBodyToEcef);
                gws.halfExtentsM[0] = impactScale.wreckHalfM[0];
                gws.halfExtentsM[1] = impactScale.wreckHalfM[1];
                gws.halfExtentsM[2] = impactScale.wreckHalfM[2];
                gws.massKg = std::max(strike.massKg, 0.02);
                gws.bankKickDeg = 19.0;
                gws.surface = o.surface;
                e.slideWreckBodyId = debrisField_.spawnGroundWreck(gws, ground_.get(), debrisRng_);
                dmg::V3 liveVel = tangVel;
                if (e.slideWreckBodyId != 0) {
                    double wp[3], wv[3], wr[9], we[3];
                    if (debrisField_.queryGroundWreck(e.slideWreckBodyId, wp, wv, wr, we)) {
                        std::copy_n(wp, 3, e.slidePositionEcef);
                        std::copy_n(wp, 3, e.slideState.positionEcef);
                        std::copy_n(wv, 3, e.slideVelocityEcef);
                        std::copy_n(wr, 9, e.slideState.rotationBodyToEcef);
                        std::copy_n(we, 3, e.slideState.eulerRad);
                        liveVel = v3(wv);
                    }
                }
                e.slideState.velocityNedMs[0] = dmg::dot(liveVel, north);
                e.slideState.velocityNedMs[1] = dmg::dot(liveVel, east);
                e.slideState.velocityNedMs[2] = dmg::dot(liveVel, down);
                const dmg::V3 bodyVel = unrotate(e.slideState, liveVel);
                e.slideState.velocityBodyMs[0] = bodyVel.x;
                e.slideState.velocityBodyMs[1] = bodyVel.y;
                e.slideState.velocityBodyMs[2] = bodyVel.z;
                e.slideState.airspeedTrueMs = dmg::length(liveVel);
                e.slideState.fuelKg = std::max(0.0, strike.fuelKg - o.fireballKg);
                e.slideSparkAccumS = 0.0;
            }
        }
        // B-55 debris & water-splash cloud.
        if (o.normalMs > 2.0) {
            ImpactCloudSpawn cloud;
            cloud.ownerVehicleId = e.info.id;
            for (int k = 0; k < 3; ++k) {
                cloud.positionEcef[k] = after.positionEcef[k];
                cloud.afterVelocityEcef[k] = (&o.after.x)[k];
                cloud.incomingVelocityEcef[k] = (&strike.velocity.x)[k];
                cloud.normalEcef[k] = (&normal.x)[k];
            }
            std::copy_n(after.rotationBodyToEcef, 9, cloud.rotationBodyToEcef);
            cloud.massKg = strike.massKg;
            cloud.fireballKg = o.fireballKg;
            cloud.poolKg = o.poolKg;
            cloud.sizeScale = impactScale.sizeScale;
            cloud.massScale = impactScale.massScale;
            cloud.availableSectionsMask = impactScale.availableSectionsMask;
            cloud.hasSectionOffsets = impactScale.hasSectionOffsets;
            cloud.hasSectionHalfExtents = impactScale.hasSectionHalfExtents;
            for (int si = 0; si < 5; ++si) {
                for (int k = 0; k < 3; ++k) {
                    cloud.sectionOffsetsBodyM[si][k] = impactScale.sectionOffsets[si][k];
                    cloud.sectionHalfExtentsM[si][k] = impactScale.sectionHalfExtents[si][k];
                }
            }
            cloud.surface = o.surface;
            cloud.hullDisintegrated = e.destruction.hullRetired;
            cloud.deformOnly = (impactRegime == dmg::ImpactRegime::DeformOnly);
            if (e.damage) {
                const auto& secs = e.damage->airframe().sections;
                const auto& stSecs = e.damage->sections();
                for (std::size_t si = 0; si < secs.size() && si < stSecs.size(); ++si) {
                    if (!stSecs[si].separated) continue;
                    if (secs[si].name == "nose") cloud.alreadySeparatedMask |= (1u << 0);
                    else if (secs[si].name == "centre") cloud.alreadySeparatedMask |= (1u << 1);
                    else if (secs[si].name == "left wing") cloud.alreadySeparatedMask |= (1u << 2);
                    else if (secs[si].name == "right wing") cloud.alreadySeparatedMask |= (1u << 3);
                    else if (secs[si].name == "tail") cloud.alreadySeparatedMask |= (1u << 4);
                }
            }
            debrisField_.spawnImpactCloud(cloud, debrisRng_);
        }
    }

    // its fuel's fire: the mist's fireball, moving as what left the strike does, and what burns on where it lies - from
    // a tank of its own where its damage data names one (the viewer hangs the flame there)
    const bool waterShattered = (destructionMode_ == DestructionModeV1::LightweightDebris && o.surface == dmg::SurfaceKind::Water &&
                                 e.destruction.hullRetired);
    if (o.fireballKg > 0.0 || ev.rateKgS > 0.0) {
        std::string component = "fuel";
        if (e.damage) {
            for (const auto& c : e.damage->airframe().components)
                if (c.kind == "fuel" && (c.section < 0 || !e.damage->sections()[static_cast<std::size_t>(c.section)].separated)) {
                    component = c.name;
                    break;
                }
        } else if (e.info.type.rfind("debris:", 0) == 0) {
            // a piece (debris:<aircraft>:<section>:<offset>): a tank of its section, as its aircraft's damage data has it
            const auto second = e.info.type.find(':', 7);
            const auto third = second == std::string::npos ? second : e.info.type.find(':', second + 1);
            const auto af = second == std::string::npos ? airframes_.end() : airframes_.find(e.info.type.substr(7, second - 7));
            if (af != airframes_.end() && third != std::string::npos) {
                const std::string section = e.info.type.substr(second + 1, third - second - 1);
                for (const auto& c : af->second->components)
                    if (c.kind == "fuel" && c.section >= 0 && af->second->sections[static_cast<std::size_t>(c.section)].name == section) {
                        component = c.name;
                        break;
                    }
            }
        }
        ipc::EngagementEvent fire = engagementEvent(e, ipc::EngagementKind::Fire, component);
        const bool steepLandDisintegrated = (destructionMode_ == DestructionModeV1::LightweightDebris &&
                                             o.surface != dmg::SurfaceKind::Water && e.destruction.hullRetired);
        for (int k = 0; k < 3; ++k) {
            fire.velocityEcef[k] = waterShattered ? ((&o.after.x)[k] * 0.18)
                                                  : (steepLandDisintegrated ? ((&o.after.x)[k] * 0.40) : (&o.after.x)[k]);
            fire.normalEcef[k] = (&normal.x)[k]; // (on the ground: the viewer's fireball a hemisphere, rolling on along it)
        }
        // High-speed ocean crash produces a brief, water-quenched localized fuel flash scaled to aircraft mass
        // rising inside the towering white water spire — unmistakably calmer than a terrestrial crash fireball!
        const double maxWaterFlashKg = std::clamp(5.5 * impactScale.massScale, 0.4, 22.0);
        fire.amountKg = waterShattered ? std::min(o.fireballKg * 0.015, maxWaterFlashKg) : o.fireballKg;
        fire.rateKgS = waterShattered ? 0.0 : ev.rateKgS;
        fire.massKg = fire.rateKgS;
        engage(fire);
        if (fire.rateKgS > 0.0) {
            e.wreckFireName = component;
            e.wreckFireUntilS = simTime_ + o.poolKg / fire.rateKgS;
        }
    }
}

void World::engage(const ipc::EngagementEvent& event) {
    engagement_.push_back(event);
    if (publisher_) publisher_->publishEvent(event); // (a live viewer draws it as it happens)
    // (recorded as it happens: the reader gives it to the frame that follows - G7)
    if (recorder_.isOpen()) recorder_.writeEvent(event);
    if (event.kind == static_cast<std::uint8_t>(ipc::EngagementKind::Detonation) && event.amountKg > 0.0) {
        ipc::CombatVfxEventWireV1 sw{};
        sw.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::DetonationShockwave);
        sw.sourceVehicleId = event.slot;
        for (int k = 0; k < 3; ++k) {
            sw.positionEcef[k] = event.positionEcef[k];
            sw.velocityEcef[k] = event.velocityEcef[k];
        }
        sw.magnitude = static_cast<float>(event.amountKg);
        sw.param = static_cast<float>(std::clamp(14.0 * std::cbrt(event.amountKg), 12.0, 95.0));
        pushCombatVfxEvent(sw);
    }
}

std::vector<ipc::EngagementEvent> World::takeEngagementEvents() {
    std::vector<ipc::EngagementEvent> out;
    out.swap(engagement_);
    return out;
}

std::optional<std::uint32_t> World::vehicleStreamSlot(std::uint32_t id) const noexcept {
    const auto* e=entry(id);
    if(!e || !e->info.alive)return std::nullopt;
    return static_cast<std::uint32_t>(e->slot);
}

const ms::damage::VehicleDamage* World::damage(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    return e ? e->damage.get() : nullptr;
}

const ms::damage::VehicleDestructionState* World::destructionState(std::uint32_t id) const noexcept {
    if (const Entry* e = entry(id)) return &e->destruction;
    const auto it = retiredDestruction_.find(id);
    return it != retiredDestruction_.end() ? &it->second.state : nullptr;
}

ms::damage::V3 World::terrainNormalAt(double latRad, double lonRad) const noexcept {
    const double sl = std::sin(latRad), cl = std::cos(latRad), so = std::sin(lonRad), co = std::cos(lonRad);
    const ms::damage::V3 north{-sl * co, -sl * so, cl};
    const ms::damage::V3 east{-so, co, 0.0};
    const ms::damage::V3 up{cl * co, cl * so, sl};
    if (ground_ && std::isfinite(ground_->resolutionM())) {
        const double h = std::clamp(ground_->resolutionM(), 5.0, 60.0);
        const double dn = h / 6371000.0;
        const double de = h / (6371000.0 * std::max(cl, 1e-6));
        const double slopeN = (ground_->heightAboveEllipsoidM(latRad + dn, lonRad) -
                               ground_->heightAboveEllipsoidM(latRad - dn, lonRad)) /
                              (2.0 * h);
        const double slopeE = (ground_->heightAboveEllipsoidM(latRad, lonRad + de) -
                               ground_->heightAboveEllipsoidM(latRad, lonRad - de)) /
                              (2.0 * h);
        if (std::isfinite(slopeN) && std::isfinite(slopeE)) {
            const ms::damage::V3 n = ms::damage::normalized(north * (-slopeN) + east * (-slopeE) + up);
            if (ms::damage::length(n) > 0.5) return n;
        }
    }
    return up;
}

ms::damage::SurfaceKind World::detectImpactSurface(const sim::VehicleState& state,
                                                   const ms::damage::V3* normalEcef) const noexcept {
    if (impactSurfaceOverride_) return *impactSurfaceOverride_;
    double groundH = 0.0;
    bool haveGround = false;
    if (ground_) {
        groundH = ground_->heightAboveEllipsoidM(state.latitudeRad, state.longitudeRad);
        haveGround = std::isfinite(groundH);
        if (terrain_ && haveGround && groundH <= 0.25) return ms::damage::SurfaceKind::Water;
    }
    const double sl = std::sin(state.latitudeRad), cl = std::cos(state.latitudeRad);
    const double so = std::sin(state.longitudeRad), co = std::cos(state.longitudeRad);
    const ms::damage::V3 up{cl * co, cl * so, sl};
    const ms::damage::V3 n = (normalEcef && ms::damage::length(*normalEcef) > 0.5)
                                 ? ms::damage::normalized(*normalEcef)
                                 : terrainNormalAt(state.latitudeRad, state.longitudeRad);
    const double cosSlope = std::clamp(ms::damage::dot(n, up), 0.0, 1.0);
    // Steep mountain faces (>= 22 deg) and alpine ridges (>= 1800 m MSL and >= 12 deg) are exposed rock.
    if (cosSlope <= 0.92718385 || (haveGround && groundH >= 1800.0 && cosSlope <= 0.9781476)) {
        return ms::damage::SurfaceKind::Rock;
    }
    return ms::damage::SurfaceKind::Soil;
}

void World::evaluateUnsectionedDetonationTargets(const Detonation& d, const ms::damage::Warhead& warhead,
                                                 const ms::damage::V3& burstAt,
                                                 const std::vector<sim::VehicleState>& states,
                                                 const Entry* weapon, std::vector<ipc::EngagementEvent>& out) {
    if (destructionMode_ != DestructionModeV1::LightweightDebris) return;
    for (std::size_t slot = 0; slot < states.size() && slot < entries_.size(); ++slot) {
        Entry* e = entries_[slot].get();
        if (!e || !e->info.alive || e == weapon || e->info.role != ms::Role::Aircraft || e->destruction.hullRetired) continue;
        if (airframes_.find(e->info.aircraft) != airframes_.end()) continue;

        const sim::VehicleState& s = states[slot];
        const ms::damage::V3 pos = v3(s.positionEcef);
        const double miss = ms::damage::length(burstAt - pos);
        if (!std::isfinite(miss) || miss > kDamageReachM) continue;

        auto& model = pool_->vehicle(slot);
        const sim::EnergyOnBoard aboard = model.energy();
        const double massKg = (std::isfinite(aboard.massKg) && aboard.massKg > 0.005) ? aboard.massKg : 1.0;
        const double fuelKg = std::isfinite(aboard.fuelKg) ? std::max(aboard.fuelKg, 0.0) : 0.0;
        const AirframeScale scale = computeAirframeScale(nullptr, model, massKg);

        double ambientPa = 101325.0;
        double ambientK = 288.15;
        if (const auto matter = captureMatter(*e, model)) {
            ambientPa = matter->pressurePa;
            ambientK = matter->temperatureK;
        } else {
            const double alt = std::max(s.altitudeMslM, 0.0);
            ambientK = std::max(216.65, 288.15 - 0.0065 * alt);
            ambientPa = 101325.0 * std::pow(ambientK / 288.15, 5.25588);
        }

        const double effRange = std::max(miss - 0.45 * scale.hitRadiusM, 0.25);
        const auto blast = ms::damage::blastAt(std::max(warhead.tntKg, 0.0), effRange, ambientPa, ambientK);
        const double solidAngleShare =
            std::clamp((scale.hitRadiusM * scale.hitRadiusM) / (4.0 * std::max(miss, 0.35) * std::max(miss, 0.35)), 0.0, 1.0);
        const double expectedFrags = static_cast<double>(std::max(warhead.fragments, 0)) * solidAngleShare;
        const int struckFrags = static_cast<int>(std::round(expectedFrags));

        const bool microDrone = (massKg < 50.0);
        const bool killed = microDrone
                                ? (blast.overpressurePa >= 18000.0 || expectedFrags >= 1.0 ||
                                   (warhead.tntKg >= 0.5 && miss <= std::max(scale.hitRadiusM * 3.5, 3.0)))
                                : (blast.overpressurePa >= 85000.0 || expectedFrags >= 5.0 ||
                                   (blast.overpressurePa >= 40000.0 && expectedFrags >= 2.0));
        const bool damaged = !killed && (blast.overpressurePa >= (microDrone ? 8000.0 : 25000.0) || expectedFrags >= 1.0);
        if (!killed && !damaged) continue;

        auto hitEv = engagementEvent(*e, ipc::EngagementKind::Hit, d.store);
        hitEv.target = weapon ? static_cast<std::uint32_t>(weapon->slot) + 1u : 0u;
        hitEv.index = static_cast<std::uint32_t>(std::max(struckFrags, 1));
        out.push_back(hitEv);

        const ms::damage::V3 velEcef = rotate(s, v3(s.velocityBodyMs));
        if (killed) {
            e->destruction.tier = ms::damage::DestructionTier::CatastrophicKill;
            e->destruction.grade = ms::damage::DamageGrade::CatastrophicKill;
            e->destruction.cause = (fuelKg > 10.0) ? ms::damage::CatastrophicCause::UllageOverpressure
                                                   : ms::damage::CatastrophicCause::StructuralCollapse;
            e->destruction.hullRetired = true;
            e->destruction.overallDamage = 1.0;
            e->destruction.scorchIntensity = 1.0;

            if (fuelKg > 0.5) {
                auto fire = engagementEvent(*e, ipc::EngagementKind::Fire, "fuel");
                fire.amountKg = std::min(fuelKg * 0.45, std::clamp(220.0 * scale.massScale, 15.0, 350.0));
                fire.rateKgS = 0.0;
                fire.massKg = 0.0;
                for (int k = 0; k < 3; ++k) {
                    fire.positionEcef[k] = s.positionEcef[k];
                    fire.velocityEcef[k] = (&velEcef.x)[k];
                }
                out.push_back(fire);
            }

            CatastrophicSpawn spawn;
            spawn.ownerVehicleId = e->info.id;
            std::copy_n(s.positionEcef, 3, spawn.positionEcef);
            spawn.velocityEcef[0] = velEcef.x; spawn.velocityEcef[1] = velEcef.y; spawn.velocityEcef[2] = velEcef.z;
            std::copy_n(s.rotationBodyToEcef, 9, spawn.rotationBodyToEcef);
            std::copy_n(s.angularRateBodyRadS, 3, spawn.angularRateBodyRadS);
            spawn.airframeMassKg = massKg;
            spawn.remainingFuelKg = fuelKg;
            spawn.explosionTntKg = microDrone ? std::clamp(warhead.tntKg * 0.12, 0.05, 1.5)
                                              : std::clamp(warhead.tntKg * 0.6 + fuelKg * 0.004, 2.0, 18.0);
            spawn.radiusM = std::clamp(scale.hitRadiusM, 0.12, 24.0);
            spawn.sizeScale = scale.sizeScale;
            spawn.massScale = scale.massScale;
            spawn.availableSectionsMask = 0;
            debrisField_.spawnCatastrophicKill(spawn, debrisRng_);

            // VIS-M11 Pilot Ejection Sequence: manned aircraft suffering midair destruction above 25 m AGL
            // with surviving crew triggers canopy jettison + rocket seat + inflated main parachute.
            const bool isUav = (e->info.aircraft == "rq4b" || e->info.aircraft == "skua" ||
                                e->info.aircraft == "cf2" || e->info.aircraft == "iris");
            const double aglM = s.altitudeAglM;
            if (!microDrone && !isUav && !e->crewLost && !e->crewEjected && massKg >= 400.0 &&
                std::isfinite(aglM) && aglM >= 25.0) {
                PilotEjectionSpawn ej;
                ej.ownerVehicleId = e->info.id;
                std::copy_n(s.positionEcef, 3, ej.positionEcef);
                ej.velocityEcef[0] = velEcef.x; ej.velocityEcef[1] = velEcef.y; ej.velocityEcef[2] = velEcef.z;
                std::copy_n(s.rotationBodyToEcef, 9, ej.rotationBodyToEcef);
                debrisField_.spawnPilotEjection(ej, debrisRng_);
                e->crewEjected = true;
            }

            for (int eng = 0; eng < std::max(s.engineCount, 1); ++eng) model.seizeEngine(eng);
            if (!microDrone && !e->crewLost) {
                e->crewLost = true;
                out.push_back(engagementEvent(*e, ipc::EngagementKind::CrewLost, "crew"));
            }
            recordEngagement("damage", *e, e->info.id, microDrone ? "catastrophic_breakup" : "ullage_explosion", true);
            LOG_INFO("session") << e->info.name << " (unsectioned, " << massKg << " kg, " << fuelKg
                                << " kg fuel): catastrophic mid-air kill at " << miss << " m ("
                                << blast.overpressurePa * 1e-3 << " kPa, ~" << struckFrags << " frags)";
        } else {
            if (e->destruction.tier < ms::damage::DestructionTier::Damaged)
                e->destruction.tier = ms::damage::DestructionTier::Damaged;
            e->destruction.grade = std::max(e->destruction.grade, ms::damage::DamageGrade::FireAndStall);
            e->destruction.overallDamage = std::max(e->destruction.overallDamage, 0.65);
            e->destruction.scorchIntensity = std::max(e->destruction.scorchIntensity, 0.70);

            HitBurstSpawn hb;
            hb.ownerVehicleId = e->info.id;
            std::copy_n(s.positionEcef, 3, hb.positionEcef);
            hb.velocityEcef[0] = velEcef.x; hb.velocityEcef[1] = velEcef.y; hb.velocityEcef[2] = velEcef.z;
            const ms::damage::V3 exitDir = ms::damage::normalized(pos - burstAt);
            hb.exitDirEcef[0] = exitDir.x; hb.exitDirEcef[1] = exitDir.y; hb.exitDirEcef[2] = exitDir.z;
            hb.sizeScale = scale.sizeScale;
            hb.fragmentsStriking = std::max(struckFrags, 2);
            hb.panelsTorn = 1;
            hb.grade = ms::damage::DamageGrade::FireAndStall;
            hb.fiery = (fuelKg > 5.0);
            debrisField_.spawnHitBurst(hb, debrisRng_);

            if (s.engineCount > 0) model.seizeEngine(0);
            if (fuelKg > 5.0) {
                auto fire = engagementEvent(*e, ipc::EngagementKind::Fire, "fuel");
                fire.amountKg = 0.0;
                fire.rateKgS = 0.65;
                fire.massKg = 0.65;
                out.push_back(fire);
            }
        }
    }
}

void World::applySlidePose(std::size_t slot, sim::VehicleState& state) const noexcept {
    if (slot >= entries_.size()) return;
    const Entry* e = entries_[slot].get();
    if (!e || !e->slidePoseActive) return;
    state = e->slideState;
}

ipc::DebrisFrameV1 World::collectDebrisFrame() const {
    ipc::DebrisFrameV1 frame;
    frame.simTime = simTime_;
    debrisField_.fillWire(frame.bodies);
    for (std::size_t s = 0; s < entries_.size(); ++s) {
        const Entry* e = entries_[s].get();
        if (!e || !e->info.alive) continue;
        if (e->destruction.tier == ms::damage::DestructionTier::Intact && !e->destruction.hullRetired &&
            e->destruction.overallDamage <= 0.0 && e->destruction.scorchIntensity <= 0.0)
            continue;
        double liveFuel = e->destruction.wreckFuelKg;
        if (e->slidePoseActive) {
            liveFuel = e->slideState.fuelKg;
        } else if (pool_ && s < pool_->states().size()) {
            liveFuel = pool_->states()[s].fuelKg;
        }
        frame.vehicles.push_back(ms::damage::toWire(e->destruction, static_cast<std::uint32_t>(s), e->info.id, e->info.generation, liveFuel));
    }
    for (const auto& [id, rec] : retiredDestruction_) {
        frame.vehicles.push_back(ms::damage::toWire(rec.state, rec.slot, id, rec.generation, 0.0));
    }
    return frame;
}

void World::retireDestroyedVehicles() {
    if (destructionMode_ != DestructionModeV1::LightweightDebris) return;
    std::vector<std::uint32_t> doomed;
    for (const auto& up : entries_) {
        if (up && up->info.alive && up->destruction.hullRetired) doomed.push_back(up->info.id);
    }
    for (const std::uint32_t id : doomed) {
        if (const Entry* e = entry(id)) {
            retiredDestruction_[id] = RetiredDestructionRecord{static_cast<std::uint32_t>(e->slot), e->info.generation, e->destruction};
        }
        removeVehicle(id);
    }
}

void World::evaluateEntryDestruction(Entry& e, const ms::damage::Impact* impact, double pressurePa, int newlySeparated,
                                     double dtS, std::vector<ipc::EngagementEvent>* events) {
    if (!e.damage || e.info.role != ms::Role::Aircraft) return;
    const auto& a = e.damage->airframe();
    auto& model = pool_->vehicle(e.slot);
    ms::damage::DestructionStepInput stepIn;
    stepIn.damage = e.damage.get();
    stepIn.airPressurePa = std::isfinite(pressurePa) && pressurePa > 0.0 ? pressurePa : 101325.0;
    stepIn.newlySeparatedCount = newlySeparated;
    stepIn.dtS = dtS;
    stepIn.engineFireActive = e.destruction.engineFireActive;
    stepIn.engineFireSection = e.destruction.engineFireSection;
    stepIn.engineFireRateKgS = e.destruction.engineFireRateKgS;
    if (impact) {
        stepIn.fragmentsStriking = impact->fragmentsStriking;
        stepIn.hitFromBody = impact->fromBody;
        stepIn.hasHitDirection = ms::damage::length(impact->fromBody) > 1e-6;
    }

    // Max blast overpressure across struck panels and per-section hit energy.
    std::vector<double> sectionBlastPa(a.sections.size(), 0.0);
    std::vector<double> sectionBlastWeightedSum(a.sections.size(), 0.0);
    std::vector<double> sectionBlastAreaSum(a.sections.size(), 0.0);
    std::vector<double> sectionEnergyJ(a.sections.size(), 0.0);
    if (impact) {
        for (const auto& p : impact->panels) {
            stepIn.maxBlastOverpressurePa = std::max(stepIn.maxBlastOverpressurePa, p.overpressurePa);
            if (p.panel >= 0 && static_cast<std::size_t>(p.panel) < a.panels.size()) {
                const auto& panel = a.panels[static_cast<std::size_t>(p.panel)];
                const int sec = panel.section;
                if (sec >= 0 && static_cast<std::size_t>(sec) < sectionBlastPa.size()) {
                    const double area = std::max(panel.areaM2, 0.25);
                    sectionBlastWeightedSum[static_cast<std::size_t>(sec)] += p.overpressurePa * area;
                    sectionBlastAreaSum[static_cast<std::size_t>(sec)] += area;
                    sectionBlastPa[static_cast<std::size_t>(sec)] = std::max(sectionBlastPa[static_cast<std::size_t>(sec)], p.overpressurePa);
                }
            }
        }
        stepIn.hasSectionBlast = true;
        for (std::size_t s = 0; s < sectionBlastPa.size() && s < stepIn.sectionBlastPa.size(); ++s) {
            // For non-root centre fuselage collapse, use area-weighted mean blast across struck centre panels
            // so a localized blast on one outer wing-root strake corner does not crush the entire fuselage box.
            const bool isCentre = !a.sections[s].hasRoot;
            stepIn.sectionBlastPa[s] = (isCentre && sectionBlastAreaSum[s] > 0.0)
                                           ? (sectionBlastWeightedSum[s] / sectionBlastAreaSum[s])
                                           : sectionBlastPa[s];
        }
        for (const auto& c : impact->components) {
            if (c.component >= 0 && static_cast<std::size_t>(c.component) < a.components.size()) {
                const int sec = a.components[static_cast<std::size_t>(c.component)].section;
                if (sec >= 0 && static_cast<std::size_t>(sec) < sectionEnergyJ.size())
                    sectionEnergyJ[static_cast<std::size_t>(sec)] += c.energyJ;
            }
        }
    }

    // Populate actual fuel-tank ullage state (B-58 / VIS-M11b: aggregate multi-box tanks by physical tank index
    // with true section tank capacity, separating centre fuselage main tanks from outboard wet wing fuel cells).
    std::map<int, double> trueTankCapacityKg;
    for (const auto& sec : a.sections) {
        for (const auto& st : sec.tanks) {
            if (st.index >= 0 && st.capacityKg > 0.0) trueTankCapacityKg[st.index] = st.capacityKg;
        }
    }
    double totalFuelKg = 0.0;
    std::set<int> burningSections;
    double activeFuelFireRateKgS = 0.0;
    for (const auto& [tankIdx, tankState] : e.damage->tanks()) {
        if (tankState.burning && tankState.component >= 0 && static_cast<std::size_t>(tankState.component) < a.components.size()) {
            burningSections.insert(a.components[static_cast<std::size_t>(tankState.component)].section);
            if (const auto fr = e.fireRates.find(tankIdx); fr != e.fireRates.end()) {
                activeFuelFireRateKgS += std::min(fr->second, ms::damage::kBurnMostKgS);
            }
        }
    }
    stepIn.activeFuelFireRateKgS = activeFuelFireRateKgS;
    std::map<int, std::size_t> tankSlotByIndex;
    for (std::size_t compIdx = 0; compIdx < a.components.size(); ++compIdx) {
        const auto& comp = a.components[compIdx];
        if (comp.kind != "fuel" || comp.tank < 0) continue;
        if (comp.section >= 0 && static_cast<std::size_t>(comp.section) < e.damage->sections().size() &&
            e.damage->sections()[static_cast<std::size_t>(comp.section)].separated)
            continue;
        auto [itSlot, inserted] = tankSlotByIndex.emplace(comp.tank, stepIn.tanks.size());
        if (inserted) {
            ms::damage::TankUllageInput ti;
            ti.tankIndex = comp.tank;
            ti.section = comp.section;
            ti.isCentreSection = (comp.section < 0 || static_cast<std::size_t>(comp.section) >= a.sections.size() ||
                                  !a.sections[static_cast<std::size_t>(comp.section)].hasRoot);
            const auto capIt = trueTankCapacityKg.find(comp.tank);
            ti.capacityKg = (capIt != trueTankCapacityKg.end()) ? capIt->second : comp.fuelKg;
            if (static_cast<std::size_t>(comp.tank) < e.damageReads.tanks.size() && e.damageReads.tanks[static_cast<std::size_t>(comp.tank)].valid())
                ti.fuelKg = std::max(0.0, e.damageReads.tanks[static_cast<std::size_t>(comp.tank)].get() * kLbsToKg);
            else
                ti.fuelKg = 0.5 * ti.capacityKg;
            if (ti.capacityKg < ti.fuelKg) ti.capacityKg = ti.fuelKg;
            totalFuelKg += ti.fuelKg;
            const auto tankIt = e.damage->tanks().find(comp.tank);
            ti.burning = tankIt != e.damage->tanks().end() && tankIt->second.burning;
            stepIn.tanks.push_back(ti);
        }
        auto& ti = stepIn.tanks[itSlot->second];
        if (impact) {
            // Compute local blast overpressure at THIS tank box's own 3D position from adjacent struck panels,
            // accounting for structural fuselage skin attenuation for internal baffled centre tanks vs wet wing cells.
            double localBlastPa = 0.0;
            bool adjacentTorn = false;
            const double searchRadiusM = ti.isCentreSection ? 1.85 : 2.10;
            for (const auto& p : impact->panels) {
                if (p.panel < 0 || static_cast<std::size_t>(p.panel) >= a.panels.size()) continue;
                const auto& panel = a.panels[static_cast<std::size_t>(p.panel)];
                if (panel.section != comp.section) continue;
                const double dist = ms::damage::length(panel.middle() - comp.centre);
                if (dist <= searchRadiusM) {
                    const double w = 1.0 / (1.0 + 0.35 * dist * dist);
                    localBlastPa = std::max(localBlastPa, p.overpressurePa * w);
                    if (e.damage->panelTorn(p.panel)) adjacentTorn = true;
                }
            }
            if (localBlastPa <= 0.0 && comp.section >= 0 && static_cast<std::size_t>(comp.section) < sectionBlastPa.size()) {
                localBlastPa = sectionBlastPa[static_cast<std::size_t>(comp.section)] * (ti.isCentreSection ? 0.35 : 0.65);
            }
            // Internal fuselage tanks sit behind outer skin + frames + equipment bays unless adjacent panels tear open.
            const double boxBlast = (ti.isCentreSection && !adjacentTorn) ? (localBlastPa * 0.45) : localBlastPa;
            ti.blastOverpressurePa = std::max(ti.blastOverpressurePa, boxBlast);
            for (const auto& ch : impact->components) {
                if (ch.component == static_cast<int>(compIdx)) {
                    ti.hitCount += std::max(ch.hits, ch.energyJ > 0.0 ? 1 : 0);
                    ti.hitEnergyJ += ch.energyJ;
                    ti.fastestFragmentMs = std::max(ti.fastestFragmentMs, ch.fastestMs);
                }
            }
        }
    }
    if (totalFuelKg <= 0.0) {
        const double aboardFuel = model.energy().fuelKg;
        if (std::isfinite(aboardFuel) && aboardFuel > 0.0) totalFuelKg = aboardFuel;
    }
    stepIn.totalRemainingFuelKg = totalFuelKg;

    // Populate actual carried HE ordnance & gun HEI ammunition for sympathetic cook-off (B-58).
    if (!storeCards_.empty()) {
        for (const auto& st : e.ms.stores()) {
            if (st.status != ms::StoreStatus::Loaded || !st.store || !st.store[0]) continue;
            const auto cardIt = storeCards_.find(std::string(st.store));
            if (cardIt == storeCards_.end() || !cardIt->second) continue;
            const auto wh = ms::damage::warheadOf(*cardIt->second);
            if (!wh || !(wh->explosiveKg > 0.01)) continue;
            int sec = -1;
            for (std::size_t si = 0; si < a.sections.size(); ++si) {
                if (std::find(a.sections[si].stations.begin(), a.sections[si].stations.end(), st.station) != a.sections[si].stations.end()) {
                    sec = static_cast<int>(si);
                    break;
                }
            }
            ms::damage::CarriedOrdnanceInput ord;
            ord.section = sec;
            ord.explosiveKg = wh->explosiveKg;
            ord.onFireSection = (sec >= 0 && burningSections.count(sec) > 0) || !burningSections.empty();
            if (sec >= 0 && static_cast<std::size_t>(sec) < sectionBlastPa.size()) {
                ord.blastOverpressurePa = sectionBlastPa[static_cast<std::size_t>(sec)];
                ord.hitEnergyJ = sectionEnergyJ[static_cast<std::size_t>(sec)];
            } else {
                ord.blastOverpressurePa = stepIn.maxBlastOverpressurePa;
            }
            stepIn.ordnance.push_back(ord);
        }
    }

    const bool allowCatastrophic = (destructionMode_ == DestructionModeV1::LightweightDebris);
    const auto outcome = ms::damage::evaluateDestruction(e.destruction, stepIn, allowCatastrophic, e.destructionRng);

    // Apply progressive thermal root weakening from active bay fires (LightweightDebris mode only).
    if (allowCatastrophic) {
        for (std::size_t s = 0; s < a.sections.size() && s < outcome.thermalStrengthDelta.size(); ++s) {
            if (outcome.thermalStrengthDelta[s] > 0.0) {
                e.damage->weakenSectionThermal(static_cast<int>(s), outcome.thermalStrengthDelta[s]);
            }
        }
    }

    // Localized outboard wing-tank ullage blow-off -> shears THAT wing cleanly into Grade 3 StructuralBreakup!
    if (allowCatastrophic && !outcome.catastrophicTriggered && outcome.rupturedWingSection >= 0 &&
        static_cast<std::size_t>(outcome.rupturedWingSection) < a.sections.size() &&
        !e.damage->sections()[static_cast<std::size_t>(outcome.rupturedWingSection)].separated) {
        if (e.damage->separate(outcome.rupturedWingSection)) {
            separatedAt(e, outcome.rupturedWingSection, nullptr, nullptr, events, true);
            if (static_cast<std::size_t>(outcome.rupturedWingSection) < e.destruction.sectionDamage.size())
                e.destruction.sectionDamage[static_cast<std::size_t>(outcome.rupturedWingSection)] = 1.0;
            e.destruction.tier = ms::damage::DestructionTier::StructuralBreakup;
            e.destruction.grade = std::max(e.destruction.grade, ms::damage::DamageGrade::StructuralBreakup);
            LOG_INFO("session") << e.info.name << ": wing fuel-cell ullage rupture sheared "
                                << a.sections[static_cast<std::size_t>(outcome.rupturedWingSection)].name
                                << " (Grade 3 StructuralBreakup)";
        }
    }
    if (allowCatastrophic && impact && impact->fragmentsStriking > 0 && !outcome.catastrophicTriggered) {
        int holedTanks = 0, burningTanks = 0;
        for (const auto& [tiIdx, tState] : e.damage->tanks()) {
            (void)tiIdx;
            if (tState.holeM2 > 0.0) ++holedTanks;
            if (tState.burning) ++burningTanks;
        }
        LOG_INFO("session") << e.info.name << ": damage grade=" << static_cast<int>(e.destruction.grade)
                            << " aspect=" << static_cast<int>(e.destruction.hitAspect)
                            << " frags=" << impact->fragmentsStriking
                            << " engineFire=" << (e.destruction.engineFireActive ? 1 : 0)
                            << " holedTanks=" << holedTanks << " burningTanks=" << burningTanks
                            << " engineOut=" << (e.damage->anyEngineOut() ? 1 : 0);
    }
    if (!outcome.catastrophicTriggered) return;

    // --- Catastrophic mid-air disintegration (Tier 3 / Grade 4, B-58) ---
    sim::VehicleState st;
    model.state(st);
    const double massKg = std::isfinite(model.energy().massKg) && model.energy().massKg > 0.01 ? model.energy().massKg : 8000.0;
    const AirframeScale catScale = computeAirframeScale(&a, model, massKg);
    const ms::damage::V3 velEcef = rotate(st, v3(st.velocityBodyMs));

    const auto emit = [&](const ipc::EngagementEvent& ev) {
        if (events) events->push_back(ev);
        else engage(ev);
    };
    if (outcome.explosionTntKg > 0.1) {
        auto det = engagementEvent(e, ipc::EngagementKind::Detonation,
                                   outcome.cause == ms::damage::CatastrophicCause::SympatheticCookoff ? "cookoff" : "ullage");
        det.amountKg = outcome.explosionTntKg;
        det.massKg = outcome.explosionTntKg * 2.0;
        for (int k = 0; k < 3; ++k) {
            det.positionEcef[k] = st.positionEcef[k];
            det.velocityEcef[k] = (&velEcef.x)[k];
        }
        emit(det);
    }
    if (outcome.fireballFuelKg > 0.5) {
        auto fire = engagementEvent(e, ipc::EngagementKind::Fire, "fuel");
        // Immediate aerosolised vapour fireball mass scaled to aircraft size; the remainder burns on tumbling chunks in DebrisField.
        const double maxMidairFbKg = std::clamp(220.0 * catScale.massScale, 15.0, 950.0);
        fire.amountKg = std::min(outcome.fireballFuelKg, maxMidairFbKg);
        fire.rateKgS = 0.0;
        fire.massKg = 0.0;
        for (int k = 0; k < 3; ++k) {
            fire.positionEcef[k] = st.positionEcef[k];
            fire.velocityEcef[k] = (&velEcef.x)[k];
        }
        emit(fire);
    }

    CatastrophicSpawn spawn;
    spawn.ownerVehicleId = e.info.id;
    std::copy_n(st.positionEcef, 3, spawn.positionEcef);
    spawn.velocityEcef[0] = velEcef.x; spawn.velocityEcef[1] = velEcef.y; spawn.velocityEcef[2] = velEcef.z;
    std::copy_n(st.rotationBodyToEcef, 9, spawn.rotationBodyToEcef);
    std::copy_n(st.angularRateBodyRadS, 3, spawn.angularRateBodyRadS);
    spawn.airframeMassKg = massKg;
    spawn.remainingFuelKg = totalFuelKg;
    spawn.explosionTntKg = std::max(outcome.explosionTntKg, 3.0 * std::clamp(catScale.massScale, 0.15, 2.5));
    spawn.radiusM = std::clamp(0.5 * std::max(catScale.lengthM, catScale.spanM), 0.15, 28.0);
    spawn.sizeScale = catScale.sizeScale;
    spawn.massScale = catScale.massScale;
    spawn.availableSectionsMask = catScale.availableSectionsMask;
    spawn.hasSectionOffsets = catScale.hasSectionOffsets;
    spawn.hasSectionHalfExtents = catScale.hasSectionHalfExtents;
    for (int si = 0; si < 5; ++si) {
        for (int k = 0; k < 3; ++k) {
            spawn.sectionOffsetsBodyM[si][k] = catScale.sectionOffsets[si][k];
            spawn.sectionHalfExtentsM[si][k] = catScale.sectionHalfExtents[si][k];
        }
    }
    if (e.damage) {
        static constexpr const char* kNames[5] = {"nose", "centre", "left wing", "right wing", "tail"};
        for (int si = 0; si < 5; ++si) {
            const int idx = e.damage->airframe().section(kNames[si]);
            if (idx >= 0 && static_cast<std::size_t>(idx) < e.damage->sections().size() &&
                e.damage->sections()[static_cast<std::size_t>(idx)].separated) {
                spawn.alreadySeparatedMask |= static_cast<std::uint8_t>(1u << si);
            }
        }
    }
    debrisField_.spawnCatastrophicKill(spawn, debrisRng_);

    // VIS-M11 Pilot Ejection Sequence: manned aircraft suffering catastrophic midair breakup above 25 m AGL
    // with surviving crew (!e.crewLost) triggers canopy jettison + rocket seat + drogue/main parachute descent.
    const bool isUav = (e.info.aircraft == "rq4b" || e.info.aircraft == "skua" ||
                        e.info.aircraft == "cf2" || e.info.aircraft == "iris");
    if (!isUav && e.info.role == ms::Role::Aircraft && !e.crewLost && !e.crewEjected &&
        massKg >= 400.0 && std::isfinite(st.altitudeAglM) && st.altitudeAglM >= 25.0) {
        PilotEjectionSpawn ej;
        ej.ownerVehicleId = e.info.id;
        std::copy_n(st.positionEcef, 3, ej.positionEcef);
        ej.velocityEcef[0] = velEcef.x; ej.velocityEcef[1] = velEcef.y; ej.velocityEcef[2] = velEcef.z;
        std::copy_n(st.rotationBodyToEcef, 9, ej.rotationBodyToEcef);
        if (e.damage) {
            for (const auto& comp : e.damage->airframe().components) {
                if (comp.name.find("crew") != std::string::npos || comp.name.find("pilot") != std::string::npos ||
                    comp.name.find("cockpit") != std::string::npos) {
                    ej.cockpitOffsetBodyM[0] = comp.centre.x;
                    ej.cockpitOffsetBodyM[1] = comp.centre.y;
                    ej.cockpitOffsetBodyM[2] = comp.centre.z;
                    break;
                }
            }
        }
        debrisField_.spawnPilotEjection(ej, debrisRng_);
        e.crewEjected = true;
    }

    // Drain remaining fuel tanks, seize engines, mark crew lost, and record native kill event.
    // The destroyed simulation instance is then retired cleanly via retireDestroyedVehicles() once all events publish.
    for (auto& tankProp : e.damageReads.tanks)
        if (tankProp.valid()) tankProp.set(0.0);
    for (int eng = 0; eng < std::max(st.engineCount, 1); ++eng) model.seizeEngine(eng);
    if (!e.crewLost) {
        e.crewLost = true;
        emit(engagementEvent(e, ipc::EngagementKind::CrewLost, "crew"));
    }
    const char* reason = outcome.cause == ms::damage::CatastrophicCause::SympatheticCookoff
                             ? "cookoff"
                             : (outcome.cause == ms::damage::CatastrophicCause::UllageOverpressure ? "ullage_explosion"
                                                                                                  : "catastrophic_breakup");
    recordEngagement("damage", e, e.info.id, reason, true);
    LOG_INFO("session") << e.info.name << ": catastrophic mid-air kill (" << reason << ", " << outcome.explosionTntKg
                        << " kg TNT eq, " << outcome.fireballFuelKg << " kg fireball fuel, " << debrisField_.activeCount()
                        << " active debris bodies)";
}

void World::stepWreckSlidesAndFuel(double dt) {
    if (destructionMode_ != DestructionModeV1::LightweightDebris || !(dt > 0.0)) return;
    for (std::size_t s = 0; s < entries_.size(); ++s) {
        Entry* e = entries_[s].get();
        if (!e || !e->info.alive) continue;
        auto& dst = e->destruction;
        // 1. B-54 fuel burn-down on burning ground/water wrecks.
        if (dst.wreckBurnRateKgS > 0.0 && dst.wreckFuelKg > 0.0) {
            const double burnKg = std::min(dst.wreckFuelKg, dst.wreckBurnRateKgS * dt);
            dst.wreckFuelKg -= burnKg;
            dst.totalFuelBurnedKg += burnKg;
            if (e->damage && !e->damageReads.tanks.empty()) {
                double rem = burnKg;
                for (auto& tankProp : e->damageReads.tanks) {
                    if (!(rem > 0.0) || !tankProp.valid()) continue;
                    const double curKg = std::max(0.0, tankProp.get() * kLbsToKg);
                    const double take = std::min(curKg, rem);
                    tankProp.set((curKg - take) / kLbsToKg);
                    rem -= take;
                }
            }
            if (e->slidePoseActive) e->slideState.fuelKg = std::max(0.0, e->slideState.fuelKg - burnKg);
            if (dst.wreckFuelKg <= 1e-6) {
                dst.wreckFuelKg = 0.0;
                dst.wreckBurnRateKgS = 0.0;
                if (e->wreckFireUntilS > 0.0) {
                    engage(engagementEvent(*e, ipc::EngagementKind::Fire, e->wreckFireName));
                    e->wreckFireUntilS = 0.0;
                }
            }
        }
        // 2. B-54 JoltPhysics 6-DOF ground-wreck belly-slide deceleration along real terrain heightfield
        // (hullRetired vehicles are removed cleanly by retireDestroyedVehicles(); only intact sliding wrecks remain here).
        if (!e->slidePoseActive || !dst.groundSliding) continue;
        ms::damage::V3 pos = v3(e->slidePositionEcef);
        ms::damage::V3 vel = v3(e->slideVelocityEcef);
        ms::damage::V3 normal = ms::damage::normalized(v3(e->slideNormalEcef));
        double nextSpeed = 0.0;
        if (e->slideWreckBodyId != 0) {
            double wp[3], wv[3], wr[9], we[3];
            if (debrisField_.queryGroundWreck(e->slideWreckBodyId, wp, wv, wr, we)) {
                pos = v3(wp);
                vel = v3(wv);
                nextSpeed = ms::damage::length(vel);
                double lat = 0.0, lon = 0.0, h = 0.0;
                ms::damage::geodetic(pos, lat, lon, h);
                const double groundH = ground_ ? ground_->heightAboveEllipsoidM(lat, lon) : 0.0;
                const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
                const ms::damage::V3 up{cl * co, cl * so, sl};
                const ms::damage::V3 north{-sl * co, -sl * so, cl}, east{-so, co, 0.0}, down = up * (-1.0);
                normal = terrainNormalAt(lat, lon);
                const double cosSlope = std::clamp(ms::damage::dot(normal, up), 0.35, 1.0);
                // Per-aircraft belly clearance projected along the local mountain/ground slope normal!
                const double minBellyCgM = std::max(e->slideMinBellyCgM, 0.04) / cosSlope;
                if (h < groundH + minBellyCgM) {
                    pos += up * (groundH + minBellyCgM - h);
                    h = groundH + minBellyCgM;
                }
                std::copy_n(wr, 9, e->slideState.rotationBodyToEcef);
                std::copy_n(we, 3, e->slideState.eulerRad);
                for (int k = 0; k < 3; ++k) {
                    e->slidePositionEcef[k] = (&pos.x)[k];
                    e->slideVelocityEcef[k] = (&vel.x)[k];
                    e->slideNormalEcef[k] = (&normal.x)[k];
                    e->slideState.positionEcef[k] = (&pos.x)[k];
                }
                e->slideState.latitudeRad = lat;
                e->slideState.longitudeRad = lon;
                e->slideState.altitudeMslM = h;
                e->slideState.altitudeAglM = std::max(0.0, h - groundH);
                e->slideState.velocityNedMs[0] = ms::damage::dot(vel, north);
                e->slideState.velocityNedMs[1] = ms::damage::dot(vel, east);
                e->slideState.velocityNedMs[2] = ms::damage::dot(vel, down);
                // Keep velocityBodyMs strictly synchronized so Flow fire-sweep reads real sliding motion (no polka-dot beads!).
                const ms::damage::V3 bodyVel = unrotate(e->slideState, vel);
                e->slideState.velocityBodyMs[0] = bodyVel.x;
                e->slideState.velocityBodyMs[1] = bodyVel.y;
                e->slideState.velocityBodyMs[2] = bodyVel.z;
                e->slideState.airspeedTrueMs = nextSpeed;
                e->slideState.simTime = simTime_;
                dst.slideSpeedMs = nextSpeed;
            }
        }
        if (nextSpeed > 4.0) {
            e->slideSparkAccumS += dt;
            if (e->slideSparkAccumS >= 0.055) {
                e->slideSparkAccumS = 0.0;
                SlideSparkSpawn sp;
                sp.ownerVehicleId = e->info.id;
                std::copy_n(e->slidePositionEcef, 3, sp.positionEcef);
                std::copy_n(e->slideVelocityEcef, 3, sp.velocityEcef);
                sp.normalEcef[0] = normal.x; sp.normalEcef[1] = normal.y; sp.normalEcef[2] = normal.z;
                const bool isBurningWreck = (dst.wreckBurnRateKgS > 0.0 && dst.wreckFuelKg > 0.0);
                sp.sizeScale = e->slideSizeScale;
                sp.massKg = e->slideMassKg;
                sp.surface = dst.surface;
                // Low-energy non-burning belly slide on soil kicks up dirt dust without incandescent fireworks.
                sp.suppressSparks = (nextSpeed < 24.0) || (!isBurningWreck && dst.surface == ms::damage::SurfaceKind::Soil && nextSpeed < 85.0);
                sp.burning = isBurningWreck;
                debrisField_.spawnSlideSparks(sp, debrisRng_);
            }
        } else {
            for (int k = 0; k < 3; ++k) {
                e->slideVelocityEcef[k] = 0.0;
                e->slideState.velocityNedMs[k] = 0.0;
                e->slideState.velocityBodyMs[k] = 0.0;
            }
            e->slideState.airspeedTrueMs = 0.0;
            dst.groundSliding = false;
            dst.slideSpeedMs = 0.0;
        }
    }
}

} // namespace fsim::session
