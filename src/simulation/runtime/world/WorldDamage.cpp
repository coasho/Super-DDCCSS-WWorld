// MS-7g's damage part in the world (docs/architecture/modules/simulation/adr-30-mission-systems.md, G3 - G7): a warhead going off and what it breaks on the
// aircraft near it, then, step by step, what that does as they fly on - their holed tanks leaking (and burning),
// what the damage takes off the aerodynamic force (World::preStep), each section's root against its strength left,
// a failed one leaving with its mass. The physics is ms/damage's; the chances are each vehicle's own damage stream.

#include "simulation/runtime/world/World.h"
#include "simulation/runtime/world/WorldLiquidMaterials.h"
#include "simulation/runtime/world/WorldDamageInternal.h"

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

using namespace damage_detail;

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

constexpr std::uint64_t kFragmentStream = 0x4652'4147ull; // "FRAG": one source population per physical release.
/// A holed tank's fuel is thrown out the way the fragments went through it (hydrodynamic ram: the spray leaves the far
/// wall) at this share of their speed (an estimate: some tens of metres a second behind fragments at 1.5 - 2 km/s)
constexpr double kRamSprayShare = 0.03;

// A boundary transaction has one real application pose and CG. Converting
// every donor before summation avoids adding angular impulses about unlike
// origins. This helper consumes no RNG and changes no source population.
struct PreparedDamageBoundary {
    ms::damage::Impact impact;
    sim::VehicleState encounter;
    std::array<double,3> cg{};
    double pressurePa=0;
    bool liquidAware=false;
    std::vector<ms::damage::VehicleDamage::PointImpulse> contact;
    WorldDamageApplication application;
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

struct WorldDamageMoment {ms::damage::V3 impulseEcef,torqueEcef;};

WorldDamageMoment worldDamageMomentV1(const WorldDamageResponse& donor,const sim::VehicleState& now) {
    using namespace ms::damage;
    const auto& s=donor.encounter;const auto& hit=donor.impact;
    WorldDamageMoment result;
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

PreparedDamageBoundary prepareDamageBoundaryV1(
    const std::vector<WorldDamageResponse>& journal,const std::vector<std::size_t>& donors,
    const sim::VehicleState& now,const std::array<double,3>& cg,
    const ms::damage::Airframe* airframe) {
    using namespace ms::damage;
    PreparedDamageBoundary result;result.encounter=now;result.cg=cg;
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
    if(!damageContinuation_)damageContinuation_=std::make_shared<WorldDamageContinuation>();
    WorldDamageResponse response;response.recipient=victim->info.id;response.recipientGeneration=victim->info.generation;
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
    {
        double ambK = 288.15, ambPa = 101325.0, ambRho = 1.225;
        isaAtmosphereAtAltitude(s.altitudeMslM, environment_, ambK, ambPa, ambRho);
        (void)ambK;
        (void)ambRho;
        f.airPressurePa = ambPa;
    }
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
    bool materialOriginMoment,bool liquidAware,const WorldDamageApplication* prepared) {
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
    std::vector<const WorldDamageResponse*> changeDonors;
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
            if (const auto tacticalDir = *library / "tactical"; std::filesystem::is_directory(tacticalDir)) {
                for (auto& [id, card] : ms::readStoreLibrary(tacticalDir, errors)) {
                    storeCards_.try_emplace(id, std::move(card));
                }
            }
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
    std::vector<ms::damage::SceneLiquidOnlyVictim> liquidOnlyVictims;
    std::vector<ms::damage::SceneLiquidOnlyWork> liquidOnlyWork;
    ms::damage::SceneLiquidInputs liquids;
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
    const std::uint32_t preDetonationDebrisId = debrisField_.lastAllocatedId();
    const auto applyDebrisSecondary = [&]() {
        if (destructionMode_ != DestructionModeV1::LightweightDebris || preDetonationDebrisId == 0 ||
            debrisField_.activeCount() == 0) return;
        double bLat = 0.0, bLon = 0.0, bAltM = 0.0;
        ms::damage::geodetic(b.at, bLat, bLon, bAltM);
        double ambK = 288.15, ambPa = 101325.0, ambRho = 1.225;
        isaAtmosphereAtAltitude(bAltM, environment_, ambK, ambPa, ambRho);
        (void)ambRho;
        DebrisSecondaryDetonationInput sec;
        sec.positionEcef[0] = b.at.x; sec.positionEcef[1] = b.at.y; sec.positionEcef[2] = b.at.z;
        sec.tntKg = warhead->tntKg;
        sec.explosiveKg = warhead->explosiveKg;
        sec.fragmentCount = warhead->fragments;
        sec.fragmentMassKg = warhead->fragmentKg;
        sec.fragmentAreaM2 = warhead->fragmentAreaM2;
        sec.fragmentSpeedMs = warhead->speedMs;
        sec.ambientPa = ambPa;
        sec.ambientK = ambK;
        sec.maxBodyId = preDetonationDebrisId;
        debrisField_.applySecondaryDetonation(sec, debrisRng_);
    };
    const auto emitMunitionCrater = [&]() {
        // B-59 follow-up: surface / near-ground munition detonation spawns a persistent scorched blast crater,
        // ballistic ejecta, and grounded burning embers in DebrisField (or hydrodynamic ocean geyser + foam collar
        // over water). Residual crater flames are derived purely in the visualization layer (FlowVolumes) from
        // grounded burning crater debris cores rather than emitting synthetic EngagementKind::Fire events.
        if (destructionMode_ != DestructionModeV1::LightweightDebris || !(warhead->tntKg >= 0.5)) return;
        double lat = 0.0, lon = 0.0, altM = 0.0;
        ms::damage::geodetic(b.at, lat, lon, altM);
        const double groundH = ground_ ? ground_->pointHeightAboveEllipsoidM(lat, lon) : 0.0;
        const double aglM = altM - groundH;
        const double craterReachM = std::max(5.0, 2.5 * std::cbrt(warhead->tntKg));
        if (!std::isfinite(aglM) || aglM > craterReachM) return;
        const ms::damage::V3 up{std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat)};
        const ms::damage::V3 surfPos = b.at - up * aglM;
        const ms::damage::V3 normal = terrainNormalAt(lat, lon);
        const ms::damage::SurfaceKind surface = detectImpactSurfaceAt(lat, lon, &normal);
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
    };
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
            if(!damageContinuation_)damageContinuation_=std::make_shared<WorldDamageContinuation>();
            WorldDamageContinuation::Pending pending;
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
            if (destructionMode_ == DestructionModeV1::LightweightDebris) {
                applyDebrisSecondary();
                emitMunitionCrater();
            }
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
                                WorldDamageContinuation::Pending carrierPending;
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
        applyDebrisSecondary();
        emitMunitionCrater();
    }
    evaluateUnsectionedDetonationTargets(d, *warhead, b.at, states, weapon, out);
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
    std::vector<WorldDamageResponse> journal;
    const auto contacts=damageContinuation_->contacts.size();
    if(contacts>journal.max_size()||(!entries_.empty()&&pending.size()>(journal.max_size()-contacts)/entries_.size()))
        throw std::length_error("boundary damage journal exceeds native capacity");
    journal.reserve(contacts+pending.size()*entries_.size());
    for(const auto& contact:damageContinuation_->contacts)journal.push_back(contact);
    struct ContinuationUpdate {
        bool processed=false;std::optional<ms::damage::FragmentFieldV1> field;std::optional<double> capturedEpoch;
        std::optional<ms::damage::MaterialContactHistory> materialContactsV3;
    };
    std::vector<ContinuationUpdate> continuationUpdates(pending.size());
    // Cache frozen liquid recipients per (vehicleId, sampleOffset) across
    // overlapping detonations at the same native step boundary when no
    // per-call diagnostic observer is active (0-ULP identical state).
    struct FrozenLiquidCacheEntry {
        bool valid=false;
        bool hasRecipient=false;
        ms::damage::SceneLiquidRecipient recipient;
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
        std::vector<ms::damage::SceneLiquidOnlyVictim> liquidOnlyVictims;
        ms::damage::SceneLiquidInputs liquids;
        bool materialAdmitted=true;
        // Borrowed Entry pointers exist only inside this serialized native
        // operation. The retained field owns immutable IDs/generations instead.
        for(auto& owned:entries_)if(auto* e=owned.get();e&&(e->info.role==ms::Role::Aircraft||e->info.role==ms::Role::Debris)) {
            const bool structural=ensureDamage(*e);
            const bool unsectioned=!structural&&e->liquidMaterials&&!e->liquidMaterials->tanks.empty();
            if(e->info.id==effect.correlation.id||(!structural&&!unsectioned)||!ms::weapon::validMotionPath(e->engagementPath)||
               e->engagementPath.front().offsetS>offset||e->engagementPath.back().offsetS<endOffset)continue;
            const auto initial=engagementStateAt(*e,offset);
            ms::damage::SceneLiquidOnlyVictim victim{e->info.id,e->info.generation,{},{}};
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
                // Blast overpressure (applyBlast) evaluates exterior skin panels only and never reads
                // liquid capacity cells; unreachable aircraft still enter `victims` for blast while
                // avoiding building/bisecting tens of thousands of distant fuel tank cells.
                if(cloudBoundsValid&&!liquidMaterialDiagnosticStateV1_&&!traceActive&&!unsectioned) {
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
                            ms::damage::SceneLiquidInputs single;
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
        ms::damage::SceneLiquidAssessment combined;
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
            WorldDamageResponse response;response.recipient=snapshot.entry->info.id;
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
        std::optional<PreparedDamageBoundary> prepared;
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
            WorldDamageApplication observed;observed.captureImpact=false;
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
            recordWeaponEventGenerationV1(event,primary.sourceGeneration,victim->info.generation,combatEvents_.size());combatEvents_.push_back(std::move(event));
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
        if (!e || e->destruction.hullRetired) continue;
        // MIL-A-8861 / FAR 25.303 & 25.335: evaluate structural ultimate-G and overspeed dynamic-pressure
        // failure on previously undamaged aircraft too, with an O(1) 0-ULP fast-path inside the normal envelope.
        const bool hadDamageBefore = (e->damage != nullptr);
        bool triggeredOverspeed = false;
        double liveQPa = 0.0;
        if (e->info.role == ms::Role::Aircraft && e->cachedAirframe != nullptr) {
            const sim::VehicleState& st = pool_->states()[slot];
            if (!st.onGround && !st.crashed && !st.diverged && st.airspeedTrueMs > 15.0) {
                const double nz = e->lastPilotNzG;
                if (e->overspeedQultPa > 1000.0 && st.airspeedCalibratedMs > e->overspeedCasTriggerMs &&
                    e->aeroQbar.valid()) {
                    const double qPsf = e->aeroQbar.get();
                    if (std::isfinite(qPsf) && qPsf > 0.0) liveQPa = qPsf * kPsfToPa;
                    if (liveQPa > e->overspeedQultPa) triggeredOverspeed = true;
                }
                if (!e->damage) {
                    const double nUltPos = (e->cachedAirframe->nUltimate[1] > 1.0)
                                               ? e->cachedAirframe->nUltimate[1]
                                               : std::max(3.75, 1.5 * std::max(e->cachedAirframe->nLimit[1], 2.5));
                    const double nUltNeg = (e->cachedAirframe->nUltimate[0] < -0.5)
                                               ? e->cachedAirframe->nUltimate[0]
                                               : std::min(-1.5, 1.5 * std::min(e->cachedAirframe->nLimit[0], -1.0));
                    const bool overG = (nz > 0.90 * nUltPos) || (nz < 0.90 * nUltNeg);
                    if (!overG && !triggeredOverspeed) continue;
                    if (!ensureDamage(*e)) continue;
                }
            } else if (!e->damage) {
                continue;
            }
        } else if (!e->damage) {
            continue;
        }
        auto& model = pool_->vehicle(slot);
        (void)model;
        e->working = pool_->states()[slot];
        ms::damage::Flight f;
        damageFlight(*e, f);
        // the holed tanks leak; a burning one's rate recorded as it changes, its end when it is dry
        bool hasBurningTank = false;
        double activeFireRateKgS = 0.0;
        const double o2BurnScale = ms::damage::fireCombustionScale(f.airPressurePa);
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
            const double tankBurnRate = std::min(leak, ms::damage::kBurnMostKgS * o2BurnScale);
            if (kg > 0.0 && tankBurnRate > 0.0) {
                hasBurningTank = true;
                activeFireRateKgS += tankBurnRate;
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
                ev.rateKgS = tankBurnRate;
                engage(ev);
                e->fireRates[tank] = leak;
            }
        }
        // VIS-M11b: Persistent in-flight engine-bay fire draws real fuel from remaining tanks and extinguishes when dry/spent or submerged.
        const bool waterSubmerged = (e->destruction.tier == ms::damage::DestructionTier::WaterImpact);
        if (destructionMode_ == DestructionModeV1::LightweightDebris && e->info.role == ms::Role::Aircraft &&
            e->destruction.engineFireActive && !e->destruction.hullRetired) {
            if (waterSubmerged) {
                e->destruction.engineFireActive = false;
                e->destruction.engineFireRateKgS = 0.0;
                if (!e->engineFireComponent.empty()) {
                    engage(engagementEvent(*e, ipc::EngagementKind::Fire, e->engineFireComponent));
                }
            } else {
                e->engineFireElapsedS += dt;
                double burned = 0.0;
                const double scaledEngRate = e->destruction.engineFireRateKgS * o2BurnScale;
                const double wantKg = scaledEngRate * dt;
                double rem = wantKg;
                for (auto& tankProp : e->damageReads.tanks) {
                    if (!(rem > 0.0) || !tankProp.valid()) continue;
                    const double curKg = std::max(0.0, tankProp.get() * kLbsToKg);
                    const double take = std::min(curKg, rem);
                    tankProp.set((curKg - take) / kLbsToKg);
                    rem -= take;
                    burned += take;
                }
                if (burned <= 1e-4 || e->engineFireElapsedS > 60.0) {
                    e->destruction.engineFireActive = false;
                    e->destruction.engineFireRateKgS = 0.0;
                    if (!e->engineFireComponent.empty()) {
                        engage(engagementEvent(*e, ipc::EngagementKind::Fire, e->engineFireComponent));
                    }
                } else {
                    activeFireRateKgS += scaledEngRate;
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
        }
        // Zukoski-Marble / Lefebvre Damkohler aerodynamic high-IAS flame blow-off & high-altitude O2 starvation:
        // sustained emergency fire-dive dynamic pressure or oxygen-starved stratosphere extinguishes open flames
        // while preserving any holed tank's un-ignited kerosene leak mist.
        const bool anyFireActive = hasBurningTank || e->destruction.engineFireActive;
        if (anyFireActive && !e->working.onGround && !waterSubmerged &&
            ms::damage::fireBlowoffCondition(f.airPressurePa, f.dynamicPressurePa)) {
            e->fireBlowoffAccumS += dt;
            if (e->fireBlowoffAccumS >= 2.0) {
                std::vector<int> burningTanks;
                for (const auto& [tank, state] : e->damage->tanks()) {
                    if (state.burning) burningTanks.push_back(tank);
                }
                for (int tank : burningTanks) {
                    const auto it = e->damage->tanks().find(tank);
                    const int compIdx = (it != e->damage->tanks().end()) ? it->second.component : -1;
                    if (e->damage->extinguishTankFire(tank)) {
                        e->fireRates[tank] = 0.0;
                        if (compIdx >= 0 && static_cast<std::size_t>(compIdx) < e->damage->airframe().components.size()) {
                            const auto& comp = e->damage->airframe().components[static_cast<std::size_t>(compIdx)];
                            auto ev = engagementEvent(*e, ipc::EngagementKind::Fire, comp.name);
                            const double kg = (tank >= 0 && static_cast<std::size_t>(tank) < f.tankKg.size())
                                                  ? f.tankKg[static_cast<std::size_t>(tank)]
                                                  : 0.0;
                            const double leak = std::min(e->damage->leakKgS(tank, kg, e->working.loadFactor, f.dynamicPressurePa), kg / dt);
                            ev.massKg = leak;
                            ev.rateKgS = 0.0;
                            engage(ev);
                        }
                    }
                }
                if (e->destruction.engineFireActive) {
                    e->destruction.engineFireActive = false;
                    e->destruction.engineFireRateKgS = 0.0;
                    if (!e->engineFireComponent.empty()) {
                        engage(engagementEvent(*e, ipc::EngagementKind::Fire, e->engineFireComponent));
                    }
                }
                hasBurningTank = false;
                activeFireRateKgS = 0.0;
                e->fireBlowoffAccumS = 0.0;
            }
        } else if (anyFireActive) {
            e->fireBlowoffAccumS = std::max(0.0, e->fireBlowoffAccumS - 0.5 * dt);
        } else {
            e->fireBlowoffAccumS = 0.0;
        }
        // Shed periodic incandescent sparks/embers from in-flight burning engine or fuel bays (Grade 2-3; never underwater).
        if (destructionMode_ == DestructionModeV1::LightweightDebris && e->info.role == ms::Role::Aircraft &&
            haveEmberPos && activeFireRateKgS > 0.25 && !e->destruction.hullRetired && !waterSubmerged) {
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
        // Sustained overspeed past ultimate dynamic pressure q_ult drives progressive aeroelastic flutter/divergence
        // structural fatigue on cantilevered surfaces until root bending shears them via native loads(f).
        if (triggeredOverspeed && !postSurfaceImpact) {
            const double excess = std::max(0.0, (liveQPa / e->overspeedQultPa) - 1.0);
            const double deltaWeak = (0.35 + 1.8 * std::min(excess, 2.0)) * dt;
            const auto& secs = e->damage->airframe().sections;
            for (std::size_t s = 0; s < secs.size(); ++s) {
                if (secs[s].hasRoot) e->damage->weakenSectionThermal(static_cast<int>(s), deltaWeak);
            }
        }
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
        // If damage state was created speculatively near 0.90*nUltimate and no root failed or degraded, keep undamaged.
        if (!hadDamageBefore && !triggeredOverspeed && stepSeparated == 0) {
            e->damage.reset();
            e->damageReads = {};
        }
    }
    stepWreckSlidesAndFuel(dt);
    retireDestroyedVehicles();
}

} // namespace fsim::session
