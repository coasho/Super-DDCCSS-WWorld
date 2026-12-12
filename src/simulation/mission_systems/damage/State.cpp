#include "simulation/mission_systems/damage/State.h"

#include <algorithm>
#include <stdexcept>

namespace fsim::ms::damage {

namespace {
constexpr double kG = 9.80665;
constexpr double kAluminium = 2780.0;
} // namespace

double tearImpulse(double t) noexcept { return t * std::sqrt(2.0 * kAluminium * kPanelYieldPa * kPanelElongation * kPanelStraining); }

double fireCombustionScale(double airPressurePa) noexcept {
    if (!std::isfinite(airPressurePa) || !(airPressurePa > 0.0)) return 0.0;
    const double pr = std::clamp(airPressurePa / 101325.0, 0.0, 1.3);
    if (pr == 1.0) return 1.0;
    return std::clamp(std::pow(pr, 0.65), 0.0, 1.15);
}

bool fireBlowoffCondition(double airPressurePa, double dynamicPressurePa) noexcept {
    if (!std::isfinite(airPressurePa) || airPressurePa < 12000.0) return true; // ~15 km / 49,200 ft O2 extinction
    if (!std::isfinite(dynamicPressurePa) || !(dynamicPressurePa > 0.0)) return false;
    const double pr = std::clamp(airPressurePa / 101325.0, 0.05, 1.5);
    const double qEffPa = dynamicPressurePa / std::sqrt(pr);
    return qEffPa > 26000.0; // Zukoski-Marble Damkohler blow-off (~400 kt EAS at SL, ~340 kt EAS at 25,000 ft)
}

VehicleDamage::VehicleDamage(std::shared_ptr<const Airframe> airframe) : airframe_(std::move(airframe)) {
    const Airframe& a = *airframe_;
    sections_.resize(a.sections.size());
    torn_.assign(a.panels.size(), false);
    span_.assign(a.sections.size(), 1.0);
    for (const auto& p : a.panels) {
        if (p.section < 0 || static_cast<std::size_t>(p.section) >= a.sections.size()) continue;
        const auto& s = a.sections[static_cast<std::size_t>(p.section)];
        if (!s.hasRoot) continue;
        auto& reach = span_[static_cast<std::size_t>(p.section)];
        reach = std::max(reach, length(p.middle() - s.root));
    }
}

VehicleDamage::VehicleDamage(std::shared_ptr<const Airframe> airframe,int ownedSection)
    : VehicleDamage(std::move(airframe)) {
    if(ownedSection<0 || static_cast<std::size_t>(ownedSection)>=sections_.size())
        throw std::invalid_argument("detached damage requires a valid source section");
    ownedSection_=ownedSection;
    for(std::size_t i=0;i<sections_.size();++i)
        if(i!=static_cast<std::size_t>(ownedSection)) {sections_[i].separated=true;sections_[i].lift=0;}
}

std::unique_ptr<VehicleDamage> VehicleDamage::detachedState(int section,V3 origin) const {
    if(section<0||static_cast<std::size_t>(section)>=sections_.size()||!sections_[static_cast<std::size_t>(section)].separated||
       !std::isfinite(origin.x)||!std::isfinite(origin.y)||!std::isfinite(origin.z))return {};
    auto frame=std::make_shared<Airframe>(*airframe_);
    frame->originDesign+=V3{-origin.x,origin.y,-origin.z};
    for(auto& s:frame->sections) {
        s.cg=s.cg-origin;s.root=s.root-origin;
        if(s.normalCp)*s.normalCp=*s.normalCp-origin;
        if(s.sideCp)*s.sideCp=*s.sideCp-origin;
        for(auto& tank:s.tanks)tank.centre=tank.centre-origin;
    }
    for(auto& panel:frame->panels){panel.centre=panel.centre-origin;for(auto& corner:panel.corners)corner=corner-origin;}
    for(auto& component:frame->components)component.centre=component.centre-origin;
    if(airframe_->contactGeometry) {
        std::vector<ContactMesh> meshes;
        const auto copy=[&](const ContactMesh* mesh) {
            if(!mesh)return;
            auto translated=*mesh;
            for(auto& vertex:translated.vertices)vertex=vertex-origin;
            meshes.push_back(std::move(translated));
        };
        for(std::size_t i=0;i<airframe_->panels.size();++i)copy(airframe_->contactGeometry->panel(i));
        for(std::size_t i=0;i<airframe_->components.size();++i)copy(airframe_->contactGeometry->component(i));
        std::string error;if(!setContactGeometryV1(*frame,std::move(meshes),error))return {};
    }
    auto result=std::make_unique<VehicleDamage>(frame,section);
    auto& inherited=result->sections_[static_cast<std::size_t>(section)];inherited=sections_[static_cast<std::size_t>(section)];inherited.separated=false;
    double surface=0;
    for(std::size_t i=0;i<airframe_->panels.size();++i)
        if(airframe_->panels[i].section==section) {
            result->torn_[i]=torn_[i];if(airframe_->panels[i].surface)surface+=.5*airframe_->panels[i].areaM2;
        }
    inherited.lift=surface>0?std::clamp(1-inherited.tornM2/surface,0.0,1.0):1;
    for(const auto& component:airframe_->components)if(component.section==section) {
        if(component.tank>=0)if(const auto tank=tanks_.find(component.tank);tank!=tanks_.end())result->tanks_.emplace(*tank);
        if(component.kind=="crew")result->crewLost_=crewLost_;
        if(component.engine>=0&&engineOut(component.engine))result->engines_out_.push_back(component.engine);
        if(!component.channel.empty()&&std::find(lostChannels_.begin(),lostChannels_.end(),component.channel)!=lostChannels_.end())
            result->lostChannels_.push_back(component.channel);
    }
    return result;
}

bool VehicleDamage::setDetachedFuelKg(int tank,double contents) {
    if(ownedSection_<0||tank<0||tank>65535||!std::isfinite(contents)||contents<0)return false;
    bool owned=false;
    for(const auto& component:airframe_->components)if(component.section==ownedSection_&&component.tank==tank)owned=true;
    for(const auto& authored:airframe_->sections[static_cast<std::size_t>(ownedSection_)].tanks)if(authored.index==tank)owned=true;
    if(!owned)return false;
    detachedFuelKg_[tank]=contents;return true;
}
std::optional<double> VehicleDamage::detachedFuelKg(int tank) const {
    const auto found=detachedFuelKg_.find(tank);return found==detachedFuelKg_.end()?std::nullopt:std::optional<double>{found->second};
}
double VehicleDamage::removeDetachedFuelKg(int tank,double requested) {
    const auto found=detachedFuelKg_.find(tank);
    if(found==detachedFuelKg_.end()||!std::isfinite(requested)||requested<0)return 0;
    const double removed=std::min(requested,found->second);found->second-=removed;return removed;
}

bool VehicleDamage::sectionAttached(int section) const noexcept {
    if(ownedSection_>=0 && section!=ownedSection_)return false;
    return section < 0 || (static_cast<std::size_t>(section) < sections_.size() && !sections_[static_cast<std::size_t>(section)].separated);
}

AttachedGeometryView VehicleDamage::attachedGeometry() const {
    AttachedGeometryView out(*airframe_);
    out.panels_.erase(std::remove_if(out.panels_.begin(), out.panels_.end(),
                                    [&](std::size_t k) { return !sectionAttached(airframe_->panels[k].section); }), out.panels_.end());
    out.components_.erase(std::remove_if(out.components_.begin(), out.components_.end(),
                                        [&](std::size_t k) { return !sectionAttached(airframe_->components[k].section); }), out.components_.end());
    return out;
}

bool VehicleDamage::engineOut(int engine) const noexcept {
    return std::find(engines_out_.begin(), engines_out_.end(), engine) != engines_out_.end();
}

void VehicleDamage::weaken(int s, const V3& where, double removedM2) {
    if (s < 0 || !sectionAttached(s)) return;
    const auto& sec = airframe_->sections[static_cast<std::size_t>(s)];
    auto& st = sections_[static_cast<std::size_t>(s)];
    if (!sec.hasRoot || !(sec.skinAreaM2 > 0.0)) return;
    // the nearer its root, the more of its strength it takes: twice the mean at the root, none at its far end - a
    // section's skin removed evenly leaves (1 - f) of its net section
    const double w = 2.0 * std::max(0.0, 1.0 - length(where - sec.root) / span_[static_cast<std::size_t>(s)]);
    st.removed += w * removedM2 / sec.skinAreaM2;
    st.strength = std::pow(std::max(0.0, 1.0 - std::min(st.removed, 1.0)), kCompressionExponent);
}

void VehicleDamage::weakenSectionThermal(int s, double deltaRemoved) noexcept {
    if (s < 0 || !sectionAttached(s) || !std::isfinite(deltaRemoved) || !(deltaRemoved > 0.0)) return;
    auto& st = sections_[static_cast<std::size_t>(s)];
    st.removed = std::min(1.0, st.removed + deltaRemoved);
    st.strength = std::pow(std::max(0.0, 1.0 - st.removed), kCompressionExponent);
}

bool VehicleDamage::extinguishTankFire(int tank) noexcept {
    const auto it = tanks_.find(tank);
    if (it == tanks_.end() || !it->second.burning) return false;
    it->second.burning = false;
    return true;
}

std::vector<Change> VehicleDamage::apply(const Impact& impact, double airPressurePa, Rng& rng) {
    return apply(impact,airPressurePa,rng,{});
}

std::vector<Change> VehicleDamage::applyLiquidEnergyV1(const Impact& impact,double pressure,Rng& rng) {
    std::vector<Change> changes;
    if(!std::isfinite(pressure)||pressure<0)return changes;
    const double thin=std::sqrt(std::clamp(pressure/101325.,0.,1.));
    for(const auto& hit:impact.components) {
        if(hit.hits!=0||!std::isfinite(hit.energyJ)||!(hit.energyJ>0)||hit.component<0||
           static_cast<std::size_t>(hit.component)>=airframe_->components.size())continue;
        const auto& c=airframe_->components[static_cast<std::size_t>(hit.component)];
        if(c.kind!="fuel"||c.tank<0||!sectionAttached(c.section))continue;
        auto& tank=tanks_[c.tank];if(tank.burning)continue;
        if(tank.component<0)tank.component=hit.component;
        if(rng.uniform() < -std::expm1(-hit.energyJ*thin/kIgnitionJ)) {
            tank.burning=true;Change change;change.kind=Change::Kind::Fire;
            change.component=hit.component;change.tank=c.tank;
            change.spillKg=std::min(kSpillShare*c.fuelKg,kSpillMostKg);changes.push_back(change);
        }
    }
    return changes;
}

std::vector<Change> VehicleDamage::apply(const Impact& impact, double airPressurePa, Rng& rng,
                                        const std::vector<PointImpulse>& contact) {
    std::vector<Change> out;
    const Airframe& a = *airframe_;
    const double thin = std::sqrt(std::clamp(airPressurePa / 101325.0, 0.0, 1.0)); // (fires catch less in thin air: an estimate)
    for (const auto& hit : impact.components) {
        if (hit.component < 0 || static_cast<std::size_t>(hit.component) >= a.components.size()) continue;
        const auto& c = a.components[static_cast<std::size_t>(hit.component)];
        if (!sectionAttached(c.section)) continue;
        const double each = hit.hits > 0 ? hit.energyJ / hit.hits : 0.0;
        if (c.kind == "fuel" && c.tank >= 0) {
            auto& t = tanks_[c.tank];
            if (t.component < 0) t.component = hit.component;
            t.holeM2 += hit.areaM2 * (hit.fastestMs > kRamSpeedMs ? kRamFactor : 1.0);
            if (!t.burning)
                for (int k = 0; k < hit.hits; ++k)
                    if (rng.uniform() < 1.0 - std::exp(-each * thin / kIgnitionJ)) {
                        t.burning = true;
                        Change ch;
                        ch.kind = Change::Kind::Fire, ch.component = hit.component, ch.tank = c.tank;
                        ch.spillKg = std::min(kSpillShare * c.fuelKg, kSpillMostKg);
                        out.push_back(ch);
                        break;
                    }
        } else if (c.kind == "engine" && c.engine >= 0 && !engineOut(c.engine)) {
            for (int k = 0; k < hit.hits; ++k)
                if (rng.uniform() < kEngineKill) {
                    engines_out_.push_back(c.engine);
                    Change ch;
                    ch.kind = Change::Kind::EngineOut, ch.component = hit.component, ch.engine = c.engine;
                    out.push_back(ch);
                    if (rng.uniform() < kEngineFire) {
                        Change fire = ch;
                        fire.kind = Change::Kind::Fire;
                        out.push_back(fire);
                    }
                    break;
                }
        } else if (c.kind == "control" && !c.channel.empty() &&
                   std::find(lostChannels_.begin(), lostChannels_.end(), c.channel) == lostChannels_.end()) {
            for (int k = 0; k < hit.hits; ++k)
                if (rng.uniform() < kControlKill) {
                    lostChannels_.push_back(c.channel);
                    Change ch;
                    ch.kind = Change::Kind::ControlLost, ch.component = hit.component, ch.channel = c.channel;
                    out.push_back(ch);
                    break;
                }
        } else if (c.kind == "crew" && !crewLost_ && hit.fastestMs > kCrewSpeedMs) {
            for (int k = 0; k < hit.hits; ++k)
                if (rng.uniform() < kCrewKill) {
                    crewLost_ = true;
                    Change ch;
                    ch.kind = Change::Kind::CrewLost, ch.component = hit.component;
                    out.push_back(ch);
                    break;
                }
        }
    }
    // the skin: holed where fragments went through, torn where the blast's impulse is more than it can take
    std::vector<double> surface(a.sections.size(), 0.0);
    for (const auto& p : a.panels)
        if (p.surface && p.section >= 0 && sectionAttached(p.section)) surface[static_cast<std::size_t>(p.section)] += 0.5 * p.areaM2;
    for (const auto& h : impact.panels) {
        if (h.panel < 0 || static_cast<std::size_t>(h.panel) >= a.panels.size()) continue;
        const auto& p = a.panels[static_cast<std::size_t>(h.panel)];
        if (p.section < 0 || !sectionAttached(p.section)) continue;
        auto& st = sections_[static_cast<std::size_t>(p.section)];
        if (h.holeAreaM2 > 0.0) {
            st.holeM2 += h.holeAreaM2;
            // (its holes and the cracks linking them: what of the panel is lost)
            const double face = 0.5 * p.areaM2;
            weaken(p.section, p.middle(), face * (1.0 - std::exp(-kCrackLink * h.holeAreaM2 / std::max(face, 1e-6))));
        }
        if (!torn_[static_cast<std::size_t>(h.panel)] && h.impulsePas > tearImpulse(a.skinThicknessM(p.section))) {
            torn_[static_cast<std::size_t>(h.panel)] = true;
            const double face = 0.5 * p.areaM2; // (the face toward the burst)
            st.tornM2 += face;
            weaken(p.section, p.middle(), face);
            if (p.surface && surface[static_cast<std::size_t>(p.section)] > 0.0)
                st.lift = std::max(0.0, st.lift - face / surface[static_cast<std::size_t>(p.section)]);
            Change ch;
            ch.kind = Change::Kind::PanelTorn, ch.panel = h.panel, ch.section = p.section;
            out.push_back(ch);
        }
    }
    // the blast's impulse on each section's skin, its root's bending mode struck: the moment it peaks at, against
    // what is left of its strength (now weakened) - the close burst's structural kill
    const V3 burst = impact.fromBody * impact.missM;
    std::vector<V3> kick(a.sections.size());
    for (const auto& h : impact.panels) {
        if (h.panel < 0 || static_cast<std::size_t>(h.panel) >= a.panels.size()) continue;
        const auto& p = a.panels[static_cast<std::size_t>(h.panel)];
        if (p.section < 0 || !sectionAttached(p.section) || (!(h.impulsePas > 0.0) && length(h.momentumNs) == 0)) continue;
        const auto& sec = a.sections[static_cast<std::size_t>(p.section)];
        if (!sec.hasRoot) continue;
        const V3 m = p.middle();
        kick[static_cast<std::size_t>(p.section)] += cross(m - sec.root, panelBlastImpulse(p, burst, h.impulsePas) + h.momentumNs);
    }
    for (const auto& load : contact) {
        if (load.section<0 || static_cast<std::size_t>(load.section)>=a.sections.size() || !sectionAttached(load.section)) continue;
        const auto& section=a.sections[static_cast<std::size_t>(load.section)];
        if (!section.hasRoot) continue;
        kick[static_cast<std::size_t>(load.section)] += cross(load.pointBody-section.root,load.momentumNs);
    }
    for (std::size_t s = 0; s < a.sections.size(); ++s) {
        if(ownedSection_>=0&&s!=static_cast<std::size_t>(ownedSection_))continue;
        const auto& sec = a.sections[s];
        auto& st = sections_[s];
        if (!sec.hasRoot || st.separated || ownedSection_>=0) continue;
        const double omega = std::sqrt(a.nUltimate[1] * 9.80665 / (kTipDeflection * std::max(span_[s], 0.5)));
        st.kick = 0.0;
        for (std::size_t k = 0; k < sec.axes.size() && k < sec.strengthNm.size(); ++k)
            st.kick = std::max(st.kick, std::abs(dot(kick[s], sec.axes[k])) * omega / std::max(sec.strengthNm[k] * st.strength, 1e-9));
        for (std::size_t k = 0; k < sec.axes.size() && k < sec.strengthNm.size(); ++k)
            if (std::abs(dot(kick[s], sec.axes[k])) * omega > sec.strengthNm[k] * st.strength) {
                st.separated = true;
                st.lift = 0.0;
                Change ch;
                ch.kind = Change::Kind::Separated, ch.section = static_cast<int>(s);
                out.push_back(ch);
                break;
            }
    }
    return out;
}

std::vector<Change> VehicleDamage::detachComponents(int section) {
    std::vector<Change> out;
    if (section<0 || static_cast<std::size_t>(section)>=sections_.size() || !sections_[static_cast<std::size_t>(section)].separated) return out;
    for (std::size_t i=0;i<airframe_->components.size();++i) {
        const auto& c=airframe_->components[i];
        if (c.section!=section) continue;
        Change change; change.component=static_cast<int>(i); change.section=section;
        if (c.kind=="crew" && !crewLost_) {
            crewLost_=true; change.kind=Change::Kind::CrewLost;
        } else if (c.kind=="engine" && c.engine>=0 && !engineOut(c.engine)) {
            engines_out_.push_back(c.engine); change.kind=Change::Kind::EngineOut; change.engine=c.engine;
        } else if (c.kind=="control" && !c.channel.empty() && std::find(lostChannels_.begin(),lostChannels_.end(),c.channel)==lostChannels_.end()) {
            lostChannels_.push_back(c.channel); change.kind=Change::Kind::ControlLost; change.channel=c.channel;
        } else continue;
        out.push_back(change);
    }
    return out;
}

double VehicleDamage::leakKgS(int tank, double contentsKg, double loadFactor, double q) const {
    const auto it = tanks_.find(tank);
    if (it == tanks_.end() || !(it->second.holeM2 > 0.0) || !(contentsKg > 0.0)) return 0.0;
    const double dp = kFuelDensity * kG * std::max(loadFactor, 0.3) * kHeadM + kSuctionCp * std::max(q, 0.0);
    return kHoleCd * it->second.holeM2 * std::sqrt(2.0 * kFuelDensity * dp);
}

void VehicleDamage::aeroLoss(const Flight& f, V3& force, V3& moment) const {
    force = {}, moment = {};
    const Airframe& a = *airframe_;
    double damagedM2 = 0.0;
    for (std::size_t s = 0; s < a.sections.size(); ++s) {
        if(ownedSection_>=0&&s!=static_cast<std::size_t>(ownedSection_))continue;
        const auto& sec = a.sections[s];
        const auto& st = sections_[s];
        const double lost = st.separated ? 1.0 : 1.0 - st.lift;
        if (!st.separated) damagedM2 += st.tornM2 + st.holeM2;
        if (!(lost > 0.0)) continue;
        if (sec.normalCp) {
            const V3 dF{0.0, 0.0, -lost * (ownedSection_>=0?1:sec.normalShare) * f.aeroForceN.z};
            force += dF;
            moment += cross(*sec.normalCp, dF);
        }
        if (sec.sideCp) {
            const V3 dF{0.0, -lost * (ownedSection_>=0?1:sec.sideShare) * f.aeroForceN.y, 0.0};
            force += dF;
            moment += cross(*sec.sideCp, dF);
        }
    }
    // Torn skin extracts energy from the actual relative flow. Body-x-only
    // drag becomes propulsion when a detached or tumbling body flies backward.
    // The forward-flight magnitude remains Cd*q*A; no ground velocity is used.
    const double airspeed=std::hypot(f.airVelocityBodyMs.x,f.airVelocityBodyMs.y,f.airVelocityBodyMs.z);
    if(std::isfinite(airspeed)&&airspeed>0)
        force+=f.airVelocityBodyMs*(-kDamagedCd*f.dynamicPressurePa*damagedM2/airspeed);
}

std::vector<double> VehicleDamage::bending(int s, const Flight& f) const {
    const Airframe& a = *airframe_;
    const auto& sec = a.sections[static_cast<std::size_t>(s)];
    const auto& st = sections_[static_cast<std::size_t>(s)];
    std::vector<double> out(sec.axes.size(), 0.0);
    if (!sec.hasRoot) return out;
    V3 M;
    const double lift = st.lift;
    if (sec.normalCp) M += cross(*sec.normalCp - sec.root, V3{0.0, 0.0, lift * sec.normalShare * f.aeroForceN.z});
    if (sec.sideCp) M += cross(*sec.sideCp - sec.root, V3{0.0, lift * sec.sideShare * f.aeroForceN.y, 0.0});
    // its own mass and its tanks' fuel: what the structure must hold against the CG's acceleration and the rotation's
    auto inertia = [&](double kg, const V3& r) {
        // (its acceleration less gravity: the specific force at the CG and the rotation's about it)
        const V3 sf = f.specificForceMs2 + cross(f.rateDotRadS2, r) + cross(f.rateRadS, cross(f.rateRadS, r));
        M += cross(r - sec.root, sf * (-kg));
    };
    inertia(sec.massKg, sec.cg);
    for (const auto& t : sec.tanks)
        if (t.index >= 0 && t.index < static_cast<int>(f.tankKg.size())) inertia(f.tankKg[static_cast<std::size_t>(t.index)], t.centre);
    for (std::size_t k = 0; k < sec.axes.size(); ++k) out[k] = dot(M, sec.axes[k]);
    return out;
}

bool VehicleDamage::separate(int s) {
    if(ownedSection_>=0)return false; // Its former parent joint is already absent.
    if (s < 0 || s >= static_cast<int>(sections_.size())) return false;
    auto& st = sections_[static_cast<std::size_t>(s)];
    if (st.separated || !airframe_->sections[static_cast<std::size_t>(s)].hasRoot) return false;
    st.separated = true;
    st.lift = 0.0;
    return true;
}

std::vector<Change> VehicleDamage::loads(const Flight& f) {
    std::vector<Change> out;
    const Airframe& a = *airframe_;
    for (std::size_t s = 0; s < a.sections.size(); ++s) {
        auto& st = sections_[s];
        const auto& sec = a.sections[s];
        if (st.separated || !sec.hasRoot || ownedSection_>=0) continue;
        const auto M = bending(static_cast<int>(s), f);
        for (std::size_t k = 0; k < M.size() && k < sec.strengthNm.size(); ++k)
            if (std::abs(M[k]) > sec.strengthNm[k] * st.strength) {
                st.separated = true;
                st.lift = 0.0;
                Change ch;
                ch.kind = Change::Kind::Separated, ch.section = static_cast<int>(s);
                out.push_back(ch);
                break;
            }
    }
    return out;
}

} // namespace fsim::ms::damage
