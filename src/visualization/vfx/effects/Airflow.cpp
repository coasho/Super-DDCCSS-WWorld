#include "visualization/vfx/effects/Airflow.h"

#include "visualization/scene/Blackbody.h"
#include "visualization/scene/ShadingRate.h"
#include "visualization/vfx/effects/Exhaust.h"

#include "foundation/core/Log.h"
#include "visualization/scene/Frames.h"
#include "visualization/scene/Propellants.h"
#include "visualization/scene/Sky.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace fsim::world {

namespace {

constexpr double kRange = 60000.0;        // m from the eye: aircraft whose trails are made
constexpr double kInterval = 0.25;        // s between samples as they are laid
constexpr double kEngineEfficiency = 0.3; // pycontrails' SACParams.engine_efficiency
constexpr double kQFuel = 43.13e6;        // J/kg, pycontrails' JetA
// s: the jets' ice is seen from half this age on, all of it from this age: an ATTAS's contrail was seen 25-35 m behind
// its engines at 200 m/s (Busen and Schumann 1995; Schumann et al. 2017, 3.1.5), within one to two spans behind an
// airliner (Kaercher 2018; the LES of Unterstrasser and co-workers)
constexpr double kCondense = 0.3;
constexpr double kBottomRadius = 6360000.0;
constexpr double kExposure = 10.0;        // takram's examples'
constexpr int kStride = 7;                // rows per sample (assets/clouds/shaders/contrail.glsl)
// A contrail's plume is gone once it can no longer be seen: its optical depth under 0.02, the threshold the
// contrail-cirrus literature takes for one to be visible (Kaercher et al. 2009, "Factors controlling contrail cirrus
// optical depth"); CoCiP's own limits (an optical depth of 1e-6, 20 hours) would keep it drawn long after
constexpr double kVisibleTau = 0.02;
constexpr double kRollUpSpans = 10.0;     // the wake rolls up within some ten spans
constexpr double kCrowGrowth = 0.83;      // the Crow mode's growth rate, w0 / b0 (Crow 1970)

double finite(double v, double fallback = 0.0) { return std::isfinite(v) ? v : fallback; }

// A missile's smoke. Its motor's mass flow is the thrust over its propellant class's delivered specific impulse
// (world/Propellants.h: NASA CEA's ideal at the exit's pressure, 241 s aluminised and 232 s reduced smoke, of which 95 %
// is delivered - the efficiencies an assumption), laid along the trail at its speed.
constexpr double kG0 = 9.80665;
// Primary smoke, the propellant's particles. An aluminised propellant's 18 % aluminium (a tactical motor's usual
// loading) leaves 34 % of the exhaust's mass as alumina (NASA CEA: 0.340), particles some 3 um across: their
// mass extinction in visible light 3 Q / (2 rho D) = 250 m2/kg (Q 2, their geometric limit; rho 3,990 kg/m3). A
// reduced-smoke propellant (no aluminium) leaves its burn-rate catalysts' oxides and some carbon - 0.25 % of its mass,
// the middle of the 0.1 - 0.5 % such catalysts are loaded at, smaller particles, 3,000 m2/kg (assumed); a minimum-smoke
// (nitramine, double-base) propellant a tenth of that.
constexpr double kAluminaExtinction = 250.0;
constexpr double kResidueShare[3] = {0.00025, 0.0025, 0.0}, kResidueExtinction = 3000.0;
// Secondary smoke: ammonium perchlorate's chlorine leaves as HCl - 21 % of an aluminised motor's exhaust (68 % AP), 27 %
// of a reduced-smoke one's (86 % AP; NASA CEA); a minimum-smoke propellant has none. It
// takes up the air's water into droplets of acid, as much as their equilibrium with the air's humidity gives, where the
// air is humid enough (secondarySmokeOnset); droplets some 0.5 um in radius scatter 3 Q / (4 rho r) = 3,400 m2/kg
// (Q 2.5, rho 1,100 kg/m3). How much of the HCl is in visible droplets within the trail's first seconds is not
// modelled: a tenth (an engineering assumption, until a published secondary-smoke method - AGARD AR-287's, STANAG
// 6016's - is to hand)
constexpr double kAcidExtinction = 3400.0, kAcidCondensed = 0.1;
// The trail's start: the jet where its afterburning flame ends, some 28 exit radii across (world::Exhaust's jet at its
// visible reach); its primary smoke there at once - its particles are there from the nozzle, and launch photographs
// show the haze within a missile length of it (0.01 s, a missile length at launch speed; over 0.05 s it was
// missing for five) - the droplets over the first tenths of a second as the plume mixes
constexpr double kSmokeStartRadii = 28.0, kPrimaryShows = 0.01, kSecondaryShows = 0.3;
// The ice contrail. A solid motor's exhaust leaves its nozzle with water and hydrogen, which burns in the air into more
// (world/Propellants.h, NASA CEA: an aluminised motor's 5.7 % water and 2.6 % H2 come to 0.29 kg of water per kg, a
// reduced-smoke motor's 26 % and 0.8 % to 0.33). The heat it brings the plume per kg (Airflow::rocketHeat): its
// sensible heat from its exit's temperature (2,327 K, 1,648 K; c_p some 1,800 J/kg/K), the afterburning of its hydrogen
// and its carbon monoxide (5.8 MJ/kg, 2.3 MJ/kg) and the jet's kinetic energy relative to the air, (v_e - V)^2 / 2
// (v_e its delivered specific impulse's: what is not work on the missile). Its ice crystals: the exhaust is rich in particles (alumina, catalysts' oxides,
// soot, the HCl's droplets) - 1e15 per kg activated, CoCiP's default for a jet's soot per kg of fuel (an assumption),
// with CoCiP's activation near the threshold.
constexpr double kExhaustCp = 1800.0, kRocketIceN = 1e15;

// A sample drawn further along the path than it was laid (the head, the young trail's): at that height, its plumes
// with it - left at the sample's, a climbing missile's ice was drawn up to 15 m below its path, each stretch of the
// young trail a step
void moveAlong(Airflow::Sample& s, double flightAltitude) {
    const double dz = flightAltitude - s.flightAltitude;
    s.flightAltitude = flightAltitude;
    s.plume.altitude += dz;
    s.ice.altitude += dz;
}

double smoothstep(double e0, double e1, double x) {
    const double t = std::clamp((x - e0) / (e1 - e0), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

// How often a sample's CoCiP state is stepped as it ages: fine stepping on young/mid trails
// prevents visible 0.5 s staircase bulges along missile smoke and contrails.
double stepInterval(double age) { return age < 12.0 ? 0.05 : age < 45.0 ? 0.15 : age < 300.0 ? 1.0 : 10.0; }

// Length-normalized C1 cubic Hermite helpers: preserve smooth circular-arc tangents without
// overshooting across unequal segment lengths (e.g., adaptive turning commits meeting thinned history).
vsg::dvec3 unitTangent(const vsg::dvec3& prev, bool hasPrev, const vsg::dvec3& cur, const vsg::dvec3& next, bool hasNext) {
    vsg::dvec3 dPrev(0.0, 0.0, 0.0), dNext(0.0, 0.0, 0.0);
    bool okPrev = false, okNext = false;
    if (hasPrev) {
        const vsg::dvec3 v = cur - prev;
        const double len = vsg::length(v);
        if (len > 1e-4) { dPrev = v / len; okPrev = true; }
    }
    if (hasNext) {
        const vsg::dvec3 v = next - cur;
        const double len = vsg::length(v);
        if (len > 1e-4) { dNext = v / len; okNext = true; }
    }
    if (okPrev && okNext && vsg::dot(dPrev, dNext) > 0.0) {
        const vsg::dvec3 sum = dPrev + dNext;
        const double len = vsg::length(sum);
        if (len > 1e-6) return sum / len;
    }
    if (okNext) return dNext;
    if (okPrev) return dPrev;
    return vsg::dvec3(0.0, 0.0, 0.0);
}

vsg::dvec3 hermitePoint(const vsg::dvec3& p0, const vsg::dvec3& p1, const vsg::dvec3& t0, const vsg::dvec3& t1, double u) {
    const double segLen = vsg::length(p1 - p0);
    const vsg::dvec3 m0 = t0 * segLen;
    const vsg::dvec3 m1 = t1 * segLen;
    const double u2 = u * u, u3 = u2 * u;
    const double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
    const double h10 = u3 - 2.0 * u2 + u;
    const double h01 = -2.0 * u3 + 3.0 * u2;
    const double h11 = u3 - u2;
    return p0 * h00 + m0 * h10 + p1 * h01 + m1 * h11;
}

} // namespace

Airflow::Sample Airflow::lay(const Emitter& e, const cocip::AirAt& air, const vsg::dvec3& at, double now) {
    const auto d = cocip::downwash(e.aircraft, e.altitude, air, e.shear);
    const double V = std::max(e.aircraft.trueAirspeed, 1.0);
    Sample s;
    s.at = at;
    s.birth = now;
    s.flightAltitude = e.altitude;
    s.vortexTime = d.vortexSpeed > 0.0 ? d.dzMax / d.vortexSpeed : 0.0;
    s.fuelDist = e.aircraft.fuelFlow / V;
    s.youngN = d.young.nIcePerM;
    s.separation = d.separation;
    s.dzMax = d.dzMax;
    s.descentSpeed = d.vortexSpeed;
    s.linkTime = cocip::crowBateLinkTime(d.epsilonStar, d.separation, d.vortexSpeed);
    s.rollUp = kRollUpSpans * e.aircraft.wingspan / V;
    s.jetHalf = e.jetHalf;
    s.jetRadius = e.jetRadius;
    s.jetWidth = 2.0 * (e.jetHalf + e.jetRadius);
    s.jetDepth = 2.0 * e.jetRadius;
    s.plume = d.plume;
    s.shear = e.shear;
    s.lastStep = now;
    return s;
}

double Airflow::secondarySmokeOnset(double T) {
    // HCl stays a gas over its droplets the more readily the warmer the air (its vapour pressure over a 20 % solution
    // some 30 Pa at 20 C, falling tenfold every 25 K or so), so the dilute plume needs more of the air's water to form
    // them warm than cold: 40 % at -30 C, rising to 90 % by +12 C (an engineering estimate of the trend, said so)
    return std::clamp(0.4 + 0.012 * (T - 243.15), 0.3, 0.9);
}

double Airflow::acidMassFraction(double rh) {
    // hydrochloric acid in equilibrium with water vapour at a relative humidity (its water activity), at room
    // temperature (approximate, from the solutions' published water vapour pressures): 35 % HCl at 25 %, 20 % at 73 %,
    // 5 % at 97 %
    static constexpr double a[] = {0.25, 0.40, 0.58, 0.73, 0.84, 0.92, 0.97}, w[] = {0.35, 0.30, 0.25, 0.20, 0.15, 0.10, 0.05};
    if (rh <= a[0]) return w[0];
    for (std::size_t i = 1; i < std::size(a); ++i)
        if (rh <= a[i]) return w[i - 1] + (w[i] - w[i - 1]) * (rh - a[i - 1]) / (a[i] - a[i - 1]);
    return w[std::size(w) - 1];
}

double Airflow::Smoke::massFlow() const {
    return flowKgS > 0.0 ? flowKgS : thrustN / (propellant(kind).ispS * kG0);
}

double Airflow::engineEfficiency(double thrustN, double speedMs, double fuelFlowKgS) {
    if (!(fuelFlowKgS > 0.0) || !(thrustN > 0.0) || !(speedMs > 0.0)) return kEngineEfficiency;
    return std::clamp(thrustN * speedMs / (fuelFlowKgS * kQFuel), 0.1, 0.5);
}

Airflow::SmokeExtinction Airflow::smokeExtinction(const Smoke& m, const cocip::Air& air) {
    SmokeExtinction e;
    if (!(m.thrustN > 0.0) || !(m.speed > 1.0)) return e;
    const int kind = std::clamp(m.kind, 0, 2);
    const Propellant& p = propellant(kind);
    const double perMetre = m.massFlow() / m.speed; // kg of exhaust per metre of trail
    e.primary = perMetre * (kind == 2 ? p.alumina * kAluminaExtinction : kResidueShare[kind] * kResidueExtinction);
    if (!(p.hcl > 0.0)) return e; // (no perchlorate: no HCl)
    const double rh = cocip::rh(air.specificHumidity, air.temperature, air.pressure);
    const double onset = secondarySmokeOnset(air.temperature);
    const double forms = smoothstep(onset, onset + 0.1, rh);
    e.secondary = perMetre * p.hcl * kAcidCondensed * kAcidExtinction * forms / acidMassFraction(rh);
    return e;
}

double Airflow::rocketWater(int smokeClass) { return propellant(smokeClass).water; }

double Airflow::rocketHeat(int smokeClass, double V, double T) {
    const Propellant& p = propellant(smokeClass);
    const double ve = p.ispS * kG0;
    return kExhaustCp * std::max(p.exitK - T, 0.0) + p.afterburning + 0.5 * (ve - V) * (ve - V);
}

cocip::Formation Airflow::iceFormation(const Smoke& m, const cocip::Air& air) {
    if (!(m.thrustN > 0.0) || !(m.speed > 1.0)) return {};
    return cocip::formationOf(air, rocketWater(m.kind), rocketHeat(m.kind, m.speed, air.temperature));
}

Airflow::Sample Airflow::laySmoke(const Smoke& m, double altitude, const cocip::Shear& shear, const cocip::AirAt& air, const vsg::dvec3& at,
                                  double now) {
    Sample s;
    s.smoke = true;
    s.at = at;
    s.birth = now;
    s.flightAltitude = altitude;
    s.shear = shear;
    s.lastStep = now;
    const SmokeExtinction e = smokeExtinction(m, air(altitude));
    s.smokePrimaryE = e.primary;
    s.smokeSecondaryE = e.secondary;
    s.exitRadius = std::max(m.exitRadius, 0.01);
    s.plume.altitude = altitude;
    s.plume.width = s.plume.depth = std::max(0.5, kSmokeStartRadii * m.exitRadius);
    s.plume.alive = true;
    // its ice contrail, where the exhaust's water freezes: CoCiP's initial ice over the trail's section, on its particles
    const cocip::Air a = air(altitude);
    const cocip::Formation f = iceFormation(m, a);
    if (f.forms) {
        const double perMetre = m.massFlow() / m.speed;
        s.ice.altitude = altitude;
        s.ice.width = s.plume.width;
        s.ice.depth = s.plume.depth;
        s.ice.iwc = cocip::initialIwcOfWater(a, rocketWater(m.kind) * perMetre, s.ice.width, s.ice.depth);
        s.ice.nIcePerM = perMetre * kRocketIceN * cocip::iceActivation(a.temperature, f.tCritical);
        s.ice.alive = s.ice.iwc > 0.0;
        if (s.ice.alive) cocip::properties(s.ice, a, cocip::potentialTemperatureGradient(air, altitude), shear);
    }
    return s;
}

void Airflow::age(Sample& s, const cocip::AirAt& air, double now) {
    if (s.smoke) {
        if (now - s.lastStep >= stepInterval(now - s.birth)) {
            cocip::disperse(s.plume, air, s.shear, now - s.lastStep);
            if (s.fire) {
                s.plume.width = std::min(s.plume.width, 18.0);
                s.plume.depth = std::min(s.plume.depth, 18.0);
            }
            if (s.ice.alive) cocip::step(s.ice, air, s.shear, now - s.lastStep, false);
            s.lastStep = now;
        }
        return;
    }
    if (s.plume.alive && now - s.lastStep >= stepInterval(now - s.birth)) {
        cocip::step(s.plume, air, s.shear, now - s.lastStep);
        s.lastStep = now;
    }
}

Airflow::Drawn Airflow::drawn(const Sample& s, const cocip::AirAt& air, double now) {
    const double age = now - s.birth;
    if (s.smoke) {
        // a rocket's smoke: the plume part alone, from its start, its section as it has spread; its ice seen as a jet's
        // is, its section the ice's own (fallen, spread with it) as far as it outweighs the smoke
        Drawn w;
        double smokeE = s.smokePrimaryE * smoothstep(0.0, kPrimaryShows, age) + s.smokeSecondaryE * smoothstep(0.0, kSecondaryShows, age);
        if (s.mist) smokeE = s.smokePrimaryE * smoothstep(0.0, 0.055, age) * std::exp(-age / kMistLifeS); // (a fuel mist streaming & evaporating)
        const double iceE = s.ice.alive ? std::max(cocip::extinctionPerMetre(s.ice), 0.0) * smoothstep(0.0, kCondense, age) : 0.0;
        const double k = smokeE + iceE > 0.0 ? iceE / (smokeE + iceE) : 0.0;
        w.plumeE = smokeE + iceE;
        // Expand near-source envelopes smoothly from the physical handoff radius (damaged tank leak
        // orifice or glowing rocket flame tail) up to full CoCiP plume width so plumes never pop in
        // as flat-cut cylinders inside the airframe or split away from the curved flame.
        double smokeWidth = s.plume.width, smokeDepth = s.plume.depth;
        if (s.mist && age < 0.45) {
            const double leakW = std::min(s.plume.width, 0.09);
            const double grow = smoothstep(0.0, 0.45, age);
            smokeWidth = leakW + (s.plume.width - leakW) * grow;
            smokeDepth = leakW + (s.plume.depth - leakW) * grow;
        } else if (!s.fire && !s.mist && age < 0.12) {
            const double nozzleW = std::min(s.plume.width, std::max(0.22, 2.2 * s.exitRadius));
            const double grow = smoothstep(0.0, 0.12, age);
            smokeWidth = nozzleW + (s.plume.width - nozzleW) * grow;
            smokeDepth = nozzleW + (s.plume.depth - nozzleW) * grow;
        }
        w.plumeSyy = 0.125 * ((1.0 - k) * smokeWidth * smokeWidth + k * s.ice.width * s.ice.width);
        w.plumeSzz = 0.125 * ((1.0 - k) * smokeDepth * smokeDepth + k * s.ice.depth * s.ice.depth);
        w.plumeSyz = (1.0 - k) * s.plume.sigmaYz + k * s.ice.sigmaYz;
        w.plumeDrop = k * (s.flightAltitude - s.ice.altitude);
        if (s.fire) {
            w.albedo = s.albedo;
            w.flameK = s.handOver > 0.0 ? 0.0 : flameAt(age, s.fireScale);
            // (a near field drawn elsewhere: the share of its soot it has lost by now - the two together the soot's)
            if (s.handOver > 0.0) w.plumeE *= -std::expm1(-s.handOver * std::max(age, 0.0));
            w.plumeE *= 1.0 - smoothstep(14.0, 22.0, age);
        }
        return w;
    }
    const double f = s.vortexTime > 0.0 ? smoothstep(0.0, s.vortexTime, age) : 1.0;
    const double width = s.jetWidth + (s.plume.width - s.jetWidth) * f;
    const double depth = s.jetDepth + (s.plume.depth - s.jetDepth) * f;
    const double plumeE = s.plume.alive ? cocip::extinctionPerMetre(s.plume) : 0.0;
    // through the vortex phase: CoCiP's initial ice for the plume's size as drawn
    double youngE = 0.0;
    if (width > 0.0 && depth > 0.0) {
        const cocip::Air a = air(s.flightAltitude);
        cocip::Plume y;
        y.width = width;
        y.depth = depth;
        y.iwc = cocip::initialIwc(a, s.fuelDist, width, depth);
        y.nIcePerM = s.youngN;
        cocip::properties(y, a, 0.0, s.shear);
        youngE = cocip::extinctionPerMetre(y);
    }
    const double condensed = smoothstep(0.0, kCondense, age);
    const double E = (youngE + (plumeE - youngE) * f) * condensed;
    // the wake: rolled up within kRollUpSpans spans, the pair descending at its speed to CoCiP's descent, the
    // Crow wave growing to touch at the lifespan, then the rings, which dissolve over another
    const double rolled = s.rollUp > 0.0 ? smoothstep(0.0, s.rollUp, age) : 1.0;
    const double b0 = s.separation;
    const double halfSpacing = s.jetHalf + (0.5 * b0 - s.jetHalf) * rolled;
    // (the pair's descent slowed by the buoyancy of the air it carries down, as in stably stratified air: its starting
    // speed easing to rest at CoCiP's descent, a quarter of the buoyant oscillation; at its starting speed to a stop at
    // the bottom, the trail's sinking part met its level part at a corner)
    const double descent = s.dzMax > 0.0 ? s.dzMax * std::sin(std::min(s.descentSpeed * age / s.dzMax, 1.5707963267948966)) : 0.0;
    const double link = std::max(s.linkTime, 1e-3);
    const double crow = 0.5 * b0 * std::exp(std::min(kCrowGrowth * s.descentSpeed / std::max(b0, 1e-3) * (age - link), 0.0));
    const double rings = smoothstep(0.85 * link, link, age);
    const double young = 1.0 - smoothstep(link, 2.0 * link, age);
    const double tube = s.jetRadius + (0.2 * b0 - s.jetRadius) * rolled;
    const double plumeDrop = s.flightAltitude - s.plume.altitude;
    // the parts: the primary wake carries the ice down, where it sublimates as CoCiP's descent has it; the secondary
    // wake stays at the flight level and keeps its ice while the air there is supersaturated over ice - behind a
    // B747-400 in air at about 101 % it persisted after the primary wake had sublimated at 170 s (Sussmann and Gierens
    // 1999) - until the wake has dissolved into the plume
    const cocip::Air flight = air(s.flightAltitude);
    const bool supersaturated = flight.specificHumidity >= cocip::qSatIce(flight.temperature, flight.pressure);
    // Secondary wake (Sussmann & Gierens 1999) is ice detrained from the descending vortex pair after roll-up,
    // never a plume emitted out of the centerline fuselage immediately behind wing-mounted engines.
    const double secondaryRamp =
        (s.rollUp > 0.0 ? smoothstep(s.rollUp * 0.8, s.rollUp * 2.5, age) : 1.0) *
        smoothstep(2.0 * tube, std::max(2.0 * tube + 1.0, 0.35 * b0), descent);
    const double secShare = kSecondaryShare * secondaryRamp;
    Drawn w;
    w.primaryE = std::max(E, 0.0) * young * (1.0 - secShare);
    w.secondaryE = (supersaturated ? youngE * condensed : std::max(E, 0.0)) * young * secShare;
    w.plumeE = std::max(E, 0.0) * (1.0 - young);
    w.plumeSyy = 0.125 * s.plume.width * s.plume.width;
    w.plumeSzz = 0.125 * s.plume.depth * s.plume.depth;
    w.plumeSyz = s.plume.sigmaYz;
    w.plumeDrop = plumeDrop;
    w.b0 = b0;
    w.halfSpacing = halfSpacing;
    w.descent = descent;
    w.crow = crow;
    w.rings = rings;
    w.tube = tube;
    w.young = young;
    return w;
}

double Airflow::flameAt(double age, double scale) {
    if (age < 0.0) return 0.0;
    const double hold = kFlameS * scale, cool = kFlameCoolS * scale;
    const double T = age < hold ? kFlameK : kFlameK * std::exp(-(age - hold) / cool);
    return T >= 700.0 ? T : 0.0;
}

Airflow::Sample Airflow::layFire(double rateKgS, double airspeedMs, double altitude, const cocip::Shear& shear, const cocip::AirAt& air,
                                 const vsg::dvec3& at, double now) {
    (void)air;
    Sample s;
    s.smoke = true;
    s.fire = true;
    s.albedo = kSootAlbedo;
    s.at = at;
    s.birth = now;
    s.flightAltitude = altitude;
    s.shear = shear;
    s.lastStep = now;
    // its soot per metre of trail: what burns each second over the metres flown in it
    s.smokePrimaryE = std::max(rateKgS, 0.0) * kFireSootYield * kSootAbsorption / std::max(airspeedMs, 15.0);
    s.plume.altitude = altitude;
    s.fireScale = fireScale(rateKgS);
    s.plume.width = s.plume.depth = kFireWidth * s.fireScale;
    s.plume.alive = true;
    return s;
}

void Airflow::ignite(std::size_t slot, const std::string& component, double rateKgS, double now, double mistKgS) {
    for (auto& f : fires_)
        if (f.slot == slot && f.component == component) {
            f.rateKgS = rateKgS, f.mistKgS = std::max(mistKgS, 0.0);
            return;
        }
    if (rateKgS > 0.0 || mistKgS > 0.0) fires_.push_back(Fire{slot, component, rateKgS, now, std::max(mistKgS, 0.0)});
}

void Airflow::smokeFrom(std::size_t i, const sim::VehicleState& st, const VehicleVisuals::Shape& shape, const Exhaust* exhaust,
                        const cocip::AirAt& air, double now) {
    // the motor (the first the manifest names): its thrust, its nozzle's exit where the model's node has it
    const int engine = shape.rockets.begin()->first;
    const auto& rocket = shape.rockets.begin()->second;
    const double thrust = engine < st.engineCount && engine < sim::VehicleState::kMaxEngines ? std::max(finite(st.thrustN[engine]), 0.0) : 0.0;
    const double V = finite(st.airspeedTrueMs), altitude = finite(st.altitudeMslM);
    vsg::dvec3 exit(shape.valid && std::isfinite(shape.lo.x) ? shape.lo.x : 0.0, 0.0, 0.0);
    vsg::dvec3 jetDir(-1.0, 0.0, 0.0);
    for (const auto& jet : shape.jets) {
        if (jet.engine == engine) {
            exit = jet.exit;
            if (vsg::length2(jet.direction) > 1e-6) jetDir = vsg::normalize(jet.direction);
            break;
        }
    }
    const bool burning = thrust > 0.0 && V > 30.0;
    Source* src = source(static_cast<int>(i), burning);
    if (!src) return;
    src->used = true;
    // Anchor missile white smoke cleanly aft of the glowing rocket flame tail so exhaust never billows
    // forward over the missile's aft steering fins.
    const double aftOffset = std::max(0.65, 5.5 * rocket.exitDiameterM);
    vsg::dvec3 bodyAt = exit + jetDir * aftOffset;
    double handoffRadius = 0.45 * rocket.exitDiameterM;
    vsg::dvec3 anchorBody(0.0, 0.0, 0.0);
    double anchorRadius = 0.0;
    if (burning && exhaust && exhaust->smokeAnchorBody(i, engine, anchorBody, anchorRadius)) {
        const double anchorAft = vsg::dot(anchorBody - exit, jetDir);
        if (anchorAft >= aftOffset) bodyAt = anchorBody;
        handoffRadius = std::min(std::max(handoffRadius, anchorRadius), 0.72 * rocket.exitDiameterM);
    }
    const vsg::dvec3 at = bodyToEcef(st) * bodyAt;
    vsg::dvec3 curDir = bodyAxisEcef(st, 0);
    if (!src->samples.empty()) {
        const vsg::dvec3 step = at - src->samples.back().at;
        const double stepLen = vsg::length(step);
        if (stepLen > 1.0) curDir = step / stepLen;
    }
    const double turnRate = std::hypot(finite(st.angularRateBodyRadS[1]), finite(st.angularRateBodyRadS[2]));
    const bool bent = vsg::length2(src->lastCommitDir) > 0.5 && vsg::dot(curDir, src->lastCommitDir) < 0.99978; // ~1.2 deg
    const double dtSinceCommit = now - src->lastCommit;
    // Guard against non-physical teleports (e.g. replay seek/loop or reused slot): never bridge a multi-km jump with a ghost streak.
    const double jumpM = src->samples.empty() ? 0.0 : vsg::length(at - src->samples.back().at);
    const double maxPlausibleJumpM = std::max(600.0, 4.0 * std::max(V, 120.0) * std::clamp(std::abs(dtSinceCommit), 0.1, 2.0));
    const bool teleported = !src->samples.empty() && jumpM > maxPlausibleJumpM;
    if (teleported) {
        src->forming = false;
        src->lastCommitDir = vsg::dvec3(0.0, 0.0, 0.0);
    }
    const bool commitDue = !src->forming || dtSinceCommit >= 0.08 || (dtSinceCommit >= 0.025 && (bent || turnRate > 0.20));
    if (burning && commitDue) {
        if (src->samples.size() >= kSamples - 1) { // full: the oldest half thinned in-place, as a contrail's
            const std::size_t half = src->samples.size() / 2;
            std::size_t write = 0;
            for (std::size_t k = 0; k < src->samples.size(); ++k)
                if (k >= half || k % 2 == 0) {
                    if (write != k) src->samples[write] = src->samples[k];
                    ++write;
                }
            src->samples.resize(write);
        }
        // (its propellant flow the simulation's, where it says it)
        const double burnt = i < flows_.size() && engine >= 0 && engine < sim::VehicleState::kMaxEngines ? flows_[i][static_cast<std::size_t>(engine)] : 0.0;
        const Smoke m{rocket.smoke, thrust, V, 0.5 * rocket.exitDiameterM, std::isfinite(burnt) ? std::max(burnt, 0.0) : 0.0};
        const cocip::Shear shear{kShear, kShear * 2.0 / 3.14159265358979323846};
        Sample s = laySmoke(m, altitude, shear, air, at, now);
        s.exitRadius = std::max(s.exitRadius, handoffRadius);
        s.flown = src->samples.empty() ? 0.0 : src->samples.back().flown + vsg::length(at - src->samples.back().at);
        if (src->samples.empty()) src->phase = static_cast<double>(i % 7) * 0.9;
        s.gapBefore = !src->forming;
        s.up = -bodyAxisEcef(st, 2);
        src->samples.push_back(s);
        src->lastCommit = now;
        src->lastCommitDir = curDir;
    }
    src->forming = burning;
    src->headAt = at;
    src->headUp = -bodyAxisEcef(st, 2);
    src->headAltitude = altitude;
}

cocip::Air Airflow::airAt(const Air& a, double h) {
    // the world's standard atmosphere from its sea level's temperature and pressure (to the tropopause, isothermal
    // above), its humidity relative to water; none given, a typical day's (typicalHumidity)
    constexpr double g = 9.80665, Rd = 287.05, L = 0.0065, eps = 287.05 / 461.51;
    const double T0 = a.seaLevelK > 150.0 ? a.seaLevelK : 288.15, p0 = a.seaLevelPa > 1000.0 ? a.seaLevelPa : 101325.0;
    double T, p;
    if (h <= 11000.0) {
        T = T0 - L * h;
        p = p0 * std::pow(T / T0, g / (Rd * L));
    } else {
        const double T11 = T0 - L * 11000.0, p11 = p0 * std::pow(T11 / T0, g / (Rd * L));
        T = T11;
        p = p11 * std::exp(-g * (h - 11000.0) / (Rd * T11));
    }
    const double q = a.humidity > 0.0 ? std::min(a.humidity, 1.0) * eps * cocip::eSatLiquid(T) / p
                                      : typicalHumidityOverIce(h) * cocip::qSatIce(T, p);
    return {T, p, q};
}

double Airflow::typicalHumidityOverIce(double h) {
    // a typical day (an assumption: the world gives no humidity): near the ground 70 % over water, drying to 50 % by
    // 5 km; through the upper troposphere 60 % over ice - short of the ice saturation persistent contrails need, as
    // the air at cruise levels is most of the time; above the tropopause (11 km) the stratosphere's dry air, 30 %
    const auto overIce = [](double rhWater, double z) {
        const double T = 288.15 - 0.0065 * std::min(z, 11000.0);
        return rhWater * cocip::eSatLiquid(T) / cocip::eSatIce(T);
    };
    if (h <= 5000.0) return overIce(0.7 - 0.2 * std::clamp(h / 5000.0, 0.0, 1.0), std::max(h, 0.0));
    const double low = overIce(0.5, 5000.0), upper = 0.6, strat = 0.3;
    if (h <= 8000.0) return low + (upper - low) * (h - 5000.0) / 3000.0;
    if (h <= 11000.0) return upper;
    return upper + (strat - upper) * std::clamp((h - 11000.0) / 1000.0, 0.0, 1.0);
}


Airflow::Airflow(std::size_t slots, vsg::ref_ptr<const vsg::Options> options, const std::filesystem::path& shaders, const AtmosphereTables& tables,
                 bool coarseShading) {
    (void)options;
    root_ = vsg::Group::create();
    switch_ = vsg::Switch::create();
    root_->addChild(switch_);
    aircraft_.assign(slots, vsg::dvec2(0.0, 0.0));
    const CloudNoise noise = shaders.empty() ? CloudNoise{} : loadCloudNoise(shaders.parent_path());
    if (shaders.empty() || !tables.valid() || !noise.valid()) {
        LOG_WARN("world") << "no contrails: the clouds' shaders, noises or the atmosphere's tables are missing";
        return;
    }
    const std::uint32_t maxSamples = static_cast<std::uint32_t>(kSources * kDrawn);
    const std::uint32_t table = (maxSamples + 2u) * static_cast<std::uint32_t>(kStride);
    const std::string cap = "#define CONTRAIL_CAP " + std::to_string(kDrawn) + "\n#define CONTRAIL_STRIDE " + std::to_string(kStride) +
                            "\n#define BLACKBODY_AT " + std::to_string(table) + "\n#define BLACKBODY_ROWS " +
                            std::to_string(SunlitBlackbody::kRows) + "\n";
    auto vertex = loadCloudShader(shaders, "contrail.vert", VK_SHADER_STAGE_VERTEX_BIT, cap);
    auto fragment = loadCloudShader(shaders, "contrail.frag", VK_SHADER_STAGE_FRAGMENT_BIT, cap);
    vsg::ShaderStages stages{vertex, fragment};
    auto compiler = vsg::ShaderCompiler::create();
    if (!vertex || !fragment || !compiler->supported() || !compiler->compile(stages)) {
        LOG_WARN("world") << "contrail shaders did not build; no contrails";
        return;
    }

    const VkShaderStageFlags both = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
    vsg::DescriptorSetLayoutBindings bindings{{0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, both, nullptr},
                                              {1, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, both, nullptr}};
    for (std::uint32_t b : {3u, 4u, 6u, 7u, 8u, 20u}) bindings.push_back({b, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, both, nullptr});
    auto setLayout = vsg::DescriptorSetLayout::create(bindings);
    auto layout = vsg::PipelineLayout::create(vsg::DescriptorSetLayouts{setLayout}, vsg::PushConstantRanges{{VK_SHADER_STAGE_VERTEX_BIT, 0, 128}});
    samples_ = vsg::vec4Array::create(table + SunlitBlackbody::kRows, vsg::vec4(0.0f, 0.0f, 0.0f, -1.0f));
    blackbody_.write(*samples_, table);
    frame_ = vsg::vec4Array::create(4, vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));
    for (auto& d : {samples_, frame_}) d->properties.dataVariance = vsg::DYNAMIC_DATA;
    vsg::Descriptors descriptors{vsg::DescriptorBuffer::create(samples_, 0, 0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER),
                                 vsg::DescriptorBuffer::create(frame_, 1, 0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER)};
    descriptors.push_back(vsg::DescriptorImage::create(noise.shape, 3, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER));
    descriptors.push_back(vsg::DescriptorImage::create(noise.detail, 4, 0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER));
    for (const auto& d : tables.descriptors()) descriptors.push_back(d);
    auto set = vsg::DescriptorSet::create(setLayout, descriptors);

    // premultiplied over, depth tested and not written (a contrail hides nothing); each segment's box by its far faces
    auto raster = vsg::RasterizationState::create();
    raster->cullMode = VK_CULL_MODE_FRONT_BIT;
    auto assembly = vsg::InputAssemblyState::create();
    assembly->topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP;
    auto depth = vsg::DepthStencilState::create();
    depth->depthWriteEnable = VK_FALSE;
    auto blend = vsg::ColorBlendState::create();
    blend->attachments = {VkPipelineColorBlendAttachmentState{
        VK_TRUE, VK_BLEND_FACTOR_ONE, VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA, VK_BLEND_OP_ADD, VK_BLEND_FACTOR_ONE,
        VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA, VK_BLEND_OP_ADD,
        VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT}};
    vsg::GraphicsPipelineStates states{vsg::VertexInputState::create(), assembly, raster, vsg::MultisampleState::create(), blend, depth};
    // shaded a fragment to 2 x 2 pixels on a large window (setScreen), the edges, depth and coverage still each pixel's:
    // the march is the costliest thing the frame draws, each pixel through every stretch of trail in front of it -
    // fullscreen at 3840 x 2160, inside a fighter's trail, 7.2 ms of an 11.4 ms frame - and the ice is soft
    if (coarseShading) {
        states.push_back(vsg::DynamicState::create(
            VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR, VK_DYNAMIC_STATE_FRAGMENT_SHADING_RATE_KHR));
        shadingRate_ = ShadingRate::create();
    }
    auto trails = vsg::StateGroup::create();
    trails->add(vsg::BindGraphicsPipeline::create(vsg::GraphicsPipeline::create(layout, stages, states)));
    trails->add(vsg::BindDescriptorSet::create(VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, set));
    ribbonDraw_ = vsg::Draw::create(14, 0, 0, 0); // (a box a segment, one strip)
    if (shadingRate_) trails->addChild(shadingRate_);
    trails->addChild(ribbonDraw_);
    ribbonAt_ = vsg::MatrixTransform::create();
    ribbonAt_->addChild(trails);
    switch_->addChild(true, ribbonAt_);
    state_ = trails;
    sources_.resize(kSources);
}

void Airflow::setVisible(bool on) {
    if (on == visible_) return;
    visible_ = on;
    switch_->setAllChildren(on);
    if (!on)
        for (auto& s : sources_) s = Source{};
}

void Airflow::clear() {
    for (auto& s : sources_) s = Source{};
    fires_.clear();
    lastTime_ = -1.0;
    clock_ = std::numeric_limits<double>::quiet_NaN();
    prevUsed_ = 0;
    if (ribbonDraw_) ribbonDraw_->instanceCount = 0u;
}

void Airflow::setScreen(std::uint32_t width, std::uint32_t height) {
    screen_ = vsg::vec2(static_cast<float>(std::max<std::uint32_t>(width, 1)), static_cast<float>(std::max<std::uint32_t>(height, 1)));
    // Keep full 1x1 native shading resolution so close-up fuel-mist, fire and contrail silhouettes never pixelate.
    coarse_ = 1u;
    if (shadingRate_) static_cast<ShadingRate*>(shadingRate_.get())->size = coarse_;
}

void Airflow::setAircraft(std::size_t slot, double wingspanM, double massWithoutFuelKg) {
    if (slot >= aircraft_.size()) aircraft_.resize(slot + 1, vsg::dvec2(0.0, 0.0));
    aircraft_[slot] = vsg::dvec2(std::max(wingspanM, 0.0), std::max(massWithoutFuelKg, 0.0));
}

Airflow::Source* Airflow::source(int slot, bool create) {
    Source* free = nullptr;
    for (auto& s : sources_) {
        if (s.slot == slot) return &s;
        if (!free && s.slot < 0) free = &s;
    }
    if (!free || !create) return nullptr;
    *free = Source{};
    free->slot = slot;
    free->samples.reserve(kSamples);
    return free;
}

void Airflow::update(Span<const sim::VehicleState> states, const std::vector<unsigned char>& alive, const VehicleVisuals& visuals,
                     const vsg::dmat4& projection, const vsg::dvec3& eye, const vsg::EllipsoidModel& ellipsoid, const vsg::dvec3& sunEcef,
                     const ipc::TacticalOverlayFrameV1* tactical) {
    if (!state_ || !visible_) return;
    const std::size_t n = std::min({states.size(), alive.size(), visuals.count()});

    // the world's clock: from the vehicles, the same for all of them
    double now = clock_;
    for (std::size_t i = 0; i < n && !std::isfinite(now); ++i)
        if (alive[i] && std::isfinite(states[i].simTime)) now = states[i].simTime;
    if (!std::isfinite(now)) now = lastTime_ >= 0.0 ? lastTime_ : 0.0;
    if (now < lastTime_ - 0.5) // a reset or a replay's seek: the trails were somewhere else
        for (auto& s : sources_) s = Source{};
    const double frameDt = lastTime_ >= 0.0 ? std::clamp(now - lastTime_, 0.0, 1.0) : 0.0;
    lastTime_ = now;

    const cocip::AirAt air = [this](double h) { return airAt(air_, h); };
    const double fromRad = vsg::radians(air_.windFromDeg);

    // nearest first: they get the trails when there are more than can be kept
    orderScratch_.clear();
    for (std::size_t i = 0; i < n; ++i)
        if (alive[i] && visuals.visible(i) && !states[i].diverged && visuals.shape(i).valid)
            orderScratch_.emplace_back(vsg::length(positionEcef(states[i]) - eye), i);
    std::sort(orderScratch_.begin(), orderScratch_.end());
    for (auto& s : sources_) s.used = false;
    // Any slot no longer alive/visible stops forming immediately so a despawned or reused slot never stretches a chord.
    for (auto& s : sources_) {
        if (s.slot >= 0 && s.slot < kFireKey) {
            const std::size_t idx = (s.slot >= kSubPairKey)
                ? static_cast<std::size_t>((s.slot - kSubPairKey) / 8)
                : static_cast<std::size_t>(s.slot);
            if (idx >= n || !alive[idx] || !visuals.visible(idx) || states[idx].diverged) {
                s.forming = false;
            }
        }
    }
    for (const auto& [distance, i] : orderScratch_) {
        if (distance >= kRange) break;
        const auto& st = states[i];
        const auto& shape = visuals.shape(i);
        if (!shape.rockets.empty()) {
            smokeFrom(i, st, shape, visuals.exhaustData(), air, now);
            continue;
        }
        if (shape.jets.empty()) continue;
        const double V = finite(st.airspeedTrueMs);
        const double altitude = finite(st.altitudeMslM);
        // the jets: group laterally symmetric wing-pod pairs (e.g. E-3G / KC-135R / C-17A / B-52H inner & outer pairs)
        // so every engine nacelle trails its own contrail before wingtip-vortex roll-up, while single/close-twin fighters
        // remain one cluster.
        const ipc::TacticalPropulsionExtWireV1* propExt = nullptr;
        if (tactical) {
            for (const auto& pe : tactical->propulsion)
                if (pe.slot == static_cast<std::uint32_t>(i)) { propExt = &pe; break; }
        }
        const Exhaust* exhaustPtr = visuals.exhaustData();
        struct JetCluster {
            vsg::dvec3 mid{0.0, 0.0, 0.0};
            double loY = 1e9, hiY = -1e9, radius = 0.0, thrust = 0.0, burnt = 0.0, meanAbsY = 0.0;
            std::size_t count = 0;
        };
        std::vector<std::size_t> jetOrder(shape.jets.size());
        for (std::size_t j = 0; j < shape.jets.size(); ++j) jetOrder[j] = j;
        std::sort(jetOrder.begin(), jetOrder.end(), [&](std::size_t a, std::size_t b) {
            return std::abs(shape.jets[a].exit.y) < std::abs(shape.jets[b].exit.y);
        });
        std::vector<JetCluster> clusters;
        double thrust = 0.0, burnt = 0.0;
        for (std::size_t jIdx : jetOrder) {
            const auto& jet = shape.jets[jIdx];
            const double absY = std::abs(jet.exit.y);
            if (clusters.empty() || (clusters.size() < 4 && std::abs(absY - clusters.back().meanAbsY) > 2.2)) {
                clusters.push_back(JetCluster{});
            }
            JetCluster& cl = clusters.back();
            vsg::dvec3 anchorBody(0.0, 0.0, 0.0);
            double anchorR = 0.0;
            if (exhaustPtr && exhaustPtr->smokeAnchorBody(i, jet.engine, anchorBody, anchorR)) {
                cl.mid += anchorBody;
            } else {
                cl.mid += jet.exit + jet.direction * 0.5;
            }
            cl.loY = std::min(cl.loY, jet.exit.y);
            cl.hiY = std::max(cl.hiY, jet.exit.y);
            cl.radius = std::max(cl.radius, jet.radius);
            cl.meanAbsY = (cl.meanAbsY * static_cast<double>(cl.count) + absY) / static_cast<double>(cl.count + 1);
            cl.count += 1;
            const int e = jet.engine;
            if (propExt && e >= 0 && static_cast<std::uint32_t>(e) < std::min<std::uint32_t>(propExt->engineCount, ipc::kTacticalMaxEnginesV1)) {
                const double et = std::max(finite(propExt->thrustN[e]), 0.0);
                const double ef = std::max(finite(propExt->fuelFlowKgS[e]), 0.0);
                cl.thrust += et;
                cl.burnt += ef;
            } else if (!propExt && e >= 0 && e < st.engineCount && e < sim::VehicleState::kMaxEngines) {
                const double et = std::max(finite(st.thrustN[e]), 0.0);
                cl.thrust += et;
                thrust += et;
            }
        }
        if (propExt && propExt->engineCount > 0u) {
            // B-57: exact per-engine thrust and fuel flow across all 8 engines (e.g. B-52H 8x TF33).
            for (std::uint32_t e = 0; e < std::min<std::uint32_t>(propExt->engineCount, ipc::kTacticalMaxEnginesV1); ++e) {
                thrust += std::max(finite(propExt->thrustN[e]), 0.0);
                burnt += std::max(finite(propExt->fuelFlowKgS[e]), 0.0);
            }
        }
        // the fuel flow: what its engines burn as the simulation has it; not told (a recording from before it was),
        // the thrust's power over the fuel's energy at pycontrails' engine efficiency
        if (burnt <= 0.0 && i < flows_.size()) {
            for (int e = 0; e < std::min(st.engineCount, sim::VehicleState::kMaxEngines); ++e)
                burnt += std::isfinite(flows_[i][static_cast<std::size_t>(e)]) ? std::max(flows_[i][static_cast<std::size_t>(e)], 0.0) : 0.0;
            // (engines past the state's four burn as the four do when extended propulsion sidecar is absent)
            if (st.engineCount > sim::VehicleState::kMaxEngines) burnt *= static_cast<double>(st.engineCount) / sim::VehicleState::kMaxEngines;
        }
        const double totalFuelFlow = burnt > 0.0 ? burnt : thrust * V / (kEngineEfficiency * kQFuel);
        const vsg::dvec2 known = i < aircraft_.size() ? aircraft_[i] : vsg::dvec2(0.0, 0.0);
        const double span = known.x > 0.0 ? known.x : std::max(2.0 * std::abs(shape.tip.y), 2.0);
        const double mass = (known.y > 0.0 ? known.y : 120.0 * span * span) + std::max(finite(st.fuelKg), 0.0);
        // the shear: its part across the track as the world's wind lies to it (2/pi of it, the mean, without wind)
        const vsg::dvec2 track(finite(st.velocityNedMs[1]), finite(st.velocityNedMs[0])); // east, north
        double across = 2.0 / 3.14159265358979323846;
        if (air_.windMs > 0.1 && vsg::length(track) > 1.0) {
            const vsg::dvec2 wind(-std::sin(fromRad), -std::cos(fromRad));
            const vsg::dvec2 t = vsg::normalize(track);
            across = std::abs(t.x * wind.y - t.y * wind.x);
        }
        const cocip::Shear shear{kShear, kShear * across};
        // (the criterion at the efficiency it flies at: its thrust's power over what it burns, where that is told)
        const auto sac = cocip::formation(air(altitude), engineEfficiency(thrust, V, burnt));
        const vsg::dmat4 toEcef = bodyToEcef(st);
        const vsg::dvec3 up = -bodyAxisEcef(st, 2);
        double clusterThrustSum = 0.0;
        for (const auto& cl : clusters) clusterThrustSum += cl.thrust;

        for (std::size_t ci = 0; ci < clusters.size(); ++ci) {
            const JetCluster& cl = clusters[ci];
            const double frac = (cl.burnt > 0.0 && burnt > 0.0)
                ? (cl.burnt / burnt)
                : ((clusterThrustSum > 1e-3) ? (cl.thrust / clusterThrustSum)
                                             : (static_cast<double>(cl.count) / static_cast<double>(shape.jets.size())));
            const double fuelFlow = totalFuelFlow * frac;
            const bool forms = sac.forms && fuelFlow > 0.0 && V > 30.0;
            const int slotKey = (ci == 0) ? static_cast<int>(i) : (kSubPairKey + static_cast<int>(i) * 8 + static_cast<int>(ci));
            Source* src = source(slotKey, forms);
            if (!src) continue;
            src->used = true;
            const vsg::dvec3 mid = cl.mid / static_cast<double>(cl.count);
            const vsg::dvec3 at = toEcef * mid;
            if (!src->samples.empty()) {
                const double jumpM = vsg::length(at - src->samples.back().at);
                const double maxJumpM = std::max(800.0, 4.0 * std::max(V, 120.0) * std::clamp(std::abs(now - src->lastCommit), 0.25, 3.0));
                if (jumpM > maxJumpM) src->forming = false;
            }
            if (forms && (!src->forming || now - src->lastCommit >= kInterval)) {
                if (src->samples.size() >= kSamples - 1) { // (one left for the head)
                    // full: thin oldest half in-place while preserving gapBefore boundaries on kept samples
                    const std::size_t half = src->samples.size() / 2;
                    std::size_t write = 0;
                    bool carryGap = false;
                    for (std::size_t k = 0; k < src->samples.size(); ++k) {
                        if (k >= half || k % 2 == 0) {
                            if (write != k) src->samples[write] = src->samples[k];
                            if (carryGap) {
                                src->samples[write].gapBefore = true;
                                carryGap = false;
                            }
                            ++write;
                        } else if (src->samples[k].gapBefore) {
                            carryGap = true;
                        }
                    }
                    src->samples.resize(write);
                }
                const cocip::Aircraft ac{span, mass, V, fuelFlow};
                Sample s = lay(Emitter{ac, altitude, 0.5 * (cl.hiY - cl.loY), cl.radius, shear}, air, at, now);
                s.flown = src->samples.empty() ? 0.0 : src->samples.back().flown + vsg::length(at - src->samples.back().at);
                if (src->samples.empty()) src->phase = static_cast<double>((i * 3 + ci) % 7) * 0.9;
                s.gapBefore = !src->forming;
                s.up = up;
                src->samples.push_back(s);
                src->lastCommit = now;
            }
            src->forming = forms;
            src->headAt = at;
            src->headUp = up;
            src->headAltitude = altitude;
        }
    }

    // the fires: each a trail of its own from where its component is on the vehicle - while it burns in flight
    // (stationary / crashed / low-speed ground fires rise buoyantly in NVIDIA Flow rather than forming an airstream tube)
    for (std::size_t f = 0; f < fires_.size(); ++f) {
        const Fire& fire = fires_[f];
        const std::size_t i = fire.slot;
        const VehicleVisuals::Component* part = nullptr;
        if (i < n && alive[i] && visuals.shape(i).valid)
            for (const auto& c : visuals.shape(i).components)
                if (c.name == fire.component) { part = &c; break; }
        const double airspeed = part ? finite(states[i].airspeedTrueMs) : 0.0;
        const bool inFlight = part && !states[i].crashed;
        const bool burning = inFlight && airspeed > 25.0 && fire.rateKgS > 0.0 && now >= fire.since;
        // Un-ignited fuel leaks (rateKgS <= 0, mistKgS > 0) ALWAYS emit pure white vaporizing kerosene mist (Grade 1)
        // even while NVIDIA Flow handles ignited fires; ignited fires emit separate mist only without Flow handover.
        const bool misting = inFlight && airspeed > 20.0 && fire.mistKgS > 0.0 && now >= fire.since && (!burning || fireHandOver_ <= 0.0);
        if (Source* mist = source(kFireKey + 4096 + static_cast<int>(f), misting)) {
            mist->used = true;
            if (!misting) mist->forming = false;
            else {
                const auto& st = states[i];
                const auto& shp = visuals.shape(i);
                // Release leaking fuel mist from the aft-ventral boundary clear of the dorsal spine so ventral
                // fuselage leaks trail cleanly below and behind the hull instead of poking through upper skin.
                vsg::dvec3 leakBody = part->at + vsg::dvec3(-part->half.x, 0.0, part->half.z + 0.18);
                if (std::abs(part->at.y) < 1.2) {
                    const double bellyZ = (shp.valid && std::isfinite(shp.hi.z)) ? (shp.hi.z + 0.15) : (part->at.z + part->half.z + 0.30);
                    leakBody.z = std::max(leakBody.z, bellyZ);
                    if (shp.valid && std::isfinite(shp.lo.x))
                        leakBody.x = std::min(leakBody.x, shp.lo.x + 1.4);
                }
                const vsg::dvec3 at = bodyToEcef(st) * leakBody;
                const double V = airspeed, altitude = finite(st.altitudeMslM);
                const double movedM = mist->samples.empty() ? 1e9 : vsg::length(at - mist->samples.back().at);
                if (!mist->forming || (now - mist->lastCommit >= kInterval && movedM >= 1.5)) {
                    const cocip::Shear shear{kShear, kShear * 2.0 / 3.14159265358979323846};
                    Sample m = layFire(std::max(fire.rateKgS, fire.mistKgS), V, altitude, shear, air, at, now);
                    m.fire = false, m.mist = true, m.albedo = 1.0; // (white: droplets that scatter)
                    // Pure un-ignited fuel leaks (Grade 1) form a realistic translucent vaporizing kerosene ribbon.
                    m.smokePrimaryE = fire.mistKgS * kMistExtinction * (!burning ? 0.72 : 0.85) / std::max(V, 20.0) * smoothstep(20.0, 35.0, V);
                    const double mistWidthScale = !burning ? 0.28 : 0.85;
                    m.plume.width = m.plume.depth = kFireWidth * mistWidthScale * fireScale(std::max(fire.rateKgS + fire.mistKgS, 0.25));
                    m.flown = mist->samples.empty() ? 0.0 : mist->samples.back().flown + vsg::length(at - mist->samples.back().at);
                    m.gapBefore = !mist->forming;
                    m.up = -bodyAxisEcef(st, 2);
                    if (mist->samples.size() >= kSamples - 1) mist->samples.erase(mist->samples.begin());
                    mist->samples.push_back(m);
                    mist->lastCommit = now;
                }
                mist->forming = true;
                mist->headAt = at, mist->headUp = -bodyAxisEcef(st, 2), mist->headAltitude = altitude;
            }
        }
        Source* src = source(kFireKey + static_cast<int>(f), burning);
        if (!src) continue;
        src->used = true;
        if (!burning) {
            src->forming = false;
            continue;
        }
        const auto& st = states[i];
        const vsg::dvec3 at = bodyToEcef(st) * part->at;
        const double V = airspeed, altitude = finite(st.altitudeMslM);
        const double movedM = src->samples.empty() ? 1e9 : vsg::length(at - src->samples.back().at);
        if (!src->forming || (now - src->lastCommit >= kInterval && movedM >= 1.5)) {
            if (src->samples.size() >= kSamples - 1) { // full: the oldest half thinned in-place, as a contrail's
                const std::size_t half = src->samples.size() / 2;
                std::size_t write = 0;
                for (std::size_t k = 0; k < src->samples.size(); ++k)
                    if (k >= half || k % 2 == 0) {
                        if (write != k) src->samples[write] = src->samples[k];
                        ++write;
                    }
                src->samples.resize(write);
            }
            const cocip::Shear shear{kShear, kShear * 2.0 / 3.14159265358979323846};
            Sample s = layFire(fire.rateKgS, V, altitude, shear, air, at, now);
            s.smokePrimaryE *= smoothstep(25.0, 45.0, V);
            s.handOver = fireHandOver_;
            s.flown = src->samples.empty() ? 0.0 : src->samples.back().flown + vsg::length(at - src->samples.back().at);
            if (src->samples.empty()) src->phase = static_cast<double>(f % 7) * 0.9 + 0.4;
            s.gapBefore = !src->forming;
            s.up = -bodyAxisEcef(st, 2);
            src->samples.push_back(s);
            src->lastCommit = now;
        }
        src->forming = true;
        src->headAt = at;
        src->headUp = -bodyAxisEcef(st, 2);
        src->headAltitude = altitude;
    }

    // every sample: carried by the wind (the world's, east and north where the eye is), its CoCiP state stepped as it
    // ages; gone when its plume is
    vsg::dvec3 drift(0.0, 0.0, 0.0);
    if (air_.windMs > 0.0 && frameDt > 0.0) {
        const vsg::dvec3 lla = ellipsoid.convertECEFToLatLongAltitude(eye);
        const double lat = vsg::radians(lla.x), lon = vsg::radians(lla.y);
        const vsg::dvec3 E(-std::sin(lon), std::cos(lon), 0.0);
        const vsg::dvec3 N(-std::sin(lat) * std::cos(lon), -std::sin(lat) * std::sin(lon), std::cos(lat));
        drift = (E * -std::sin(fromRad) + N * -std::cos(fromRad)) * (air_.windMs * frameDt);
    }
    for (auto& src : sources_) {
        if (src.slot < 0) continue;
        std::size_t write = 0;
        bool gap = false;
        for (std::size_t k = 0; k < src.samples.size(); ++k) {
            Sample& s = src.samples[k];
            const double age = now - s.birth;
            s.at += drift;
            Airflow::age(s, air, now);
            // Keep samples until well below visible optical depth so tails dissolve smoothly to zero
            // instead of snapping off at a sharp end-cap plane.
            constexpr double kDeleteTau = 0.25 * kVisibleTau;
            const bool faded = s.plume.alive && age > 2.0 * s.linkTime && age > s.vortexTime && s.plume.tau < kDeleteTau;
            const double iceTau = s.ice.alive ? s.ice.tau : 0.0;
            const bool evaporated = (s.mist && s.smokePrimaryE * std::exp(-age / kMistLifeS) / std::max(s.plume.width, 1e-3) < kDeleteTau) ||
                                    (s.fire && age > 22.0);
            const bool gone = evaporated ? true : s.smoke ? age > kSecondaryShows &&
                                            (s.smokePrimaryE + s.smokeSecondaryE) / std::max(s.plume.width, 1e-3) + iceTau < kDeleteTau
                                      : (!s.plume.alive || faded) && age > s.vortexTime + kCondense;
            if (gone) {
                gap = true;
                continue;
            }
            if (gap) s.gapBefore = true;
            gap = false;
            if (write != k) src.samples[write] = s;
            ++write;
        }
        src.samples.resize(write);
        if (src.samples.empty() && !src.used) src = Source{};
    }

    // the frame: the eye, a pixel's angle, the altitude correction (as the clouds'), the sun, the night light
    {
        const vsg::dvec3 lla = ellipsoid.convertECEFToLatLongAltitude(eye);
        const vsg::dvec3 surface = ellipsoid.convertLatLongAltitudeToECEF(vsg::dvec3(lla.x, lla.y, 0.0));
        const double a2 = ellipsoid.radiusEquator() * ellipsoid.radiusEquator(), b2 = ellipsoid.radiusPolar() * ellipsoid.radiusPolar();
        const vsg::dvec3 normal = vsg::normalize(vsg::dvec3(surface.x / a2, surface.y / a2, surface.z / b2));
        const vsg::dvec3 correction = -(surface - normal * kBottomRadius);
        const vsg::dvec3 sun = vsg::normalize(sunEcef);
        const double pixel = 1.0 / (screen_.y * 0.5 * std::abs(projection[1][1]));
        const Daylight d = daylightAt(sunEcef, normal);
        const double sunUp = vsg::dot(sun, vsg::normalize(eye));
        const double night = (1.0 - std::clamp((sunUp + 0.10) / 0.25, 0.0, 1.0)) * d.ambient;
        const auto F = [](double v) { return static_cast<float>(v); };
        frame_->set(0, vsg::vec4(F(eye.x), F(eye.y), F(eye.z), F(pixel * coarse_))); // (a fragment's: coarse_ pixels)
        frame_->set(1, vsg::vec4(F(correction.x), F(correction.y), F(correction.z), F(kBottomRadius)));
        frame_->set(2, vsg::vec4(F(sun.x), F(sun.y), F(sun.z), F(std::fmod(std::max(now, 0.0), 3600.0))));
        frame_->set(3, vsg::vec4(F(d.ambientColour.x * night), F(d.ambientColour.y * night), F(d.ambientColour.z * night), F(kExposure)));
        frame_->dirty();
    }

    // the samples as drawn: the jets rolled up into the wake's pair, the pair descending, bending and pinching into
    // rings, dissolving into CoCiP's plume. The young trail - where the jets' ice condenses and the wake rolls up, in
    // a fraction of a second - is drawn from samples at fixed ages (kYoungAges) between those laid, along the path
    // between them: it was drawn between samples laid 0.25 s apart, whose ages moved on frame after frame until the
    // next was laid, and the trail behind the jets faded and filled again four times a second
    // Pack only active trail samples contiguously so ribbonDraw_->instanceCount draws active segments alone,
    // avoiding thousands of empty/degenerate bounding-box instances (VIS-M12b).
    const std::size_t maxSamples = kSources * kDrawn;
    std::size_t outIdx = 0;
    double sequence = 0.0;
    drawnScratch_.reserve(kDrawn);
    for (std::size_t k = 0; k < sources_.size(); ++k) {
        const Source& src = sources_[k];
        if (src.slot < 0) continue;
        drawnScratch_.clear();
        {
            // the head: the newest sample again, at the jets now and just born.
            // Guard against zero-length or momentarily reversed head chords right after a 0.25 s commit
            // or exhaust-anchor shift so the live tip segment never flips its tangent 180 deg and twitches.
            bool head = src.used && src.forming && !src.samples.empty();
            Sample h;
            if (head) {
                const Sample& back = src.samples.back();
                const vsg::dvec3 headDelta = src.headAt - back.at;
                const double headDist = vsg::length(headDelta);
                if (headDist < 0.75) {
                    head = false;
                } else if (src.samples.size() >= 2 && !back.gapBefore) {
                    const vsg::dvec3 prevDelta = back.at - src.samples[src.samples.size() - 2].at;
                    const double prevDist = vsg::length(prevDelta);
                    if (prevDist > 0.25 && vsg::dot(headDelta, prevDelta) < 0.35 * headDist * prevDist) {
                        head = false;
                    }
                }
            }
            if (head) {
                h = src.samples.back();
                h.flown += vsg::length(src.headAt - h.at);
                h.at = src.headAt;
                h.up = src.headUp;
                moveAlong(h, src.headAltitude);
                h.birth = now;
                h.gapBefore = false;
            }
            const std::size_t laid = src.samples.size() + (head ? 1 : 0);
            const auto sampleAt = [&](std::size_t idx) -> const Sample& { return idx < src.samples.size() ? src.samples[idx] : h; };
            std::array<double, 16> subParams{};
            for (std::size_t j = 0; j < laid; ++j) {
                const Sample& a = sampleAt(j);
                drawnScratch_.push_back(a);
                if (j + 1 >= laid) break;
                const Sample& b = sampleAt(j + 1);
                const double ta = now - a.birth, tb = now - b.birth;
                if (b.gapBefore || ta <= tb) continue;

                const bool hasPrev = j > 0 && !a.gapBefore;
                const bool hasNext = j + 2 < laid && !sampleAt(j + 2).gapBefore;
                const vsg::dvec3 tA = unitTangent(hasPrev ? sampleAt(j - 1).at : a.at, hasPrev, a.at, b.at, true);
                const vsg::dvec3 tB = unitTangent(a.at, true, b.at, hasNext ? sampleAt(j + 2).at : b.at, hasNext);

                const double segLen = vsg::length(b.at - a.at);
                const double minParamGap = segLen > 1.0 ? std::max(0.05, 0.75 / segLen) : 0.25;
                std::size_t subCount = 0;
                const auto pushUniqueParam = [&](double w) {
                    if (!(w > minParamGap && w < 1.0 - minParamGap) || subCount >= subParams.size()) return;
                    for (std::size_t m = 0; m < subCount; ++m)
                        if (std::abs(subParams[m] - w) < minParamGap) return;
                    subParams[subCount++] = w;
                };
                for (std::size_t g = std::size(kYoungAges); g-- > 0;) { // (oldest first)
                    const double age = kYoungAges[g];
                    if (age <= tb || age >= ta) continue;
                    pushUniqueParam((ta - age) / (ta - tb));
                }
                // Subdivide sharply curved rocket smoke segments with C1 cubic Hermite points so
                // high-G turns remain smooth arcs rather than jagged polylines.
                if (a.smoke && !a.fire && !a.mist) {
                    const vsg::dvec3 chord = b.at - a.at;
                    const double chordLen = vsg::length(chord);
                    if (chordLen > 0.25) {
                        const vsg::dvec3 dAB = chord / chordLen;
                        const double cosMin = std::min(vsg::dot(tA, dAB), vsg::dot(tB, dAB));
                        if (cosMin < 0.988) { // > ~8.8 deg bend
                            pushUniqueParam(0.25);
                            pushUniqueParam(0.50);
                            pushUniqueParam(0.75);
                        } else if (cosMin < 0.9965) { // > ~4.8 deg bend
                            pushUniqueParam(1.0 / 3.0);
                            pushUniqueParam(2.0 / 3.0);
                        } else if (cosMin < 0.9990) { // > ~2.5 deg bend
                            pushUniqueParam(0.50);
                        }
                    }
                }
                std::sort(subParams.begin(), subParams.begin() + static_cast<std::ptrdiff_t>(subCount));
                for (std::size_t m = 0; m < subCount; ++m) {
                    if (drawnScratch_.size() + (laid - j) >= kDrawn) break;
                    const double w = subParams[m];
                    Sample v = a;
                    v.at = hermitePoint(a.at, b.at, tA, tB, w);
                    v.flown = a.flown + (b.flown - a.flown) * w;
                    moveAlong(v, a.flightAltitude + (b.flightAltitude - a.flightAltitude) * w);
                    v.up = a.up + (b.up - a.up) * w;
                    const double upLen = vsg::length(v.up);
                    if (upLen > 1e-6) v.up /= upLen;
                    v.birth = a.birth + (b.birth - a.birth) * w;
                    v.plume.width = a.plume.width + (b.plume.width - a.plume.width) * w;
                    v.plume.depth = a.plume.depth + (b.plume.depth - a.plume.depth) * w;
                    v.smokePrimaryE = a.smokePrimaryE + (b.smokePrimaryE - a.smokePrimaryE) * w;
                    v.smokeSecondaryE = a.smokeSecondaryE + (b.smokeSecondaryE - a.smokeSecondaryE) * w;
                    v.gapBefore = false;
                    drawnScratch_.push_back(v);
                }
            }
        }
        const std::size_t count = drawnScratch_.size();
        if (count < 2) continue;
        // Separate sources by a sequence jump > 2 so adjacent sources never link or share neighbor planes.
        if (outIdx > 0) sequence += 4.0;
        const auto F = [](double v) { return static_cast<float>(v); };
        constexpr double kDeleteTau = 0.25 * kVisibleTau;
        std::size_t chainStart = 0;
        std::size_t chainEnd = 0;
        for (std::size_t j = 0; j < count && outIdx < maxSamples; ++j) {
            const Sample& s = drawnScratch_[j];
            if (j == 0 || s.gapBefore) {
                if (j > 0 && s.gapBefore) sequence += 2.0;
                chainStart = j;
                chainEnd = j;
                while (chainEnd + 1 < count && !drawnScratch_[chainEnd + 1].gapBefore) ++chainEnd;
            }
            const auto at = static_cast<std::uint32_t>(kStride * outIdx);
            Drawn w = drawn(s, air, now);
            // Smooth atmospheric tail dissipation & soft end feathering (GPU packing only; Airflow::drawn stays conserved).
            const double age = std::max(now - s.birth, 0.0);
            double tailFade = 1.0;
            if (s.fire) {
                tailFade = 1.0 - smoothstep(14.0, 22.0, age);
            } else if (s.smoke) {
                const double widthM = std::max(std::sqrt(8.0 * std::max(w.plumeSyy, 1e-4)), 0.15);
                const double tauVis = w.plumeE / widthM;
                tailFade = smoothstep(kDeleteTau, 4.0 * kVisibleTau, tauVis);
            } else if (age > s.vortexTime + kCondense) {
                const double wakeW = std::max(2.0 * w.halfSpacing + 4.0 * w.tube, 0.5);
                const double plumeW = std::max(std::sqrt(8.0 * std::max(w.plumeSyy, 1e-4)), 0.5);
                const double tauVis = (w.primaryE + w.secondaryE) / wakeW + w.plumeE / plumeW;
                tailFade = smoothstep(kDeleteTau, 3.5 * kVisibleTau, tauVis);
            }
            const std::size_t chainLen = chainEnd - chainStart;
            if (chainLen >= 2) {
                const double totalChainM = std::max(drawnScratch_[chainEnd].flown - drawnScratch_[chainStart].flown, 1.0);
                const double oldestAge = std::max(now - drawnScratch_[chainStart].birth, 0.0);
                if (oldestAge > 0.30) {
                    const double distFromOldestM = std::max(0.0, s.flown - drawnScratch_[chainStart].flown);
                    const double featherM = std::clamp(0.20 * totalChainM, 20.0, s.smoke ? 280.0 : 480.0);
                    const double idxSpan = std::min<double>(3.0, std::max<double>(1.0, static_cast<double>(chainLen) * 0.30));
                    const double byDist = smoothstep(0.0, featherM, distFromOldestM);
                    const double byIdx = smoothstep(0.0, idxSpan, static_cast<double>(j - chainStart));
                    tailFade *= std::min(byDist, byIdx);
                }
                // Feather the newest end when a motor has burned out or a contrail stopped forming.
                if (!src.forming && chainEnd == count - 1) {
                    const double distFromNewestM = std::max(0.0, drawnScratch_[chainEnd].flown - s.flown);
                    const double cutFeatherM = std::clamp(0.06 * totalChainM, 4.0, 35.0);
                    const double byDist = smoothstep(0.0, cutFeatherM, distFromNewestM);
                    const double byIdx = smoothstep(0.0, std::min<double>(2.0, static_cast<double>(chainLen) * 0.25),
                                                    static_cast<double>(chainEnd - j));
                    tailFade *= std::min(byDist, byIdx);
                }
            }
            if (tailFade < 0.999) {
                w.plumeE *= tailFade;
                w.primaryE *= tailFade;
                w.secondaryE *= tailFade;
                const double spread = 1.0 + 0.35 * (1.0 - tailFade);
                w.plumeSyy *= spread * spread;
                w.plumeSzz *= spread * spread;
                w.plumeSyz *= spread * spread;
                w.tube *= spread;
            }
            const vsg::dvec3 rel = s.at - eye;
            samples_->set(at, vsg::vec4(F(rel.x), F(rel.y), F(rel.z), F(sequence)));
            samples_->set(at + 1, vsg::vec4(F(w.plumeSyy), F(w.plumeSzz), F(w.plumeSyz), F(w.plumeE)));
            samples_->set(at + 2, vsg::vec4(F(w.halfSpacing), F(w.descent), F(w.crow), F(w.rings)));
            samples_->set(at + 3, vsg::vec4(F(w.tube), F(s.flown), F(w.primaryE), F(w.plumeDrop)));
            samples_->set(at + 4, vsg::vec4(F(w.b0), F(src.phase), F(w.secondaryE), F(w.total())));
            samples_->set(at + 5, vsg::vec4(F(s.up.x), F(s.up.y), F(s.up.z), F(w.albedo)));
            // the flame: its soot's mean temperature, fluctuating by kFlicker (0: none)
            const double flameK = w.flameK > 0.0 ? SunlitBlackbody::meanOfFlicker(w.flameK, kFlicker) : 0.0;
            samples_->set(at + 6, vsg::vec4(F(flameK), F(kFlicker), 0.0f, 0.0f));
            sequence += 1.0;
            ++outIdx;
        }
    }
    // Two trailing sentinel slots ensure contrail.vert's `after = samples[(i + 2) * STRIDE]` read is always valid.
    for (std::size_t s = 0; s < 2; ++s)
        samples_->set(static_cast<std::uint32_t>(kStride * (outIdx + s)), vsg::vec4(0.0f, 0.0f, 0.0f, -1.0f));
    if (outIdx > 0 || prevUsed_ > 0) samples_->dirty();
    prevUsed_ = outIdx;
    ribbonDraw_->instanceCount = outIdx > 1 ? static_cast<std::uint32_t>(outIdx - 1) : 0u;
    ribbonAt_->matrix = vsg::translate(eye);
}

} // namespace fsim::world
