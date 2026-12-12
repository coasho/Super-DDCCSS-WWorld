// Physically grounded takeoff/landing wheel spin-up dynamics, frictional tire smoke / wet spray /
// unpaved dust plumes, pluggable moving-deck contact hook, and graded airframe scrape & hard-landing
// mechanics (Req #2).

#include "simulation/runtime/world/World.h"
#include "simulation/runtime/world/WorldDamageInternal.h"
#include "simulation/mission_systems/damage/Debris.h"
#include "foundation/core/Log.h"
#include "foundation/core/RunwayCatalog.h"
#include "foundation/core/Units.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <set>
#include <string>
#include <string_view>

namespace fsim::session {

using namespace damage_detail;

namespace {

constexpr double kInchToM = 0.0254;
constexpr double kFpsToMs = 0.3048;
constexpr double kTreadSmokeTempK = 470.0;     ///< Rubber pyrolysis / tire smoke onset temperature (K)
constexpr double kTreadMaxTempK = 1150.0;      ///< Physical upper clamp for char/pyrolysis flash layer (K)
constexpr double kBrakeFadeOnsetK = 720.0;     ///< Brake rotor/stator thermal fade onset (~447 C; SAE ARP5381)
constexpr double kBrakeFusePlugK = 1150.0;     ///< Extreme RTO core soak -> rim ~180 C TSO-C135a fuse-plug melt
constexpr double kBrakeMaxTempK = 1450.0;      ///< Physical brake heat-sink upper clamp (K)
constexpr double kStefanBoltzmann = 5.670374419e-8;
constexpr double kMetalAbrasionJm2 = 4.5e6;    ///< Specific wear energy to abrade ~1.5 mm aircraft aluminum skin (J/m^2)
constexpr double kMetalFrictionDry = 0.42;     ///< Aluminum/titanium alloy sliding on asphalt/concrete/steel deck
constexpr double kPlumeEmitIntervalS = 0.035;
constexpr double kScrapeSparkIntervalS = 0.04;

ms::damage::V3 localUpEcef(double latRad, double lonRad) noexcept {
    const double cl = std::cos(latRad);
    return {cl * std::cos(lonRad), cl * std::sin(lonRad), std::sin(latRad)};
}

int sectionSlotOfName(const std::string& name) noexcept {
    if (name == "nose") return 0;
    if (name == "centre") return 1;
    if (name == "left wing") return 2;
    if (name == "right wing") return 3;
    if (name == "tail") return 4;
    return -1;
}

bool solveSym3x3(const double A[9], const ms::damage::V3& b, ms::damage::V3& x) noexcept {
    // Symmetric positive-definite 3x3 Cholesky solve for full inertia tensor (including off-diagonal Ixz).
    const double a00 = A[0], a01 = A[1], a02 = A[2];
    const double a11 = A[4], a12 = A[5];
    const double a22 = A[8];
    if (!(a00 > 1e-6)) return false;
    const double l00 = std::sqrt(a00);
    const double l10 = a01 / l00;
    const double l20 = a02 / l00;
    const double d11 = a11 - l10 * l10;
    if (!(d11 > 1e-6)) return false;
    const double l11 = std::sqrt(d11);
    const double l21 = (a12 - l20 * l10) / l11;
    const double d22 = a22 - l20 * l20 - l21 * l21;
    if (!(d22 > 1e-6)) return false;
    const double l22 = std::sqrt(d22);

    const double y0 = b.x / l00;
    const double y1 = (b.y - l10 * y0) / l11;
    const double y2 = (b.z - l20 * y0 - l21 * y1) / l22;

    const double x2 = y2 / l22;
    const double x1 = (y1 - l21 * x2) / l11;
    const double x0 = (y0 - l10 * x1 - l20 * x2) / l00;
    if (!std::isfinite(x0) || !std::isfinite(x1) || !std::isfinite(x2)) return false;
    x = {x0, x1, x2};
    return true;
}

double effectiveMassAtPoint(double massKg, const double inertiaBody[9], const ms::damage::V3& armBody,
                            const ms::damage::V3& dirBody) noexcept {
    if (!(massKg > 0.0) || !std::isfinite(massKg)) return 1000.0;
    const ms::damage::V3 rxd = ms::damage::cross(armBody, dirBody);
    ms::damage::V3 invIRxd{};
    double rotTerm = 0.0;
    if (solveSym3x3(inertiaBody, rxd, invIRxd)) {
        rotTerm = std::max(0.0, ms::damage::dot(rxd, invIRxd));
    } else {
        const double ixx = std::max(inertiaBody[0], 1.0);
        const double iyy = std::max(inertiaBody[4], 1.0);
        const double izz = std::max(inertiaBody[8], 1.0);
        rotTerm = (rxd.x * rxd.x) / ixx + (rxd.y * rxd.y) / iyy + (rxd.z * rxd.z) / izz;
    }
    const double invM = (1.0 / massKg) + rotTerm;
    return invM > 1e-12 ? (1.0 / invM) : massKg;
}

void buildExtremityProbes(const ms::damage::Airframe* frame, const AirframeScale& scale,
                          std::vector<AirframeExtremityProbe>& out) {
    out.clear();
    if (frame && !frame->panels.empty()) {
        struct Best {
            bool valid = false;
            double score = -1e30;
            int section = -1;
            int panel = -1;
            ms::damage::V3 pt{};
        };
        Best tailVentral, tailAft, leftTip, rightTip, belly, nose;

        const auto consider = [&](const ms::damage::V3& p, int secIdx, int panelIdx, const std::string& secName) {
            const bool isTail = (secName == "tail") || (p.x < -0.22 * scale.lengthM);
            const bool isLeftWing = (secName == "left wing") || (p.y < -0.35 * scale.spanM);
            const bool isRightWing = (secName == "right wing") || (p.y > 0.35 * scale.spanM);
            const bool isCentre = (secName == "centre") || (std::abs(p.x) <= 0.25 * scale.lengthM && std::abs(p.y) <= 0.22 * scale.spanM);
            const bool isNose = (secName == "nose") || (p.x > 0.28 * scale.lengthM);

            if (isTail) {
                const double scoreVentral = p.z - 0.30 * p.x;
                if (scoreVentral > tailVentral.score) {
                    tailVentral = {true, scoreVentral, secIdx, panelIdx, p};
                }
                const double scoreAft = -p.x + 0.45 * p.z;
                if (scoreAft > tailAft.score) {
                    tailAft = {true, scoreAft, secIdx, panelIdx, p};
                }
            }
            if (isLeftWing) {
                const double s = -p.y + 0.15 * p.z;
                if (s > leftTip.score) leftTip = {true, s, secIdx, panelIdx, p};
            }
            if (isRightWing) {
                const double s = p.y + 0.15 * p.z;
                if (s > rightTip.score) rightTip = {true, s, secIdx, panelIdx, p};
            }
            if (isCentre) {
                const double s = p.z - 0.15 * std::abs(p.y);
                if (s > belly.score) belly = {true, s, secIdx, panelIdx, p};
            }
            if (isNose) {
                const double s = p.z + 0.25 * p.x;
                if (s > nose.score) nose = {true, s, secIdx, panelIdx, p};
            }
        };

        for (std::size_t pi = 0; pi < frame->panels.size(); ++pi) {
            const auto& panel = frame->panels[pi];
            const std::string secName = (panel.section >= 0 && static_cast<std::size_t>(panel.section) < frame->sections.size())
                                            ? frame->sections[static_cast<std::size_t>(panel.section)].name
                                            : std::string{};
            if (panel.surface) {
                for (const auto& c : panel.corners) {
                    consider(c, panel.section, static_cast<int>(pi), secName);
                }
            } else {
                // Sample bottom 4 corners of body box (+Z is down).
                // For nose radome/forward-fuselage boxes, sample the tapered lower chin instead of
                // the sharp bottom-front AABB corner so runway scrape sparks never float in empty air
                // ahead of the radome/nose-gear!
                const bool isNosePanel = (secName == "nose") || (panel.centre.x > 0.28 * scale.lengthM);
                const double xFrac = isNosePanel ? 0.55 : 1.0;
                const double zFrac = isNosePanel ? 0.35 : 1.0;
                for (int sx : {-1, 1}) {
                    for (int sy : {-1, 1}) {
                        const ms::damage::V3 c{panel.centre.x + sx * xFrac * panel.half.x,
                                               panel.centre.y + sy * panel.half.y,
                                               panel.centre.z + zFrac * panel.half.z};
                        consider(c, panel.section, static_cast<int>(pi), secName);
                    }
                }
            }
        }

        const auto pushBest = [&](AirframeExtremityKind kind, const Best& b) {
            if (!b.valid) return;
            AirframeExtremityProbe pr;
            pr.kind = kind;
            pr.sectionIndex = b.section;
            pr.panelIndex = b.panel;
            pr.pointFromOriginBodyM[0] = b.pt.x;
            pr.pointFromOriginBodyM[1] = b.pt.y;
            pr.pointFromOriginBodyM[2] = b.pt.z;
            out.push_back(pr);
        };
        pushBest(AirframeExtremityKind::TailBumper, tailVentral);
        if (tailAft.valid && (!tailVentral.valid || ms::damage::length(tailAft.pt - tailVentral.pt) > 0.45)) {
            pushBest(AirframeExtremityKind::TailBumper, tailAft);
        }
        pushBest(AirframeExtremityKind::LeftWingtip, leftTip);
        pushBest(AirframeExtremityKind::RightWingtip, rightTip);
        pushBest(AirframeExtremityKind::Belly, belly);
        pushBest(AirframeExtremityKind::Nose, nose);
        if (!out.empty()) return;
    }

    // Fallback extremity geometry for unsectioned aircraft / rotorcraft.
    const auto addFallback = [&](AirframeExtremityKind kind, double x, double y, double z) {
        AirframeExtremityProbe pr;
        pr.kind = kind;
        pr.pointFromOriginBodyM[0] = x;
        pr.pointFromOriginBodyM[1] = y;
        pr.pointFromOriginBodyM[2] = z;
        out.push_back(pr);
    };
    addFallback(AirframeExtremityKind::TailBumper, -0.46 * scale.lengthM, 0.0, 0.45 * scale.wreckHalfM[2]);
    addFallback(AirframeExtremityKind::LeftWingtip, -0.05 * scale.lengthM, -0.48 * scale.spanM, 0.05 * scale.wreckHalfM[2]);
    addFallback(AirframeExtremityKind::RightWingtip, -0.05 * scale.lengthM, 0.48 * scale.spanM, 0.05 * scale.wreckHalfM[2]);
    addFallback(AirframeExtremityKind::Belly, 0.0, 0.0, scale.wreckHalfM[2]);
    addFallback(AirframeExtremityKind::Nose, 0.45 * scale.lengthM, 0.0, 0.55 * scale.wreckHalfM[2]);
}

// Factual main-gear tire inflation pressure (psi) per aircraft class for NASA TN D-2056 (Horne & Dreher)
// / FAA AC 91-79B dynamic hydroplaning onset V_p = C * sqrt(p_psi) kt (C = 9.0 rolling, 7.7 non-rotating).
double resolveTirePressurePsi(std::string_view aircraftRaw, double massKg, double nLimitPos) noexcept {
    const std::size_t colon = aircraftRaw.rfind(':');
    if (colon != std::string_view::npos) aircraftRaw = aircraftRaw.substr(colon + 1);
    std::string id;
    id.reserve(aircraftRaw.size());
    for (char ch : aircraftRaw) {
        if (std::isalnum(static_cast<unsigned char>(ch))) {
            id.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
        }
    }
    if (id == "fa18c" || id == "ea18g") return 320.0;
    if (id == "f15c" || id == "f16c" || id == "f22a" || id == "f35a" ||
        id == "typhoon" || id == "rafale" || id == "gripen" || id == "mirage2000" ||
        id == "j10a" || id == "j20a") return 310.0;
    if (id == "a10c" || id == "su25" || id == "su27s" || id == "mig29a" || id == "su57") return 155.0;
    if (id == "b52h" || id == "kc135r" || id == "kc46a" || id == "e3g" ||
        id == "e7a" || id == "rc135w" || id == "h6k") return 195.0;
    if (id == "c17a") return 142.0;
    if (id == "c130j" || id == "ec130h") return 105.0;
    if (id == "c172") return 38.0;
    if (id == "skua") return 35.0;
    if (id == "rq4b") return 130.0;
    if (id == "u2s") return 115.0;
    if (id == "uh60") return 140.0;
    if (massKg < 2500.0) return 40.0;
    if (massKg > 30000.0) return 185.0;
    if (nLimitPos >= 6.0) return 260.0;
    return 120.0;
}

} // namespace

const VehicleGroundContactState* World::groundContactState(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    return e ? &e->groundContact : nullptr;
}

void World::stepGroundContacts(double dt) {
    if (!(dt > 0.0) || !std::isfinite(dt)) return;
    const double tAmbSlK = std::clamp(environment_.temperatureSeaLevelK, 220.0, 330.0);
    const double envWetness = std::clamp(environment_.precipitation, 0.0, 1.0);

    for (std::size_t s = 0; s < entries_.size() && s < afterStates_.size() && s < stepStates_.size(); ++s) {
        Entry* e = entries_[s].get();
        if (!e || !e->info.alive || e->info.role != ms::Role::Aircraft || e->destruction.hullRetired) continue;
        const sim::VehicleState& before = stepStates_[s];
        const sim::VehicleState& after = afterStates_[s];
        if (before.crashed || after.crashed || after.diverged) continue;

        // Local field-elevation ambient air temperature via ICAO ISA tropospheric lapse rate (-6.5 K/km).
        const double altTropM = std::clamp(std::isfinite(after.altitudeMslM) ? after.altitudeMslM : 0.0, 0.0, 11000.0);
        const double tAmbK = std::clamp(tAmbSlK - 0.0065 * altTropM, 216.65, 330.0);

        auto& model = pool_->vehicle(s);
        auto& gc = e->groundContact;
        auto& cache = e->groundContactCache;

        // 1. Lazy-bind JSBSim gear bogey handles and extract authored Airframe extremity probes once.
        if (!cache.bound) {
            cache.cgIn[0] = model.property("inertia/cg-x-in");
            cache.cgIn[1] = model.property("inertia/cg-y-in");
            cache.cgIn[2] = model.property("inertia/cg-z-in");
            cache.gearForceLbs[0] = model.property("forces/fbx-gear-lbs");
            cache.gearForceLbs[1] = model.property("forces/fby-gear-lbs");
            cache.gearForceLbs[2] = model.property("forces/fbz-gear-lbs");

            // Enumerate existing gear/unit[u]/... properties without logging unknown-property warnings.
            // Note: JsbsimModel::properties omits "[0]" on index 0 ("unit/WOW"), so capture both forms.
            std::set<int> bogeyUnits;
            for (const auto& [name, value] : model.properties("gear")) {
                (void)value;
                if (name == "unit/WOW") {
                    bogeyUnits.insert(0);
                } else if (name.rfind("unit[", 0) == 0) {
                    const auto close = name.find(']');
                    if (close != std::string::npos && name.compare(close, std::string::npos, "]/WOW") == 0) {
                        try {
                            bogeyUnits.insert(std::stoi(name.substr(5, close - 5)));
                        } catch (...) {
                        }
                    }
                }
            }
            int idx = 0;
            for (int u : bogeyUnits) {
                if (idx >= sim::VehicleState::kMaxWheels) break;
                const std::string base = "gear/unit[" + std::to_string(u) + "]";
                auto& wh = cache.wheels[static_cast<std::size_t>(idx)];
                wh.xIn = model.property(base + "/x-position");
                wh.yIn = model.property(base + "/y-position");
                wh.zIn = model.property(base + "/z-position");
                wh.wow = model.property(base + "/WOW");
                wh.compVelFps = model.property(base + "/compression-velocity-fps");
                wh.muStatic = model.property(base + "/static_friction_coeff");
                wh.muDynamic = model.property(base + "/dynamic_friction_coeff");
                wh.muRolling = model.property(base + "/rolling_friction_coeff");
                wh.baseMuStatic = (wh.muStatic.valid() && std::isfinite(wh.muStatic.get()) && wh.muStatic.get() > 0.0)
                                      ? wh.muStatic.get()
                                      : -1.0;
                wh.baseMuDynamic = (wh.muDynamic.valid() && std::isfinite(wh.muDynamic.get()) && wh.muDynamic.get() > 0.0)
                                       ? wh.muDynamic.get()
                                       : -1.0;
                wh.baseMuRolling = (wh.muRolling.valid() && std::isfinite(wh.muRolling.get()) && wh.muRolling.get() > 0.0)
                                       ? wh.muRolling.get()
                                       : -1.0;
                wh.lastFricScale = 1.0;
                wh.lastRollScale = 1.0;
                ++idx;
            }
            cache.boundWheelCount = idx;

            const auto afIt = airframes_.find(e->info.aircraft);
            const ms::damage::Airframe* frame =
                e->damage ? &e->damage->airframe() : (afIt != airframes_.end() ? afIt->second.get() : nullptr);
            const double massKg = std::isfinite(model.energy().massKg) && model.energy().massKg > 0.1
                                      ? model.energy().massKg
                                      : 8000.0;
            const AirframeScale scale = computeAirframeScale(frame, model, massKg);
            cache.massKgEstimate = massKg;
            cache.sizeScale = scale.sizeScale;
            cache.wreckHalfZ = scale.wreckHalfM[2];

            // Derive physically rated landing-gear sink limits from airframe class / load factor.
            // Carrier-capable naval aircraft are structurally stressed to MIL-A-8863B Table I
            // (24.0 ft/s = 7.32 m/s design limit sink speed; ~11.2 m/s ultimate collapse) so normal
            // 5.0-6.5 m/s arrested traps NEVER falsely burst tires or collapse struts!
            std::string acLower = e->info.aircraft;
            for (char& ch : acLower) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            const bool isCarrierNaval =
                (acLower.find("fa18") != std::string::npos || acLower.find("f18") != std::string::npos ||
                 acLower.find("ea18") != std::string::npos || acLower.find("f14") != std::string::npos ||
                 acLower.find("su33") != std::string::npos || acLower.find("j15") != std::string::npos ||
                 acLower.find("f35c") != std::string::npos || acLower.find("rafalem") != std::string::npos ||
                 acLower.find("e2d") != std::string::npos || acLower.find("c2a") != std::string::npos ||
                 acLower.find("s3b") != std::string::npos);
            const double nLimitPos = (frame && frame->nLimit[1] > 1.0) ? frame->nLimit[1] : 6.0;
            if (isCarrierNaval) {
                cache.gearDesignSinkMs = 7.32;
                cache.gearCollapseSinkMs = 11.2;
            } else if (massKg > 30000.0) {
                cache.gearDesignSinkMs = 3.8;
                cache.gearCollapseSinkMs = 8.8;
            } else if (nLimitPos >= 6.0 || massKg >= 3500.0) {
                cache.gearDesignSinkMs = 4.5;
                cache.gearCollapseSinkMs = 9.5;
            } else {
                cache.gearDesignSinkMs = 3.2;
                cache.gearCollapseSinkMs = 7.8;
            }
            cache.tirePressurePsi = resolveTirePressurePsi(e->info.aircraft, massKg, nLimitPos);
            cache.extremityCrushM = std::clamp(0.28 * scale.wreckHalfM[2], 0.35, 0.75);
            buildExtremityProbes(frame, scale, cache.probes);
            cache.bound = true;
        }

        const int wheelCount = std::clamp(std::max(after.wheelCount, cache.boundWheelCount), 0, sim::VehicleState::kMaxWheels);
        gc.wheelCount = wheelCount;

        // Fast airborne early-out when well above terrain and no deck provider is active.
        bool anyWheelWarmOrSpinning = false;
        for (int i = 0; i < wheelCount; ++i) {
            const auto& w = gc.wheels[static_cast<std::size_t>(i)];
            if (w.inContact || std::abs(w.omegaRadS) > 0.05 ||
                w.treadTempK > tAmbK + 1.0 || w.brakeTempK > tAmbK + 1.0) {
                anyWheelWarmOrSpinning = true;
                break;
            }
        }
        if (!after.onGround && after.altitudeAglM > 45.0 && !deckContactProvider_ && !anyWheelWarmOrSpinning) {
            gc.lastGrade = ms::damage::GroundContactGrade::None;
            gc.scraping = false;
            gc.onDeck = false;
            gc.carrierId = 0;
            gc.faultDragForceBodyN[0] = gc.faultDragForceBodyN[1] = gc.faultDragForceBodyN[2] = 0.0;
            gc.faultDragMomentBodyNm[0] = gc.faultDragMomentBodyNm[1] = gc.faultDragMomentBodyNm[2] = 0.0;
            continue;
        }

        // Capture live mass/inertia and CG geometry.
        double massKg = cache.massKgEstimate;
        double inertiaBody[9] = {massKg * 1.5, 0, 0, 0, massKg * 4.5, 0, 0, 0, massKg * 5.5};
        double pressurePa = 101325.0;
        if (const auto matter = captureMatter(*e, model)) {
            if (std::isfinite(matter->rigid.massKg) && matter->rigid.massKg > 0.05) {
                massKg = matter->rigid.massKg;
                std::copy_n(matter->rigid.inertiaBodyKgM2, 9, inertiaBody);
            }
            if (std::isfinite(matter->pressurePa) && matter->pressurePa > 100.0) {
                pressurePa = matter->pressurePa;
            }
        } else {
            const double aboard = model.energy().massKg;
            if (std::isfinite(aboard) && aboard > 0.05) massKg = aboard;
        }

        double cgBodyArr[3] = {0.0, 0.0, 0.0};
        model.cgFromOriginBodyM(cgBodyArr);
        const ms::damage::V3 cgBody = v3(cgBodyArr);
        const double cgXIn = cache.cgIn[0].valid() ? cache.cgIn[0].get() : 0.0;
        const double cgYIn = cache.cgIn[1].valid() ? cache.cgIn[1].get() : 0.0;
        const double cgZIn = cache.cgIn[2].valid() ? cache.cgIn[2].get() : 0.0;

        // Query moving deck provider at aircraft CG first.
        DeckContactSample cgDeck{};
        const bool cgOnDeck = deckContactProvider_ &&
                              deckContactProvider_->sampleDeckContact(after.positionEcef, simTime_, cgDeck) &&
                              cgDeck.onDeck;

        // Classify contact surface kind (Deck -> explicit GroundSurface override -> ImpactSurface override -> terrain auto).
        const ms::damage::V3 terrainUp = localUpEcef(after.latitudeRad, after.longitudeRad);
        const ms::damage::V3 terrainN = terrainNormalAt(after.latitudeRad, after.longitudeRad);
        ContactSurfaceKind surfaceKind = ContactSurfaceKind::PavedRunway;
        if (cgOnDeck) {
            surfaceKind = ContactSurfaceKind::CarrierDeck;
        } else if (groundSurfaceOverride_) {
            surfaceKind = *groundSurfaceOverride_;
        } else if (impactSurfaceOverride_) {
            switch (*impactSurfaceOverride_) {
            case ms::damage::SurfaceKind::Water: surfaceKind = ContactSurfaceKind::Water; break;
            case ms::damage::SurfaceKind::Rock: surfaceKind = ContactSurfaceKind::Rock; break;
            case ms::damage::SurfaceKind::Soil: surfaceKind = ContactSurfaceKind::UnpavedSoil; break;
            }
        } else {
            // Check authoritative RunwayCatalog before coarse DEM slope so paved airport runways
            // (e.g. coastal KSFO 28R) are never misclassified as dirt/soil by Terrarium tile quantization.
            core::RunwayFlattenSample rwySample{};
            const bool onCatalogRunway =
                core::RunwayCatalog::global().evaluate(after.latitudeRad, after.longitudeRad, rwySample) &&
                rwySample.primary != nullptr && rwySample.recessWeight > 0.10;
            if (onCatalogRunway) {
                surfaceKind = rwySample.primary->paved ? ContactSurfaceKind::PavedRunway
                                                       : ContactSurfaceKind::UnpavedSoil;
            } else {
                const auto surf = detectImpactSurface(after, &terrainN);
                if (surf == ms::damage::SurfaceKind::Water) {
                    surfaceKind = ContactSurfaceKind::Water;
                } else if (surf == ms::damage::SurfaceKind::Rock) {
                    surfaceKind = ContactSurfaceKind::Rock;
                } else if (terrain_) {
                    const double cosSlope = std::clamp(ms::damage::dot(terrainN, terrainUp), 0.0, 1.0);
                    surfaceKind = (cosSlope < 0.996) ? ContactSurfaceKind::UnpavedSoil : ContactSurfaceKind::PavedRunway;
                } else {
                    surfaceKind = ContactSurfaceKind::PavedRunway;
                }
            }
        }
        gc.surface = surfaceKind;
        gc.onDeck = cgOnDeck;
        gc.carrierId = cgOnDeck ? cgDeck.carrierId : 0u;

        // Total JSBSim gear reaction normal load (upward is -Z in body coords).
        const double fbzGearN = cache.gearForceLbs[2].valid() ? (-cache.gearForceLbs[2].get() * kLbfToN) : 0.0;
        const double totalGearNormalN = std::max(0.0, std::isfinite(fbzGearN) ? fbzGearN : 0.0);

        // Compute per-wheel positions and compression weights so totalGearNormalN distributes physically across wheels.
        std::array<ms::damage::V3, sim::VehicleState::kMaxWheels> wheelArmBody{};
        std::array<ms::damage::V3, sim::VehicleState::kMaxWheels> wheelPosEcef{};
        std::array<DeckContactSample, sim::VehicleState::kMaxWheels> wheelDeck{};
        std::array<bool, sim::VehicleState::kMaxWheels> wheelOnDeck{};
        std::array<double, sim::VehicleState::kMaxWheels> wheelCompM{};
        std::array<double, sim::VehicleState::kMaxWheels> wheelDeckPenM{};
        double totalCompM = 0.0;
        int mainWheelCount = 0;

        for (int i = 0; i < wheelCount; ++i) {
            const auto& wh = cache.wheels[static_cast<std::size_t>(i)];
            if (wh.xIn.valid() && wh.yIn.valid() && wh.zIn.valid()) {
                // JSBSim structural (x aft, y right, z up) inches -> body (x fwd, y right, z down) metres from CG.
                wheelArmBody[static_cast<std::size_t>(i)] = {
                    -(wh.xIn.get() - cgXIn) * kInchToM,
                    (wh.yIn.get() - cgYIn) * kInchToM,
                    -(wh.zIn.get() - cgZIn) * kInchToM,
                };
            } else {
                // Reasonable tricycle gear fallback relative to CG.
                const double xOff = (i == 0) ? (0.30 * cache.sizeScale * 8.8) : (-0.06 * cache.sizeScale * 8.8);
                const double yOff = (i == 0) ? 0.0 : ((i % 2 == 1 ? -1.0 : 1.0) * 0.16 * cache.sizeScale * 8.8);
                wheelArmBody[static_cast<std::size_t>(i)] = {xOff, yOff, cache.wreckHalfZ + 0.55};
            }
            if (std::abs(wheelArmBody[static_cast<std::size_t>(i)].y) > 0.25 || wheelArmBody[static_cast<std::size_t>(i)].x <= 0.5) {
                ++mainWheelCount;
            }

            wheelPosEcef[static_cast<std::size_t>(i)] =
                v3(after.positionEcef) + rotate(after, wheelArmBody[static_cast<std::size_t>(i)]);
            double compM = (i < after.wheelCount && std::isfinite(after.wheelCompressionM[i]))
                               ? std::max(0.0, after.wheelCompressionM[i])
                               : 0.0;
            if (compM <= 0.0 && wh.wow.valid() && wh.wow.get() > 0.5) {
                compM = 0.02;
            }
            wheelCompM[static_cast<std::size_t>(i)] = compM;
            totalCompM += compM;

            if (deckContactProvider_) {
                double wp[3] = {wheelPosEcef[static_cast<std::size_t>(i)].x,
                                wheelPosEcef[static_cast<std::size_t>(i)].y,
                                wheelPosEcef[static_cast<std::size_t>(i)].z};
                DeckContactSample ds{};
                if (deckContactProvider_->sampleDeckContact(wp, simTime_, ds) && ds.onDeck) {
                    wheelOnDeck[static_cast<std::size_t>(i)] = true;
                    wheelDeck[static_cast<std::size_t>(i)] = ds;
                    if (ds.signedClearanceM < 0.02) {
                        wheelDeckPenM[static_cast<std::size_t>(i)] = std::max(0.0, 0.02 - ds.signedClearanceM);
                    }
                }
            }
        }
        mainWheelCount = std::max(mainWheelCount, 1);

        // 2. Integrate per-wheel rotational dynamics I_w * omega_dot = R * F_fric - tau_brake
        //    and sacrificial rubber contact-patch flash temperature.
        const ms::damage::V3 cgVelEcef = rotate(after, v3(after.velocityBodyMs));
        const ms::damage::V3 omegaBody = v3(after.angularRateBodyRadS);
        const double baseTireRadiusM = std::clamp(0.20 * std::pow(std::max(massKg, 200.0) / 1200.0, 0.22), 0.16, 0.72);
        const double baseWheelMassKg = std::clamp(0.0085 * massKg / static_cast<double>(std::max(wheelCount, 2)), 4.5, 160.0);

        bool anyWheelContact = false;
        bool anyWheelOnDeck = cgOnDeck;
        double maxWheelSinkMs = 0.0;
        double maxWheelTangentMs = 0.0;
        int heaviestWheelIdx = -1;
        double heaviestWheelLoadN = 0.0;

        ms::damage::V3 faultForceBody{};
        ms::damage::V3 faultMomentBody{};
        double maxBrakeTempK = tAmbK;

        // FAA TSO-C135a / SAE ARP5381 brake rotor/stator heat-sink thermal capacity per main wheel:
        // carbon-carbon composite (mean operating cp ~ 1150 J/(kg*K) across 300-1100 K; Debye lattice rise)
        // on jet/transport airframes >= 3500 kg, alloy steel (cp ~ 560 J/(kg*K)) on light GA aircraft.
        const double brakeSinkMassKg = std::clamp((0.0035 * massKg) / static_cast<double>(mainWheelCount), 3.5, 110.0);
        const double brakeCpJKgK = (massKg >= 3500.0) ? 1150.0 : 560.0;
        const double cBrakeJK = std::max(1500.0, brakeSinkMassKg * brakeCpJKgK);
        const double brakeRadAreaM2 = std::clamp(0.18 * std::pow(brakeSinkMassKg / 12.0, 2.0 / 3.0), 0.08, 0.75);
        auto computeBrakeFade = [](double tempK) noexcept -> double {
            if (tempK <= kBrakeFadeOnsetK) return 1.0;
            const double u = std::clamp((tempK - kBrakeFadeOnsetK) / (1250.0 - kBrakeFadeOnsetK), 0.0, 1.0);
            return std::clamp(1.0 - 0.58 * u * u, 0.42, 1.0);
        };

        for (int i = 0; i < wheelCount; ++i) {
            auto& w = gc.wheels[static_cast<std::size_t>(i)];
            auto& wh = cache.wheels[static_cast<std::size_t>(i)];
            const ms::damage::V3& armBody = wheelArmBody[static_cast<std::size_t>(i)];
            const bool isNose = (armBody.x > 0.4 && std::abs(armBody.y) < 0.35);

            // Wheel-hub velocity in ECEF: v_cg + R * (omega_body x arm_body).
            const ms::damage::V3 wheelVelEcef = cgVelEcef + rotate(after, ms::damage::cross(omegaBody, armBody));
            const bool onDeckW = wheelOnDeck[static_cast<std::size_t>(i)];
            const ms::damage::V3 surfN =
                onDeckW && ms::damage::length(v3(wheelDeck[static_cast<std::size_t>(i)].deckNormalEcef)) > 0.5
                    ? ms::damage::normalized(v3(wheelDeck[static_cast<std::size_t>(i)].deckNormalEcef))
                    : terrainN;
            const ms::damage::V3 surfVelEcef = onDeckW ? v3(wheelDeck[static_cast<std::size_t>(i)].deckVelocityEcef)
                                                       : ms::damage::V3{};
            const ms::damage::V3 vRelEcef = wheelVelEcef - surfVelEcef;
            const double vSink = std::max(0.0, -ms::damage::dot(vRelEcef, surfN));
            const ms::damage::V3 vTangEcef = vRelEcef - surfN * ms::damage::dot(vRelEcef, surfN);

            // Project relative tangential velocity onto wheel rolling (steered forward) and lateral axes.
            const double steerRad = (i < after.wheelCount && std::isfinite(after.wheelSteerRad[i])) ? after.wheelSteerRad[i] : 0.0;
            const ms::damage::V3 fwdBody{std::cos(steerRad), std::sin(steerRad), 0.0};
            ms::damage::V3 eLong = rotate(after, fwdBody);
            eLong = eLong - surfN * ms::damage::dot(eLong, surfN);
            if (ms::damage::length(eLong) > 1e-6) {
                eLong = ms::damage::normalized(eLong);
            } else {
                eLong = ms::damage::length(vTangEcef) > 1e-6 ? ms::damage::normalized(vTangEcef) : ms::damage::V3{1.0, 0.0, 0.0};
            }
            const ms::damage::V3 eLat = ms::damage::normalized(ms::damage::cross(surfN, eLong));
            const double vLong = ms::damage::dot(vRelEcef, eLong);
            const double vLat = ms::damage::dot(vRelEcef, eLat);
            const double vGround = std::hypot(vLong, vLat);

            // Normal force on this wheel from JSBSim gear load and/or moving deck penetration.
            double fnN = 0.0;
            const double compM = wheelCompM[static_cast<std::size_t>(i)];
            if (compM > 0.0) {
                if (totalGearNormalN > 50.0 && totalCompM > 1e-6) {
                    fnN = totalGearNormalN * (compM / totalCompM);
                } else {
                    // Fallback proportional strut spring estimate when JSBSim gear force property is unavailable.
                    const double kStrut = (massKg * kG) / (0.28 * static_cast<double>(std::max(wheelCount, 2)));
                    fnN = std::min(kStrut * compM, 1.8 * massKg * kG);
                }
            }
            if (onDeckW && wheelDeckPenM[static_cast<std::size_t>(i)] > 0.0 && after.gearPosition >= 0.5) {
                const double kDeckStrut = (massKg * kG) / (0.22 * static_cast<double>(std::max(wheelCount, 2)));
                const double cDeckStrut = 0.35 * std::sqrt(kDeckStrut * (massKg / static_cast<double>(std::max(wheelCount, 2))));
                const double deckFn =
                    std::clamp(kDeckStrut * wheelDeckPenM[static_cast<std::size_t>(i)] + cDeckStrut * vSink, 0.0, 2.2 * massKg * kG);
                fnN = std::max(fnN, deckFn);
            }

            const bool inContact = (fnN > 50.0) && (after.gearPosition >= 0.5);
            if (!w.initialized) {
                w.radiusM = isNose ? (0.78 * baseTireRadiusM) : baseTireRadiusM;
                const double wheelMass = isNose ? (0.60 * baseWheelMassKg) : baseWheelMassKg;
                w.inertiaKgM2 = std::max(0.20, 0.65 * wheelMass * w.radiusM * w.radiusM);
                // Wheels spawned already rolling on ground start spun up; airborne wheels start stationary (0 rad/s).
                w.omegaRadS = inContact ? (vLong / w.radiusM) : 0.0;
                w.rimSpeedMs = w.omegaRadS * w.radiusM;
                w.treadTempK = tAmbK;
                w.peakTreadTempK = tAmbK;
                w.brakeTempK = tAmbK;
                w.peakBrakeTempK = tAmbK;
                w.brakeFadeFactor = 1.0;
                w.initialized = true;
            }

            w.inContact = inContact;
            w.normalForceN = inContact ? fnN : 0.0;
            w.groundSpeedLongMs = vLong;
            w.groundSpeedLatMs = vLat;

            if (!inContact) {
                // Restore dry baseline tire friction coefficients in JSBSim upon liftoff
                if (wh.lastFricScale != 1.0) {
                    if (wh.muStatic.valid() && wh.baseMuStatic > 0.0) wh.muStatic.set(wh.baseMuStatic);
                    if (wh.muDynamic.valid() && wh.baseMuDynamic > 0.0) wh.muDynamic.set(wh.baseMuDynamic);
                    wh.lastFricScale = 1.0;
                }
                if (wh.lastRollScale != 1.0) {
                    if (wh.muRolling.valid() && wh.baseMuRolling > 0.0) wh.muRolling.set(wh.baseMuRolling);
                    wh.lastRollScale = 1.0;
                }
                const double spinDownTau = (after.gearPosition < 0.95) ? 0.55 : 3.5;
                w.omegaRadS *= std::exp(-dt / spinDownTau);
                if (std::abs(w.omegaRadS) < 1e-3) w.omegaRadS = 0.0;
                w.rimSpeedMs = w.omegaRadS * w.radiusM;
                w.slipSpeedMs = 0.0;
                w.frictionForceN = 0.0;
                w.slipPowerW = 0.0;
                const double coolRate = 2.4 + 0.05 * std::max(after.airspeedTrueMs, 0.0);
                w.treadTempK += (tAmbK - w.treadTempK) * (1.0 - std::exp(-dt * coolRate));
                if (w.brakeTempK > tAmbK) {
                    const double airSpd = std::max(after.airspeedTrueMs, 0.0);
                    const double gearExposed = (after.gearPosition >= 0.5) ? 1.0 : 0.25;
                    const double hConv = (12.0 + 38.0 * std::pow(airSpd / 80.0, 0.8)) * gearExposed;
                    const double tM = std::max(w.brakeTempK, tAmbK);
                    const double hRad = 0.78 * kStefanBoltzmann * (tM * tM + tAmbK * tAmbK) * (tM + tAmbK);
                    const double bCoolRate = ((hConv + hRad) * brakeRadAreaM2) / cBrakeJK;
                    w.brakeTempK = tAmbK + (w.brakeTempK - tAmbK) * std::exp(-dt * bCoolRate);
                } else {
                    w.brakeTempK = tAmbK;
                }
                w.brakeFadeFactor = computeBrakeFade(w.brakeTempK);
                maxBrakeTempK = std::max(maxBrakeTempK, w.brakeTempK);
                w.plumeCooldownS = std::min(w.plumeCooldownS + dt, kPlumeEmitIntervalS);
                continue;
            }

            anyWheelContact = true;
            if (onDeckW) anyWheelOnDeck = true;
            double compVelMs = (wh.compVelFps.valid() && std::isfinite(wh.compVelFps.get()))
                                   ? std::max(0.0, wh.compVelFps.get() * kFpsToMs)
                                   : 0.0;
            maxWheelSinkMs = std::max({maxWheelSinkMs, vSink, compVelMs});
            maxWheelTangentMs = std::max(maxWheelTangentMs, vGround);
            if (fnN > heaviestWheelLoadN) {
                heaviestWheelLoadN = fnN;
                heaviestWheelIdx = i;
            }

            const ContactSurfaceKind surfW = onDeckW ? ContactSurfaceKind::CarrierDeck : surfaceKind;
            const double deckFricScale = onDeckW ? std::clamp(wheelDeck[static_cast<std::size_t>(i)].frictionScale, 0.2, 2.0) : 1.0;
            const double wetnessW = std::clamp(std::max(envWetness, (onDeckW && wheelDeck[static_cast<std::size_t>(i)].wet) ? 0.65 : 0.0), 0.0, 1.0);
            // Non-rolling contacts (helicopter skids / multirotor legs have dry rolling_friction > 0.15)
            const bool hasRubberTire = !(wh.baseMuRolling > 0.15);

            const double baseMu0 = (wh.baseMuStatic > 0.1) ? std::clamp(wh.baseMuStatic, 0.25, 1.15) : 0.78;
            double surfaceFricScale = 1.0;
            double rollScale = 1.0;
            double wetFactor = 1.0;
            if (surfW == ContactSurfaceKind::CarrierDeck) {
                // CarrierFleet frictionScale already incorporates wet vs dry deck when wheelDeck[i].wet is set;
                // apply envWetness degradation only when the deck sample itself did not already report wet.
                surfaceFricScale = deckFricScale;
                if (!(onDeckW && wheelDeck[static_cast<std::size_t>(i)].wet) && envWetness > 0.0) {
                    wetFactor = 1.0 - 0.42 * envWetness;
                }
            } else {
                if (surfW == ContactSurfaceKind::UnpavedSoil) {
                    surfaceFricScale = 0.65;
                    rollScale = 2.4;
                } else if (surfW == ContactSurfaceKind::Rock) {
                    surfaceFricScale = 0.72;
                    rollScale = 1.6;
                } else if (surfW == ContactSurfaceKind::Water) {
                    surfaceFricScale = 0.25;
                    rollScale = 3.0;
                }
                if (wetnessW > 0.0) {
                    wetFactor = 1.0 - 0.42 * wetnessW;
                    // NASA TN D-2056 (Horne & Dreher 1963) / FAA AC 91-79B / ESDU 71026:
                    // Tire-pressure & spin-state dynamic hydroplaning speed:
                    //   Rolling tire:          V_p = 9.0 * sqrt(p_psi) kt
                    //   Non-rotating / locked: V_p = 7.7 * sqrt(p_psi) kt
                    // Partial hydrodynamic wedge onset from 0.65*V_p to full hydroplaning at 1.10*V_p.
                    constexpr double kKtToMs = 0.5144444444444445;
                    const double spinFrac =
                        (vGround > 1.0) ? std::clamp(std::abs(w.omegaRadS * w.radiusM) / vGround, 0.0, 1.0) : 1.0;
                    const double horneCoeffKt = 7.7 + 1.3 * spinFrac;
                    const double vHydroMs = horneCoeffKt * std::sqrt(std::max(cache.tirePressurePsi, 15.0)) * kKtToMs;
                    const double vOnsetMs = 0.65 * vHydroMs;
                    if (wetnessW > 0.25 && vGround > vOnsetMs) {
                        const double hydroSpeed01 =
                            std::clamp((vGround - vOnsetMs) / std::max(0.45 * vHydroMs, 5.0), 0.0, 1.0);
                        const double hydroDepth01 = std::clamp((wetnessW - 0.25) / 0.75, 0.0, 1.0);
                        wetFactor *= (1.0 - 0.55 * hydroDepth01 * hydroSpeed01 * hydroSpeed01);
                    }
                }
            }
            const double fricScale = std::clamp(surfaceFricScale * wetFactor, 0.16, 1.35);
            const double mu0 = (surfW == ContactSurfaceKind::CarrierDeck)
                                   ? (std::max(baseMu0, 0.84) * fricScale)
                                   : (baseMu0 * fricScale);

            // Brake command routed to this wheel (left main, right main, or symmetric centerline main).
            double brakeCmd = 0.0;
            if (!isNose) {
                if (armBody.y < -0.25) brakeCmd = std::clamp(e->inputs.brakeLeft, 0.0, 1.0);
                else if (armBody.y > 0.25) brakeCmd = std::clamp(e->inputs.brakeRight, 0.0, 1.0);
                else brakeCmd = 0.5 * (std::clamp(e->inputs.brakeLeft, 0.0, 1.0) + std::clamp(e->inputs.brakeRight, 0.0, 1.0));
            }
            w.brakeFadeFactor = computeBrakeFade(w.brakeTempK);

            // Feed live wet-runway / hydroplaning / unpaved-soil traction, burst-tire / collapsed-strut grip
            // loss, AND active high-temperature brake fade back into JSBSim FGLGear (exact 0-ULP no-op on
            // intact cool tires on dry pavement).
            if (hasRubberTire) {
                const double faultGripScale = w.strutCollapsed ? 0.30 : (w.tireBurst ? 0.45 : 1.0);
                const double brakeFadeGrip = (brakeCmd > 0.10) ? w.brakeFadeFactor : 1.0;
                const double gearFricScale = std::clamp(fricScale * faultGripScale * brakeFadeGrip, 0.12, 1.35);
                if (std::abs(gearFricScale - wh.lastFricScale) > 1e-4) {
                    if (wh.muStatic.valid() && wh.baseMuStatic > 0.0) wh.muStatic.set(wh.baseMuStatic * gearFricScale);
                    if (wh.muDynamic.valid() && wh.baseMuDynamic > 0.0) wh.muDynamic.set(wh.baseMuDynamic * gearFricScale);
                    wh.lastFricScale = gearFricScale;
                }
                if (std::abs(rollScale - wh.lastRollScale) > 1e-4) {
                    if (wh.muRolling.valid() && wh.baseMuRolling > 0.0) wh.muRolling.set(wh.baseMuRolling * rollScale);
                    wh.lastRollScale = rollScale;
                }
            }
            const double refStaticLoadN = (0.42 * massKg * kG) / static_cast<double>(mainWheelCount);
            // Authentic hydro-mechanical / digital anti-skid modulation: intact tires under normal-to-heavy
            // rollout braking (brakeCmd < 0.96) modulate torque just below lockup (~0.82*mu0*Fn) so wheels keep
            // rolling without continuous locked-tire skidding; full pedal override (>= 0.96) or burst/collapsed
            // gear bypasses anti-skid and produces sustained locked-wheel rubber skid smoke.
            const bool bypassAntiSkid = w.tireBurst || w.strutCollapsed || (brakeCmd >= 0.96);
            const double brakeTorqueMaxNm =
                (w.tireBurst || w.strutCollapsed)
                    ? (w.radiusM * std::max(fnN, refStaticLoadN) * 1.4)
                    : (bypassAntiSkid
                           ? (brakeCmd * w.brakeFadeFactor * w.radiusM * 1.15 * mu0 * std::max(fnN, refStaticLoadN))
                           : (brakeCmd * w.brakeFadeFactor * w.radiusM * 0.82 * mu0 * fnN));

            // Sub-step wheel spin ODE, sacrificial rubber contact-patch flash temperature, and brake rotor heat sink.
            constexpr int kSub = 8;
            const double h = dt / static_cast<double>(kSub);
            const double cPatchJK = std::clamp(550.0 * w.radiusM * w.radiusM, 24.0, 220.0);
            const double heatPartition = 0.34 * (1.0 - 0.82 * wetnessW);
            const double coolRate = 1.9 + 0.055 * vGround + 6.5 * wetnessW;
            const double brakeConvWPerK = (12.0 + 38.0 * std::pow(vGround / 80.0, 0.8) + 28.0 * wetnessW) * brakeRadAreaM2;

            double avgSlipSpeed = 0.0;
            double avgFricForce = 0.0;
            double avgSlipPower = 0.0;
            for (int stepIdx = 0; stepIdx < kSub; ++stepIdx) {
                const double vLongSlip = vLong - w.omegaRadS * w.radiusM;
                const double vSlip = std::hypot(vLongSlip, vLat);
                // High-speed tire kinetic friction decay (NASA TN D-6835 rubber interfacial softening).
                const double muEff = mu0 * std::tanh(vSlip / 1.2) / (1.0 + 0.014 * vSlip);
                const double fFric = muEff * fnN;
                const double fLong = (vSlip > 1e-6) ? (fFric * (vLongSlip / vSlip)) : 0.0;
                const double driveTorque = w.radiusM * fLong;

                double netTorque = driveTorque;
                double brakePowerW = 0.0;
                if (brakeTorqueMaxNm > 0.0) {
                    if (std::abs(w.omegaRadS) < 0.08 && std::abs(driveTorque) <= brakeTorqueMaxNm) {
                        w.omegaRadS = 0.0;
                        netTorque = 0.0;
                    } else {
                        const double dir = (std::abs(w.omegaRadS) >= 0.08) ? (w.omegaRadS > 0.0 ? 1.0 : -1.0)
                                                                          : (driveTorque >= 0.0 ? 1.0 : -1.0);
                        const double maxStopTorque =
                            std::abs(w.omegaRadS) * w.inertiaKgM2 / std::max(h, 1e-6) + std::abs(driveTorque);
                        double appliedBrake = std::min(brakeTorqueMaxNm, maxStopTorque);
                        // Active anti-skid releases brake pressure whenever wheel speed approaches slip threshold (~12% slip)
                        // so normal heavy rollout braking decelerates cleanly without locking up tires in crosswinds.
                        if (!bypassAntiSkid && vLong > 4.0) {
                            const double antiSkidFloorOmega = 0.88 * (vLong / w.radiusM);
                            if (w.omegaRadS <= antiSkidFloorOmega) {
                                appliedBrake = 0.0;
                            }
                        }
                        if (!isNose && !w.tireBurst && !w.strutCollapsed && appliedBrake > 0.0) {
                            brakePowerW = appliedBrake * std::abs(w.omegaRadS);
                        }
                        netTorque = driveTorque - dir * appliedBrake;
                    }
                }

                const double nextOmega = w.omegaRadS + (netTorque / w.inertiaKgM2) * h;
                // Prevent pure spin-up torque from overshooting free-rolling omega = vLong / R within substep h.
                const double targetOmega = vLong / w.radiusM;
                if (brakeTorqueMaxNm <= 1e-6 &&
                    ((w.omegaRadS - targetOmega) * (nextOmega - targetOmega) < 0.0)) {
                    w.omegaRadS = targetOmega;
                } else if (!bypassAntiSkid && vLong > 4.0 && w.omegaRadS >= 0.88 * targetOmega && nextOmega < 0.88 * targetOmega) {
                    w.omegaRadS = 0.88 * targetOmega;
                } else if (brakeTorqueMaxNm > 0.0 && w.omegaRadS * nextOmega < 0.0) {
                    w.omegaRadS = 0.0;
                } else {
                    w.omegaRadS = nextOmega;
                }

                const double pSlip = fFric * vSlip;
                gc.totalSlipEnergyJ += pSlip * h;
                const double dT = ((heatPartition * pSlip) / cPatchJK - coolRate * (w.treadTempK - tAmbK)) * h;
                w.treadTempK = std::clamp(w.treadTempK + dT, tAmbK, kTreadMaxTempK);

                if (!isNose) {
                    w.brakeEnergyJ += brakePowerW * h;
                    gc.totalBrakeEnergyJ += brakePowerW * h;
                    const double tM = std::max(w.brakeTempK, tAmbK);
                    const double pRadW = 0.78 * kStefanBoltzmann * brakeRadAreaM2 *
                                         (tM * tM + tAmbK * tAmbK) * (tM + tAmbK) * (w.brakeTempK - tAmbK);
                    const double pCoolW = brakeConvWPerK * (w.brakeTempK - tAmbK) + pRadW;
                    w.brakeTempK = std::clamp(w.brakeTempK + ((brakePowerW - pCoolW) / cBrakeJK) * h, tAmbK, kBrakeMaxTempK);
                }

                avgSlipSpeed += vSlip;
                avgFricForce += fFric;
                avgSlipPower += pSlip;
            }
            w.rimSpeedMs = w.omegaRadS * w.radiusM;
            w.slipSpeedMs = avgSlipSpeed / static_cast<double>(kSub);
            w.frictionForceN = avgFricForce / static_cast<double>(kSub);
            w.slipPowerW = avgSlipPower / static_cast<double>(kSub);
            w.peakSlipPowerW = std::max(w.peakSlipPowerW, w.slipPowerW);
            w.peakTreadTempK = std::max(w.peakTreadTempK, w.treadTempK);
            w.peakBrakeTempK = std::max(w.peakBrakeTempK, w.brakeTempK);
            w.brakeFadeFactor = computeBrakeFade(w.brakeTempK);
            maxBrakeTempK = std::max(maxBrakeTempK, w.brakeTempK);

            // FAA TSO-C135a wheel thermal fuse-plug protection: extreme RTO brake heat soak melts rim
            // fusible alloy plugs to safely deflate the tire before explosive casing rupture.
            if (hasRubberTire && !isNose && !w.tireBurst && !w.fusePlugMelted && w.brakeTempK >= kBrakeFusePlugK) {
                w.fusePlugMelted = true;
                w.tireBurst = true;
                gc.anyTireBurst = true;
                LOG_INFO("session") << e->info.name << ": wheel " << i
                                    << " thermal fuse plug melted (brake heat sink " << w.brakeTempK << " K)";
            }

            // Emit physically grounded tire plumes (dry rubber smoke, wet water spray, or unpaved dust).
            // Non-rolling contacts (helicopter skids / multirotor legs have dry rolling_friction > 0.15) never emit tire rubber smoke.
            w.plumeCooldownS += dt;
            if (w.plumeCooldownS >= kPlumeEmitIntervalS) {
                bool emitPlume = false;
                ipc::TirePlumeKindV1 plumeKind = ipc::TirePlumeKindV1::DryRubberSmoke;
                double plumeMag = 0.0;
                double plumeParam = 0.0;

                if ((wetnessW > 0.05 || surfW == ContactSurfaceKind::Water) && fnN > 400.0 && vGround > 12.0) {
                    emitPlume = true;
                    plumeKind = ipc::TirePlumeKindV1::WetWaterSpray;
                    plumeMag = std::pow(fnN, 0.35) * vGround * vGround * std::max(wetnessW, 0.4) * 12.0;
                    plumeParam = std::max(wetnessW, 0.4);
                } else if ((surfW == ContactSurfaceKind::UnpavedSoil || surfW == ContactSurfaceKind::Rock) &&
                           fnN > 400.0 && vGround > 8.0) {
                    emitPlume = true;
                    plumeKind = ipc::TirePlumeKindV1::UnpavedDust;
                    plumeMag = std::max(w.slipPowerW, 0.14 * fnN * vGround);
                    plumeParam = vGround;
                } else if (hasRubberTire && !w.tireBurst && w.treadTempK >= kTreadSmokeTempK &&
                           w.slipSpeedMs >= 8.5 && w.slipPowerW >= 40000.0) {
                    // Real aviation spin-up physics: visible rubber pyrolysis smoke emits ONLY during intense
                    // touchdown spin-up (~0.25-0.55 s transient as stationary tire matches runway speed), severe
                    // crab scrub, or locked-wheel emergency braking — ceasing immediately once anti-skid rolling begins.
                    emitPlume = true;
                    plumeKind = ipc::TirePlumeKindV1::DryRubberSmoke;
                    plumeMag = w.slipPowerW;
                    plumeParam = w.treadTempK;
                }

                if (emitPlume) {
                    w.plumeCooldownS = 0.0;
                    ipc::CombatVfxEventWireV1 ev{};
                    ev.positionEcef[0] = wheelPosEcef[static_cast<std::size_t>(i)].x;
                    ev.positionEcef[1] = wheelPosEcef[static_cast<std::size_t>(i)].y;
                    ev.positionEcef[2] = wheelPosEcef[static_cast<std::size_t>(i)].z;
                    // Pass true ground-relative tangential velocity so GpuParticles sweeps plumes strictly aft behind the tire.
                    ev.velocityEcef[0] = surfVelEcef.x + vTangEcef.x;
                    ev.velocityEcef[1] = surfVelEcef.y + vTangEcef.y;
                    ev.velocityEcef[2] = surfVelEcef.z + vTangEcef.z;
                    ev.dirEcef[0] = static_cast<float>(surfN.x);
                    ev.dirEcef[1] = static_cast<float>(surfN.y);
                    ev.dirEcef[2] = static_cast<float>(surfN.z);
                    ev.magnitude = static_cast<float>(std::max(plumeMag, 0.0));
                    ev.param = static_cast<float>(std::max(plumeParam, 0.0));
                    ev.sourceVehicleId = e->info.id;
                    ev.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::TireFrictionPlume);
                    ev.flags = static_cast<std::uint8_t>(plumeKind);
                    pushCombatVfxEvent(ev);

                    gc.lastPlumeKind = plumeKind;
                    if (plumeKind == ipc::TirePlumeKindV1::DryRubberSmoke) ++gc.drySmokeEvents;
                    else if (plumeKind == ipc::TirePlumeKindV1::WetWaterSpray) ++gc.wetSprayEvents;
                    else ++gc.dustPlumeEvents;
                }
            }

            // Burst tire / collapsed strut persistent asymmetric drag & metallic wheel-rim sparks.
            if (w.tireBurst || w.strutCollapsed) {
                const double dragMu = w.strutCollapsed ? 0.52 : 0.28;
                const double dragN = dragMu * fnN;
                if (vGround > 1.5 && dragN > 50.0) {
                    const ms::damage::V3 dragEcef = ms::damage::normalized(vTangEcef) * (-dragN);
                    const ms::damage::V3 dragBody = unrotate(after, dragEcef);
                    faultForceBody += dragBody;
                    faultMomentBody += ms::damage::cross(armBody, dragBody);

                    if (vGround > 8.0 && w.plumeCooldownS >= kScrapeSparkIntervalS) {
                        w.plumeCooldownS = 0.0;
                        const double rimPowerW = dragN * vGround;
                        ipc::CombatVfxEventWireV1 spEv{};
                        spEv.positionEcef[0] = wheelPosEcef[static_cast<std::size_t>(i)].x;
                        spEv.positionEcef[1] = wheelPosEcef[static_cast<std::size_t>(i)].y;
                        spEv.positionEcef[2] = wheelPosEcef[static_cast<std::size_t>(i)].z;
                        spEv.velocityEcef[0] = wheelVelEcef.x;
                        spEv.velocityEcef[1] = wheelVelEcef.y;
                        spEv.velocityEcef[2] = wheelVelEcef.z;
                        spEv.dirEcef[0] = static_cast<float>(surfN.x);
                        spEv.dirEcef[1] = static_cast<float>(surfN.y);
                        spEv.dirEcef[2] = static_cast<float>(surfN.z);
                        spEv.magnitude = static_cast<float>(rimPowerW);
                        spEv.param = static_cast<float>(vGround);
                        spEv.sourceVehicleId = e->info.id;
                        spEv.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::AirframeScrapeSparks);
                        spEv.flags = (wetnessW > 0.25) ? ipc::kScrapeFlagWetQuench : 0u;
                        pushCombatVfxEvent(spEv);
                        ++gc.scrapeSparkEvents;

                        ScrapeSparkSpawn sp;
                        sp.ownerVehicleId = e->info.id;
                        std::copy_n(spEv.positionEcef, 3, sp.positionEcef);
                        std::copy_n(spEv.velocityEcef, 3, sp.velocityEcef);
                        sp.normalEcef[0] = surfN.x; sp.normalEcef[1] = surfN.y; sp.normalEcef[2] = surfN.z;
                        sp.frictionPowerW = rimPowerW;
                        sp.tangentSpeedMs = vGround;
                        sp.sizeScale = cache.sizeScale;
                        sp.wetSurface = (wetnessW > 0.25);
                        sp.spawnMetalFlakes = false; // Finite solid debris spawns strictly on discrete tire/strut failure
                        debrisField_.spawnScrapeSparks(sp, debrisRng_);
                    }
                }
            }
        }

        gc.maxBrakeTempK = maxBrakeTempK;
        gc.faultDragForceBodyN[0] = faultForceBody.x;
        gc.faultDragForceBodyN[1] = faultForceBody.y;
        gc.faultDragForceBodyN[2] = faultForceBody.z;
        gc.faultDragMomentBodyNm[0] = faultMomentBody.x;
        gc.faultDragMomentBodyNm[1] = faultMomentBody.y;
        gc.faultDragMomentBodyNm[2] = faultMomentBody.z;

        // 3. Evaluate authored airframe extremity probes (tail bumper, wingtips, belly, nose) against terrain/deck.
        struct ProbeContact {
            std::size_t probeIndex = 0;
            double depthM = 0.0;
            double vNormalMs = 0.0;
            double vTangentMs = 0.0;
            ms::damage::V3 pointEcef{};
            ms::damage::V3 normalEcef{};
            ms::damage::V3 pointVelEcef{};
            ms::damage::V3 relTangEcef{};
            ms::damage::V3 armBody{};
            double frictionScale = 1.0;
            bool wet = false;
        };
        std::array<ProbeContact, 16> activeProbes{};
        std::size_t activeProbeCount = 0;
        double maxExtDepthM = 0.0;
        double maxBellyDepthM = 0.0;
        double maxProbeSinkMs = 0.0;
        double maxProbeTangMs = 0.0;

        for (std::size_t pi = 0; pi < cache.probes.size(); ++pi) {
            auto& pr = cache.probes[pi];
            pr.scraping = false;
            // Skip probes belonging to an already-sheared section.
            if (e->damage && pr.sectionIndex >= 0 &&
                static_cast<std::size_t>(pr.sectionIndex) < e->damage->sections().size() &&
                e->damage->sections()[static_cast<std::size_t>(pr.sectionIndex)].separated) {
                continue;
            }
            const ms::damage::V3 armBody = v3(pr.pointFromOriginBodyM) - cgBody;
            const ms::damage::V3 pEcef = v3(after.positionEcef) + rotate(after, armBody);
            const ms::damage::V3 pVelEcef = cgVelEcef + rotate(after, ms::damage::cross(omegaBody, armBody));

            double clearanceM = 1e9;
            ms::damage::V3 surfN = terrainN;
            ms::damage::V3 surfVel{};
            double fricScale = 1.0;
            bool wetP = (surfaceKind == ContactSurfaceKind::Water) || (envWetness > 0.25);

            DeckContactSample ds{};
            double pArr[3] = {pEcef.x, pEcef.y, pEcef.z};
            if (deckContactProvider_ && deckContactProvider_->sampleDeckContact(pArr, simTime_, ds) && ds.onDeck) {
                clearanceM = ds.signedClearanceM;
                if (ms::damage::length(v3(ds.deckNormalEcef)) > 0.5) surfN = ms::damage::normalized(v3(ds.deckNormalEcef));
                surfVel = v3(ds.deckVelocityEcef);
                fricScale = std::clamp(ds.frictionScale, 0.2, 2.0);
                wetP = ds.wet || (envWetness > 0.25);
            } else {
                double lat = 0.0, lon = 0.0, h = 0.0;
                ms::damage::geodetic(pEcef, lat, lon, h);
                const double groundH = ground_ ? ground_->pointHeightAboveEllipsoidM(lat, lon) : 0.0;
                const ms::damage::V3 up = localUpEcef(lat, lon);
                surfN = terrainNormalAt(lat, lon);
                const double cosSlope = std::clamp(ms::damage::dot(surfN, up), 0.35, 1.0);
                clearanceM = (h - groundH) * cosSlope;
            }

            // 1.5 cm clearance tolerance avoids numerical jitter on parked stationary aircraft.
            const double depthM = -clearanceM;
            if (!(depthM > 0.015)) continue;

            const ms::damage::V3 vRel = pVelEcef - surfVel;
            const double vNorm = -ms::damage::dot(vRel, surfN);
            const ms::damage::V3 vTang = vRel + surfN * vNorm;
            const double vTangMag = ms::damage::length(vTang);

            // Ignore completely static parked contact unless actively moving or penetrating deeply.
            if (vNorm < 0.05 && vTangMag < 1.5 && depthM < 0.25) continue;

            if (pr.kind == AirframeExtremityKind::Belly) {
                maxBellyDepthM = std::max(maxBellyDepthM, depthM);
            } else {
                maxExtDepthM = std::max(maxExtDepthM, depthM);
            }
            maxProbeSinkMs = std::max(maxProbeSinkMs, std::max(0.0, vNorm));
            maxProbeTangMs = std::max(maxProbeTangMs, vTangMag);

            ProbeContact pc;
            pc.probeIndex = pi;
            pc.depthM = depthM;
            pc.vNormalMs = vNorm;
            pc.vTangentMs = vTangMag;
            pc.pointEcef = pEcef;
            pc.normalEcef = surfN;
            pc.pointVelEcef = pVelEcef;
            pc.relTangEcef = vTang;
            pc.armBody = armBody;
            pc.frictionScale = fricScale;
            pc.wet = wetP;
            if (activeProbeCount < activeProbes.size()) {
                activeProbes[activeProbeCount++] = pc;
            }
        }

        // 4. Query JSBSim TerrainContactLoadV1 and classify graded contact severity.
        auto* contactSrc = dynamic_cast<sim::TerrainContactLoadSourceV1*>(&model);
        sim::TerrainContactLoadV1 jsbLoad{};
        const bool hasJsbLoad = contactSrc && contactSrc->terrainContactLoadV1(jsbLoad);
        const bool gearExtended = (after.gearPosition >= 0.5);
        const double jsbBellyDepth = hasJsbLoad ? std::max(0.0, jsbLoad.maxBellyDepthM) : 0.0;
        const double jsbGearSink = hasJsbLoad ? std::max(0.0, jsbLoad.maxGearSinkMs) : 0.0;
        const double jsbTangent = hasJsbLoad ? std::max(0.0, jsbLoad.tangentSpeedMs) : 0.0;

        // With gear UP, JSBSim structural contact depth reflects belly contact; with gear DOWN,
        // JSBSim STRUCTURE points (e.g. tail skid) feed into graded extremity depth rather than instant belly crash.
        const double effectiveBellyDepth = gearExtended ? maxBellyDepthM : std::max(maxBellyDepthM, jsbBellyDepth);
        const double effectiveExtDepth = gearExtended ? std::max(maxExtDepthM, jsbBellyDepth) : maxExtDepthM;
        const double effectiveSinkMs = std::max({jsbGearSink, maxWheelSinkMs, maxProbeSinkMs,
                                                 anyWheelContact ? std::max(0.0, after.velocityNedMs[2]) : 0.0});
        const double effectiveTangentMs = std::max({jsbTangent, maxWheelTangentMs, maxProbeTangMs});
        const bool noseDownDive = (after.eulerRad[1] < -0.35) || (std::abs(after.eulerRad[0]) > 1.05);

        ms::damage::GradedContactInput gradeIn;
        gradeIn.verticalSinkMs = effectiveSinkMs;
        gradeIn.tangentMs = effectiveTangentMs;
        gradeIn.gearDesignSinkMs = cache.gearDesignSinkMs;
        gradeIn.gearCollapseSinkMs = cache.gearCollapseSinkMs;
        gradeIn.extremityDepthM = effectiveExtDepth;
        gradeIn.extremityCrushM = cache.extremityCrushM;
        gradeIn.bellyDepthM = effectiveBellyDepth;
        // Never classify carrier bow liftoff (main wheels rolling off an 18-25 m carrier deck
        // right after CG crosses the bow lip) as an open-ocean water ditching!
        if (anyWheelOnDeck) {
            surfaceKind = ContactSurfaceKind::CarrierDeck;
            gc.surface = surfaceKind;
            gc.onDeck = true;
        }
        gradeIn.gearContact = anyWheelContact || after.onGround;
        gradeIn.gearExtended = gearExtended;
        gradeIn.onWater = (surfaceKind == ContactSurfaceKind::Water) && !anyWheelOnDeck && (after.altitudeMslM < 6.0);
        gradeIn.noseDownDive = noseDownDive;

        const auto grade = ms::damage::classifyGroundContact(gradeIn);
        gc.lastGrade = grade;
        if (grade > gc.worstGrade) gc.worstGrade = grade;
        gc.maxExtremityDepthM = std::max(gc.maxExtremityDepthM, std::max(effectiveExtDepth, effectiveBellyDepth));
        gc.maxSinkSpeedMs = std::max(gc.maxSinkSpeedMs, effectiveSinkMs);
        gc.scraping = (activeProbeCount > 0u);

        // 5a. Catastrophic impact -> trigger authoritative terrain/carrier-deck arrest.
        if (grade == ms::damage::GroundContactGrade::CatastrophicImpact) {
            const bool allowArrest = (destructionMode_ == DestructionModeV1::LightweightDebris) ||
                                     (surfaceKind == ContactSurfaceKind::CarrierDeck);
            if (allowArrest && contactSrc) {
                contactSrc->arrestOnTerrainV1();
                pool_->refreshState(s);
                afterStates_[s] = pool_->states()[s];
            }
            continue;
        }

        // 5b. Graded hard landing (design limit < v_sink <= collapse limit): tire burst / strut collapse, NO instant explosion!
        if (grade == ms::damage::GroundContactGrade::GearOverloadDamage && wheelCount > 0) {
            int victimWheel = heaviestWheelIdx;
            if (victimWheel < 0) {
                victimWheel = (wheelCount >= 3) ? (after.eulerRad[0] >= 0.0 ? 2 : 1) : 0;
            }
            auto& vw = gc.wheels[static_cast<std::size_t>(victimWheel)];
            const double collapseMidMs = 0.5 * (cache.gearDesignSinkMs + cache.gearCollapseSinkMs);
            const bool newlyBurst = !vw.tireBurst;
            const bool newlyCollapsed = !vw.strutCollapsed && (effectiveSinkMs >= collapseMidMs);

            if (newlyBurst || newlyCollapsed) {
                vw.tireBurst = true;
                gc.anyTireBurst = true;
                if (newlyCollapsed) {
                    vw.strutCollapsed = true;
                    gc.anyStrutCollapsed = true;
                }
                ++gc.gearOverloadEvents;

                // Inflict localized landing-gear bay / wing underside damage without killing the aircraft.
                const double overloadRatio = std::clamp(
                    (effectiveSinkMs - cache.gearDesignSinkMs) / std::max(cache.gearCollapseSinkMs - cache.gearDesignSinkMs, 1.0),
                    0.05, 1.0);
                if (e->destruction.tier < ms::damage::DestructionTier::Damaged) {
                    e->destruction.tier = ms::damage::DestructionTier::Damaged;
                }
                e->destruction.overallDamage = std::max(e->destruction.overallDamage, std::clamp(0.15 + 0.30 * overloadRatio, 0.15, 0.45));
                if (e->destruction.sectionCount < 5) e->destruction.sectionCount = 5;
                const int wingSlot = (wheelArmBody[static_cast<std::size_t>(victimWheel)].y < -0.25)
                                         ? 2
                                         : (wheelArmBody[static_cast<std::size_t>(victimWheel)].y > 0.25 ? 3 : 1);
                e->destruction.sectionDamage[static_cast<std::size_t>(wingSlot)] =
                    std::max(e->destruction.sectionDamage[static_cast<std::size_t>(wingSlot)], 0.22 + 0.35 * overloadRatio);

                if (ensureDamage(*e)) {
                    const auto& frame = e->damage->airframe();
                    const ms::damage::V3 wheelOriginBody = wheelArmBody[static_cast<std::size_t>(victimWheel)] + cgBody;
                    int bestPanel = -1;
                    double bestDist2 = 1e30;
                    for (std::size_t pi = 0; pi < frame.panels.size(); ++pi) {
                        const ms::damage::V3 d = frame.panels[pi].middle() - wheelOriginBody;
                        const double d2 = ms::damage::dot(d, d);
                        if (d2 < bestDist2) {
                            bestDist2 = d2;
                            bestPanel = static_cast<int>(pi);
                        }
                    }
                    if (bestPanel >= 0) {
                        ms::damage::Impact gearImp;
                        ms::damage::Impact::PanelHits ph;
                        ph.panel = bestPanel;
                        ph.hits = 1;
                        ph.perforations = 1;
                        ph.holeAreaM2 = 0.02 + 0.08 * overloadRatio;
                        gearImp.panels.push_back(ph);
                        (void)e->damage->apply(gearImp, pressurePa, e->damageRng);
                    }
                }

                // Emit immediate burst / strut-collapse sparks at the overloaded bogey.
                const ms::damage::V3& wPos = wheelPosEcef[static_cast<std::size_t>(victimWheel)];
                const double burstPowerW = std::max(0.45 * massKg * effectiveSinkMs * effectiveSinkMs / std::max(dt, 0.01), 45000.0);
                ipc::CombatVfxEventWireV1 spEv{};
                spEv.positionEcef[0] = wPos.x; spEv.positionEcef[1] = wPos.y; spEv.positionEcef[2] = wPos.z;
                spEv.velocityEcef[0] = cgVelEcef.x; spEv.velocityEcef[1] = cgVelEcef.y; spEv.velocityEcef[2] = cgVelEcef.z;
                spEv.dirEcef[0] = static_cast<float>(terrainN.x);
                spEv.dirEcef[1] = static_cast<float>(terrainN.y);
                spEv.dirEcef[2] = static_cast<float>(terrainN.z);
                spEv.magnitude = static_cast<float>(burstPowerW);
                spEv.param = static_cast<float>(effectiveTangentMs);
                spEv.sourceVehicleId = e->info.id;
                spEv.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::AirframeScrapeSparks);
                spEv.flags = (envWetness > 0.25) ? ipc::kScrapeFlagWetQuench : 0u;
                pushCombatVfxEvent(spEv);
                ++gc.scrapeSparkEvents;

                ScrapeSparkSpawn sp;
                sp.ownerVehicleId = e->info.id;
                std::copy_n(spEv.positionEcef, 3, sp.positionEcef);
                std::copy_n(spEv.velocityEcef, 3, sp.velocityEcef);
                sp.normalEcef[0] = terrainN.x; sp.normalEcef[1] = terrainN.y; sp.normalEcef[2] = terrainN.z;
                sp.frictionPowerW = burstPowerW;
                sp.tangentSpeedMs = std::max(effectiveTangentMs, 15.0);
                sp.sizeScale = cache.sizeScale;
                sp.wetSurface = (envWetness > 0.25);
                sp.spawnMetalFlakes = newlyCollapsed;
                debrisField_.spawnScrapeSparks(sp, debrisRng_);

                LOG_INFO("session") << e->info.name << ": hard-landing gear overload (sink " << effectiveSinkMs
                                    << " m/s, wheel " << victimWheel << (newlyCollapsed ? " strut collapsed" : " tire burst") << ")";
            }
        }

        // 5c. Graded physical extremity scrape (tailstrike, wingtip scrape, shallow belly rub):
        //     Elastic-plastic normal reaction + Coulomb sliding friction + restoring torque r x F +
        //     metallic friction sparks + localized panel abrasion in WorldDamage (aircraft survives!).
        if (activeProbeCount > 0u) {
            bool impulseApplied = false;
            const double kStruct = std::clamp(massKg * 65.0, 2.0e4, 8.0e6);
            const double cStruct = 2.0 * 0.45 * std::sqrt(kStruct * std::max(0.25 * massKg, 1.0));
            // Equal-share simultaneous probe impulses so multi-probe ground contact never double-counts on stale state.
            const double probeShare = 1.0 / static_cast<double>(activeProbeCount);
            ms::damage::V3 netJBody{};
            ms::damage::V3 netLBody{};

            for (std::size_t api = 0; api < activeProbeCount; ++api) {
                const auto& pc = activeProbes[api];
                auto& pr = cache.probes[pc.probeIndex];
                pr.scraping = true;

                const ms::damage::V3 nBody = ms::damage::normalized(unrotate(after, pc.normalEcef));
                const double mEffN = effectiveMassAtPoint(massKg, inertiaBody, pc.armBody, nBody);
                const double fnRaw = std::max(0.0, kStruct * pc.depthM + cStruct * std::max(pc.vNormalMs, 0.0));
                // Physical aluminum-on-runway restitution e = 0.08 plus gentle Baumgarte slop correction
                // (<= 0.40 m/s beyond 5 mm slop) so static scrapes never fabricate unphysical upward rebound energy!
                const double vApproach = std::max(pc.vNormalMs, 0.0);
                const double slopBiasMs = std::min(std::max(pc.depthM - 0.005, 0.0) * 0.20 / dt, 0.40);
                const double jnMax = mEffN * (1.08 * vApproach + slopBiasMs) * probeShare;
                const double jn = std::clamp(fnRaw * dt * probeShare, 0.0, jnMax);
                const double fnEff = jn / dt;

                const double muMetal = kMetalFrictionDry * pc.frictionScale * (pc.wet ? 0.55 : 1.0);
                ms::damage::V3 jTangEcef{};
                double jt = 0.0;
                if (pc.vTangentMs > 1e-4 && jn > 0.0) {
                    const ms::damage::V3 tHatEcef = pc.relTangEcef * (1.0 / pc.vTangentMs);
                    const ms::damage::V3 tHatBody = ms::damage::normalized(unrotate(after, tHatEcef));
                    const double mEffT = effectiveMassAtPoint(massKg, inertiaBody, pc.armBody, tHatBody);
                    jt = std::min(muMetal * jn, mEffT * pc.vTangentMs * probeShare);
                    jTangEcef = tHatEcef * (-jt);
                }

                const ms::damage::V3 jTotalEcef = pc.normalEcef * jn + jTangEcef;
                const ms::damage::V3 jTotalBody = unrotate(after, jTotalEcef);
                const ms::damage::V3 lTotalBody = ms::damage::cross(pc.armBody, jTotalBody);

                netJBody = netJBody + jTotalBody;
                netLBody = netLBody + lTotalBody;

                // Instantaneous metallic scrape friction power P = mu_m * F_N * v_t (W).
                const double pScrapeW = (jt / dt) * pc.vTangentMs;
                const double abrEnergyJ = pScrapeW * dt;
                gc.totalAbrasionEnergyJ += abrEnergyJ;

                // Continuous metallic friction spark bursts proportional to friction power.
                pr.sparkCooldownS += dt;
                if ((pScrapeW > 1500.0 || (fnEff > 500.0 && pc.vTangentMs > 6.0)) &&
                    pr.sparkCooldownS >= kScrapeSparkIntervalS) {
                    pr.sparkCooldownS = 0.0;
                    const double emitPowerW = std::max(pScrapeW, muMetal * fnEff * pc.vTangentMs);
                    ipc::CombatVfxEventWireV1 spEv{};
                    spEv.positionEcef[0] = pc.pointEcef.x;
                    spEv.positionEcef[1] = pc.pointEcef.y;
                    spEv.positionEcef[2] = pc.pointEcef.z;
                    spEv.velocityEcef[0] = pc.pointVelEcef.x;
                    spEv.velocityEcef[1] = pc.pointVelEcef.y;
                    spEv.velocityEcef[2] = pc.pointVelEcef.z;
                    spEv.dirEcef[0] = static_cast<float>(pc.normalEcef.x);
                    spEv.dirEcef[1] = static_cast<float>(pc.normalEcef.y);
                    spEv.dirEcef[2] = static_cast<float>(pc.normalEcef.z);
                    spEv.magnitude = static_cast<float>(std::max(emitPowerW, 0.0));
                    spEv.param = static_cast<float>(pc.vTangentMs);
                    spEv.sourceVehicleId = e->info.id;
                    spEv.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::AirframeScrapeSparks);
                    spEv.flags = pc.wet ? ipc::kScrapeFlagWetQuench : 0u;
                    pushCombatVfxEvent(spEv);
                    ++gc.scrapeSparkEvents;

                    ScrapeSparkSpawn sp;
                    sp.ownerVehicleId = e->info.id;
                    std::copy_n(spEv.positionEcef, 3, sp.positionEcef);
                    std::copy_n(spEv.velocityEcef, 3, sp.velocityEcef);
                    sp.normalEcef[0] = pc.normalEcef.x; sp.normalEcef[1] = pc.normalEcef.y; sp.normalEcef[2] = pc.normalEcef.z;
                    sp.frictionPowerW = emitPowerW;
                    sp.tangentSpeedMs = pc.vTangentMs;
                    sp.sizeScale = cache.sizeScale;
                    sp.wetSurface = pc.wet;
                    sp.spawnMetalFlakes = false; // Finite conserved debris spawns strictly on discrete rupture/shear
                    debrisField_.spawnScrapeSparks(sp, debrisRng_);
                }

                // Localized panel abrasion / skin wear in WorldDamage (zero instant crash/breakup).
                const double wornM2 = abrEnergyJ / kMetalAbrasionJm2;
                pr.pendingAbrasionAreaM2 += wornM2;
                if (pr.pendingAbrasionAreaM2 >= 0.0004) {
                    const double applyArea = pr.pendingAbrasionAreaM2;
                    pr.pendingAbrasionAreaM2 = 0.0;
                    gc.totalAbrasionHoleM2 += applyArea;

                    if (ensureDamage(*e) && pr.panelIndex >= 0 &&
                        static_cast<std::size_t>(pr.panelIndex) < e->damage->airframe().panels.size()) {
                        ms::damage::Impact abrImp;
                        ms::damage::Impact::PanelHits ph;
                        ph.panel = pr.panelIndex;
                        ph.hits = 1;
                        ph.perforations = 1;
                        ph.holeAreaM2 = applyArea;
                        abrImp.panels.push_back(ph);
                        (void)e->damage->apply(abrImp, pressurePa, e->damageRng);

                        const auto& af = e->damage->airframe();
                        if (pr.sectionIndex >= 0 && static_cast<std::size_t>(pr.sectionIndex) < af.sections.size()) {
                            const int slot = sectionSlotOfName(af.sections[static_cast<std::size_t>(pr.sectionIndex)].name);
                            if (slot >= 0 && slot < 5) {
                                if (e->destruction.sectionCount < 5) e->destruction.sectionCount = 5;
                                e->destruction.sectionDamage[static_cast<std::size_t>(slot)] = std::min(
                                    0.65, e->destruction.sectionDamage[static_cast<std::size_t>(slot)] + applyArea * 4.5);
                            }
                        }
                    }
                    if (e->destruction.tier < ms::damage::DestructionTier::Damaged) {
                        e->destruction.tier = ms::damage::DestructionTier::Damaged;
                    }
                    e->destruction.overallDamage = std::min(0.55, std::max(e->destruction.overallDamage, 0.05) + applyArea * 1.5);
                }
            }

            if (ms::damage::length(netJBody) > 1e-3 || ms::damage::length(netLBody) > 1e-3) {
                // Passive contact energy guard: verify net contact impulse does not create unphysical
                // kinetic energy beyond gentle gravity/slop depenetration work.
                const ms::damage::V3 v0Body{after.velocityBodyMs[0], after.velocityBodyMs[1], after.velocityBodyMs[2]};
                const ms::damage::V3 w0Body{after.angularRateBodyRadS[0], after.angularRateBodyRadS[1], after.angularRateBodyRadS[2]};
                ms::damage::V3 invIL{};
                double rotQuad = 0.0;
                if (solveSym3x3(inertiaBody, netLBody, invIL)) {
                    rotQuad = 0.5 * std::max(0.0, ms::damage::dot(netLBody, invIL));
                } else {
                    rotQuad = 0.5 * ((netLBody.x * netLBody.x) / std::max(inertiaBody[0], 1.0) +
                                     (netLBody.y * netLBody.y) / std::max(inertiaBody[4], 1.0) +
                                     (netLBody.z * netLBody.z) / std::max(inertiaBody[8], 1.0));
                }
                const double dKeLinear = ms::damage::dot(v0Body, netJBody) +
                                         0.5 * ms::damage::dot(netJBody, netJBody) / std::max(massKg, 1.0);
                const double dKeRot = ms::damage::dot(w0Body, netLBody) + rotQuad;
                const double dKeTotal = dKeLinear + dKeRot;
                // Maximum tiny settling work allowed from 0.40 m/s slop correction: 0.5 * m * 0.40^2.
                const double maxPassiveWorkJ = 0.5 * std::max(massKg, 1.0) * 0.40 * 0.40;
                double scale = 1.0;
                if (dKeTotal > maxPassiveWorkJ) {
                    const double bTerm = ms::damage::dot(v0Body, netJBody) + ms::damage::dot(w0Body, netLBody);
                    const double aTerm = std::max(0.5 * ms::damage::dot(netJBody, netJBody) / std::max(massKg, 1.0) + rotQuad, 1e-9);
                    // Solve aTerm * s^2 + bTerm * s - maxPassiveWorkJ <= 0 for s in [0, 1].
                    const double disc = std::max(0.0, bTerm * bTerm + 4.0 * aTerm * maxPassiveWorkJ);
                    scale = std::clamp((-bTerm + std::sqrt(disc)) / (2.0 * aTerm), 0.0, 1.0);
                }
                if (scale > 1e-4) {
                    const double jArr[3] = {netJBody.x * scale, netJBody.y * scale, netJBody.z * scale};
                    const double lArr[3] = {netLBody.x * scale, netLBody.y * scale, netLBody.z * scale};
                    model.applyImpulse(jArr, lArr);
                    impulseApplied = true;
                }
            }

            if (impulseApplied) {
                pool_->refreshState(s);
                afterStates_[s] = pool_->states()[s];
            }
        }

        // 4. Physical steel-on-non-skid arresting tailhook deck-drag sparks (strictly at the live J-hook shoe)
        if (e->carrierDeckEffect && carriers_ && !after.crashed) {
            const auto& tel = e->carrierDeckEffect->telemetry();
            if (tel.carrierId != effects::kNoCarrier && tel.hookDeployed01 > 0.05 &&
                tel.relativeDeckSpeedMs > 6.0 &&
                (tel.arrestPhase == effects::ArrestPhase::Deployed || tel.arrestPhase == effects::ArrestPhase::Engaged ||
                 tel.arrestPhase == effects::ArrestPhase::Bolter)) {
                effects::CarrierState cs{};
                if (carriers_->carrierState(tel.carrierId, cs) &&
                    cs.geometry.isPointOnDeck(tel.hookTipShipLocal[0], tel.hookTipShipLocal[1])) {
                    const double hookAboveDeckM = -cs.geometry.deckHeightMslM - tel.hookTipShipLocal[2];
                    if (hookAboveDeckM <= 0.10 && hookAboveDeckM >= -0.35 &&
                        (after.simTime - cache.lastHookSparkTimeS >= 0.045 || cache.lastHookSparkTimeS < 0.0)) {
                        cache.lastHookSparkTimeS = after.simTime;
                        const double* R = cs.rotationShipToEcef;
                        const double hx = tel.hookTipShipLocal[0];
                        const double hy = tel.hookTipShipLocal[1];
                        const double hz = -cs.geometry.deckHeightMslM - 0.02;
                        const ms::damage::V3 hookEcef{
                            cs.positionEcef[0] + R[0] * hx + R[1] * hy + R[2] * hz,
                            cs.positionEcef[1] + R[3] * hx + R[4] * hy + R[5] * hz,
                            cs.positionEcef[2] + R[6] * hx + R[7] * hy + R[8] * hz};
                        // Ship -Z in ECEF is deck outward normal (+up)
                        const ms::damage::V3 deckUp{-R[2], -R[5], -R[8]};
                        const ms::damage::V3 vEcef = rotate(
                            after, ms::damage::V3{after.velocityBodyMs[0], after.velocityBodyMs[1], after.velocityBodyMs[2]});
                        const double hookPowerW = std::clamp(2200.0 * tel.relativeDeckSpeedMs, 15000.0, 260000.0);

                        ipc::CombatVfxEventWireV1 spEv{};
                        spEv.positionEcef[0] = hookEcef.x; spEv.positionEcef[1] = hookEcef.y; spEv.positionEcef[2] = hookEcef.z;
                        spEv.velocityEcef[0] = vEcef.x;    spEv.velocityEcef[1] = vEcef.y;    spEv.velocityEcef[2] = vEcef.z;
                        spEv.dirEcef[0] = static_cast<float>(deckUp.x);
                        spEv.dirEcef[1] = static_cast<float>(deckUp.y);
                        spEv.dirEcef[2] = static_cast<float>(deckUp.z);
                        spEv.magnitude = static_cast<float>(hookPowerW);
                        spEv.param = static_cast<float>(tel.relativeDeckSpeedMs);
                        spEv.sourceVehicleId = e->info.id;
                        spEv.kind = static_cast<std::uint8_t>(ipc::CombatVfxEventKindV1::AirframeScrapeSparks);
                        spEv.flags = (envWetness > 0.25) ? ipc::kScrapeFlagWetQuench : 0u;
                        pushCombatVfxEvent(spEv);
                        ++gc.scrapeSparkEvents;

                        ScrapeSparkSpawn sp;
                        sp.ownerVehicleId = e->info.id;
                        std::copy_n(spEv.positionEcef, 3, sp.positionEcef);
                        std::copy_n(spEv.velocityEcef, 3, sp.velocityEcef);
                        sp.normalEcef[0] = deckUp.x; sp.normalEcef[1] = deckUp.y; sp.normalEcef[2] = deckUp.z;
                        sp.frictionPowerW = hookPowerW;
                        sp.tangentSpeedMs = tel.relativeDeckSpeedMs;
                        sp.sizeScale = 0.45;
                        sp.wetSurface = (envWetness > 0.25);
                        sp.spawnMetalFlakes = false;
                        debrisField_.spawnScrapeSparks(sp, debrisRng_);
                    }
                }
            }
        }
    }
}

} // namespace fsim::session
