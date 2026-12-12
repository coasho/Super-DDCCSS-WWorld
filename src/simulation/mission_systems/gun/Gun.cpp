#include "simulation/mission_systems/gun/Gun.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string_view>

namespace fsim::ms::gun {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRho0 = 1.225; // ICAO ISA sea-level air density (kg/m^3)
constexpr double kSteelCpJKgK = 475.0; // Cr-Mo-V gun-barrel steel specific heat (J/(kg*K))
constexpr double kStefanBoltzmann = 5.670374419e-8;
constexpr double kBarrelEmissivity = 0.72; // Parkerized / blackened gun steel
constexpr double kThermalDispersionOnsetK = 500.0; // ~227 C bore-whip / thermal droop onset
constexpr double kThermalWarningK = 620.0;         // ~347 C cook-off / severe overheat warning
constexpr double kCookOffThresholdK = 680.0;       // ~407 C closed-bolt hot-chamber nitrocellulose cook-off soak (MIL-STD-3029)
constexpr double kThermalStoppageK = 800.0;        // ~527 C Cr-Mo-V steel thermal bind / cook-off safety lockout
constexpr double kThermalResumeK = 600.0;          // ~327 C hysteresis cool-down clearance for thermal lockout
constexpr double kThermalSevereK = 820.0;          // ~547 C cherry-hot sustained barrel abuse

double localAmbientTempK(double altitudeMslM, double seaLevelK) noexcept {
    const double tSl = (std::isfinite(seaLevelK) && seaLevelK > 180.0 && seaLevelK < 340.0) ? seaLevelK : 288.15;
    const double h = std::isfinite(altitudeMslM) ? std::max(0.0, altitudeMslM) : 0.0;
    return std::max(216.65, tSl - 0.0065 * std::min(h, 11000.0));
}

class GunModel final : public Model {
public:
    explicit GunModel(Spec spec)
        : spec_(spec),
          dragK_(dragRetardationPerM(spec.calibreM, spec.projectileKg, spec.dragCd)),
          roundsRemaining_(spec.capacity),
          barrelHeatCapJK_(std::max(1200.0, spec.barrelMassKg * kSteelCpJKgK)),
          barrelExtAreaM2_(std::max(0.08, static_cast<double>(std::max(1, spec.barrels)) * kPi *
                                              (1.8 * spec.calibreM) * (75.0 * spec.calibreM))),
          heatPerRoundJ_(0.24 * 0.5 * std::max(spec.projectileKg, 0.005) * spec.muzzleMs * spec.muzzleMs) {}

    Reason begin(const PayloadTask& task, double now) override {
        if (task.kind != TaskKind::Fire) return Reason::InvalidParameter;
        if (task.rounds < 0) return Reason::InvalidParameter;
        if (std::isfinite(task.durationS) && !(task.durationS > 0.0)) return Reason::InvalidParameter;
        if (roundsRemaining_ <= 0) return Reason::Expended;
        if (thermalStoppage_) return Reason::Restricted;

        firing_ = true;
        finishedReason_ = Reason::None;
        burstTarget_ = task.rounds; // 0 = continuous until canceled / durationS / expended
        burstFired_ = 0;
        burstStartS_ = now;
        lastStepS_ = now;
        hasStepTime_ = true;
        endAtS_ = std::isfinite(task.durationS) ? (now + task.durationS) : std::numeric_limits<double>::infinity();
        // Start accumulator at 1.0 so the first shot fires promptly on the first active step
        // without phantom firing before step() executes.
        roundAccumulator_ = 1.0;
        return Reason::None;
    }

    void stop(double /*now*/) override {
        firing_ = false;
        burstTarget_ = 0;
        roundAccumulator_ = 0.0;
    }

    void idle(double /*now*/) override {
        firing_ = false;
        burstTarget_ = 0;
        roundAccumulator_ = 0.0;
    }

    Reason finished() const override { return finishedReason_; }

    double percent() const override {
        if (burstTarget_ > 0) {
            return std::clamp(100.0 * static_cast<double>(burstFired_) / static_cast<double>(burstTarget_), 0.0, 100.0);
        }
        if (std::isfinite(endAtS_) && endAtS_ > burstStartS_) {
            return std::clamp(100.0 * (lastStepS_ - burstStartS_) / (endAtS_ - burstStartS_), 0.0, 100.0);
        }
        return std::numeric_limits<double>::quiet_NaN();
    }

    void step(double now, const sim::VehicleState& own, const Scene& scene, Rng& /*rng*/) override {
        const double tAmbK = localAmbientTempK(own.altitudeMslM, scene.environment().temperatureSeaLevelK);
        if (!tempInitialized_) {
            barrelTempK_ = tAmbK;
            peakBarrelTempK_ = tAmbK;
            tempInitialized_ = true;
        }
        if (!hasStepTime_) {
            lastStepS_ = now;
            hasStepTime_ = true;
        }
        const double dt = std::clamp(now - lastStepS_, 0.0, 0.5);
        lastStepS_ = now;

        // Continuous forced-convection (Hilpert crossflow cylinder in ram air) + Stefan-Boltzmann
        // radiative barrel cooling (operates both while firing and between bursts).
        if (dt > 0.0 && barrelTempK_ > tAmbK) {
            const double rhoRatio = geom::densityRatio(std::isfinite(own.altitudeMslM) ? std::max(0.0, own.altitudeMslM) : 0.0);
            const double tasMs = std::isfinite(own.airspeedTrueMs) ? std::max(0.0, own.airspeedTrueMs) : 0.0;
            const double hConvWm2K = 12.0 + 48.0 * std::pow(std::max(0.0, rhoRatio * tasMs / 100.0), 0.8);
            const double tMean = std::max(barrelTempK_, tAmbK);
            const double hRadWm2K = kBarrelEmissivity * kStefanBoltzmann * (tMean * tMean + tAmbK * tAmbK) * (tMean + tAmbK);
            const double coolRateS = ((hConvWm2K + hRadWm2K) * barrelExtAreaM2_) / barrelHeatCapJK_;
            barrelTempK_ = tAmbK + (barrelTempK_ - tAmbK) * std::exp(-coolRateS * dt);
        } else if (barrelTempK_ < tAmbK) {
            barrelTempK_ = tAmbK;
        }
        overheated_ = (barrelTempK_ >= kThermalWarningK);
        if (thermalStoppage_ && barrelTempK_ <= kThermalResumeK) {
            thermalStoppage_ = false;
        }

        if (own.crashed || own.diverged) {
            if (firing_) {
                firing_ = false;
                burstTarget_ = 0;
                roundAccumulator_ = 0.0;
                finishedReason_ = Reason::PayloadFailed;
            }
            chamberHotLoaded_ = false;
            cookOffSoak_ = 0.0;
            return;
        }
        if (!firing_) {
            // MIL-STD-3029 hot-gun chamber cook-off on single-barrel closed-bolt autocannons
            // (open-bolt rotary Gatlings declutch & clear their chambers on trigger release).
            if (spec_.barrels == 1 && chamberHotLoaded_ && roundsRemaining_ > 0 && barrelTempK_ >= kCookOffThresholdK) {
                cookOffSoak_ += dt * (1.0 + (barrelTempK_ - kCookOffThresholdK) / 100.0);
                if (cookOffSoak_ >= 2.5) {
                    --roundsRemaining_;
                    ++roundsFiredTotal_;
                    ++cookOffRoundsTotal_;
                    ++pendingBurstRounds_;
                    pendingShedKg_ += spec_.shedMassPerRoundKg;
                    barrelTempK_ = std::min(1400.0, barrelTempK_ + heatPerRoundJ_ / barrelHeatCapJK_);
                    peakBarrelTempK_ = std::max(peakBarrelTempK_, barrelTempK_);
                    overheated_ = (barrelTempK_ >= kThermalWarningK);
                    chamberHotLoaded_ = false;
                    cookOffSoak_ = 0.0;
                }
            } else {
                cookOffSoak_ = std::max(0.0, cookOffSoak_ - 0.5 * dt);
            }
            return;
        }
        cookOffSoak_ = 0.0;

        if (thermalStoppage_) {
            firing_ = false;
            burstTarget_ = 0;
            roundAccumulator_ = 0.0;
            finishedReason_ = Reason::Restricted;
            return;
        }

        const double roundsPerSec = std::max(spec_.rateOfFireRpm, 1.0) / 60.0;
        roundAccumulator_ += dt * roundsPerSec;
        int due = static_cast<int>(std::floor(roundAccumulator_));
        if (due > 0) {
            roundAccumulator_ -= static_cast<double>(due);
            if (burstTarget_ > 0) {
                due = std::min(due, burstTarget_ - burstFired_);
            }
            due = std::min(due, roundsRemaining_);
            if (due > 0) {
                roundsRemaining_ -= due;
                roundsFiredTotal_ += due;
                burstFired_ += due;
                pendingBurstRounds_ += due;
                pendingShedKg_ += static_cast<double>(due) * spec_.shedMassPerRoundKg;
                if (spec_.barrels == 1 && roundsRemaining_ > 0) chamberHotLoaded_ = true;
                // Propellant gas bore heat transfer (~9-10% propellant chemical energy ~= 0.24 * muzzle KE; Lawton 2001).
                barrelTempK_ = std::min(1400.0, barrelTempK_ + (static_cast<double>(due) * heatPerRoundJ_) / barrelHeatCapJK_);
                peakBarrelTempK_ = std::max(peakBarrelTempK_, barrelTempK_);
                overheated_ = (barrelTempK_ >= kThermalWarningK);
                if (barrelTempK_ >= kThermalStoppageK) {
                    thermalStoppage_ = true;
                    firing_ = false;
                    burstTarget_ = 0;
                    roundAccumulator_ = 0.0;
                    finishedReason_ = Reason::Restricted;
                    return;
                }
            }
        }

        if (burstTarget_ > 0 && burstFired_ >= burstTarget_) {
            firing_ = false;
            finishedReason_ = Reason::GoalReached;
        } else if (roundsRemaining_ <= 0) {
            firing_ = false;
            finishedReason_ = Reason::Expended;
        } else if (now + 1e-9 >= endAtS_) {
            firing_ = false;
            finishedReason_ = Reason::GoalReached;
        }
    }

    bool takeBurst(GunBurst& out) override {
        if (pendingBurstRounds_ <= 0) return false;
        out.rounds = pendingBurstRounds_;
        // Hot bore radial expansion & rifling blow-by slightly reduces muzzle velocity above 500 K (~4% at 820 K).
        const double hotFrac = std::clamp((barrelTempK_ - kThermalDispersionOnsetK) / (kThermalSevereK - kThermalDispersionOnsetK), 0.0, 1.5);
        out.muzzleMs = spec_.muzzleMs * (1.0 - 0.04 * hotFrac);
        out.projectileKg = spec_.projectileKg;
        out.calibreM = spec_.calibreM;
        out.dispersionRad = spec_.dispersionRad * thermalDispersionFactor(barrelTempK_);
        out.explosiveKg = spec_.explosiveKg;
        out.dragK = dragK_;
        out.elevationRad = spec_.elevationRad;
        out.maxFlightTimeS = spec_.maxFlightTimeS;
        pendingBurstRounds_ = 0;
        return true;
    }

    double takeShedKg() override {
        const double kg = pendingShedKg_;
        pendingShedKg_ = 0.0;
        return kg;
    }

    void report(std::vector<PayloadValue>& out) const override {
        out.push_back({"rounds_remaining", static_cast<double>(roundsRemaining_), "rounds"});
        out.push_back({"rounds_fired", static_cast<double>(roundsFiredTotal_), "rounds"});
        out.push_back({"magazine_capacity", static_cast<double>(spec_.capacity), "rounds"});
        out.push_back({"firing", firing_ ? 1.0 : 0.0, "1"});
        out.push_back({"rate_of_fire_rpm", spec_.rateOfFireRpm, "rpm"});
        out.push_back({"muzzle_velocity_ms", spec_.muzzleMs, "m/s"});
        out.push_back({"calibre_mm", spec_.calibreM * 1000.0, "mm"});
        out.push_back({"ammunition_mass_kg", static_cast<double>(roundsRemaining_) * spec_.shedMassPerRoundKg, "kg"});
        out.push_back({"barrel_temp_k", barrelTempK_, "K"});
        out.push_back({"barrel_overheated", overheated_ ? 1.0 : 0.0, "1"});
        out.push_back({"thermal_stoppage", thermalStoppage_ ? 1.0 : 0.0, "1"});
        out.push_back({"cookoff_rounds", static_cast<double>(cookOffRoundsTotal_), "rounds"});
        out.push_back({"dispersion_factor", thermalDispersionFactor(barrelTempK_), "1"});
    }

private:
    Spec spec_{};
    double dragK_ = 0.0;
    int roundsRemaining_ = 0;
    int roundsFiredTotal_ = 0;
    bool firing_ = false;
    bool tempInitialized_ = false;
    bool hasStepTime_ = false;
    bool overheated_ = false;
    bool thermalStoppage_ = false;
    bool chamberHotLoaded_ = false;
    double cookOffSoak_ = 0.0;
    int cookOffRoundsTotal_ = 0;
    double barrelHeatCapJK_ = 9000.0;
    double barrelExtAreaM2_ = 0.8;
    double heatPerRoundJ_ = 15000.0;
    double barrelTempK_ = 288.15;
    double peakBarrelTempK_ = 288.15;
    Reason finishedReason_ = Reason::None;
    int burstTarget_ = 0;
    int burstFired_ = 0;
    double burstStartS_ = 0.0;
    double lastStepS_ = 0.0;
    double endAtS_ = std::numeric_limits<double>::infinity();
    double roundAccumulator_ = 0.0;
    int pendingBurstRounds_ = 0;
    double pendingShedKg_ = 0.0;
};

} // namespace

double thermalDispersionFactor(double barrelTempK) noexcept {
    if (!std::isfinite(barrelTempK) || barrelTempK <= kThermalDispersionOnsetK) return 1.0;
    const double u = std::clamp((barrelTempK - kThermalDispersionOnsetK) / (kThermalSevereK - kThermalDispersionOnsetK), 0.0, 1.5);
    return 1.0 + 1.5 * u * u;
}

double g7DragCoefficient(double mach) noexcept {
    // Published BRL / McCoy G7 standard projectile drag function Cd(M)
    // (R. L. McCoy, "Modern Exterior Ballistics", Schiffer 1999; NATO STANAG 4355).
    static constexpr double kMach[] = {
        0.00, 0.70, 0.80, 0.85, 0.90, 0.925, 0.95, 0.975, 1.00, 1.025,
        1.05, 1.10, 1.20, 1.40, 1.60, 1.80,  2.00, 2.50,  3.00, 4.00, 5.00};
    static constexpr double kCd[] = {
        0.1198, 0.1197, 0.1235, 0.1306, 0.1464, 0.1660, 0.2034, 0.2909, 0.3803, 0.4015,
        0.4043, 0.4014, 0.3802, 0.3485, 0.3198, 0.2980, 0.2809, 0.2469, 0.2225, 0.1935, 0.1750};
    constexpr std::size_t kN = sizeof(kMach) / sizeof(kMach[0]);
    if (!std::isfinite(mach) || mach <= kMach[0]) return kCd[0];
    if (mach >= kMach[kN - 1]) return kCd[kN - 1];
    for (std::size_t i = 1; i < kN; ++i) {
        if (mach <= kMach[i]) {
            const double t = (mach - kMach[i - 1]) / (kMach[i] - kMach[i - 1]);
            return kCd[i - 1] + t * (kCd[i] - kCd[i - 1]);
        }
    }
    return kCd[kN - 1];
}

double dragRetardationPerM(double calibreM, double projectileKg, double dragCd) noexcept {
    if (!(calibreM > 0.0) || !(projectileKg > 0.0) || !(dragCd > 0.0)) return 0.0;
    const double areaM2 = 0.25 * kPi * calibreM * calibreM;
    return 0.5 * kRho0 * dragCd * areaM2 / projectileKg;
}

Spec specOf(const Card& card, std::uint16_t count) noexcept {
    const int n = std::max<int>(1, static_cast<int>(count));
    // Generic 20 mm single-mount engineering fallback only when a synthetic card omits parameters;
    // all maintained gun cards carry calibrated single-mount parameters in assets/payloads/*.json.
    Spec s{0.020, 3000.0, 950.0, 0.100, 0.160, 0.010, 0.0025, 0.30, 0.0, 200, 6.0, 1, 12.0};

    s.calibreM = card.value("calibre_m", s.calibreM);
    s.rateOfFireRpm = card.value("rate_of_fire_rpm", s.rateOfFireRpm);
    s.muzzleMs = card.value("muzzle_velocity_ms", s.muzzleMs);
    s.projectileKg = card.value("projectile_kg", s.projectileKg);
    s.shedMassPerRoundKg = card.value("shed_mass_kg", s.shedMassPerRoundKg);
    s.explosiveKg = card.value("explosive_kg", s.explosiveKg);
    s.dispersionRad = card.value("dispersion_rad", s.dispersionRad);
    s.dragCd = card.value("drag_cd", s.dragCd);
    s.elevationRad = card.value("elevation_rad", s.elevationRad);
    s.capacity = static_cast<int>(std::lround(card.value("capacity", static_cast<double>(s.capacity))));
    s.maxFlightTimeS = card.value("self_destruct_s", s.maxFlightTimeS);

    // Resolve single-mount barrel count & steel barrel thermal mass (card-authored or factual published hardware).
    const double cardBarrels = card.value("barrels", 0.0);
    const double cardBarrelMass = card.value("barrel_mass_kg", 0.0);
    if (cardBarrels >= 1.0) {
        s.barrels = static_cast<int>(std::lround(cardBarrels));
    } else if (card.id == "gau-8a") {
        s.barrels = 7;
    } else if (card.id == "m61a1" || card.id == "m61a2") {
        s.barrels = 6;
    } else if (card.id == "gau-22a") {
        s.barrels = 4;
    } else if (card.id == "gsh-30-2" || card.id == "gsh-23") {
        s.barrels = 2;
    } else if (card.id == "gsh-30-1" || card.id == "bk-27" || card.id == "defa-554" ||
               card.id == "giat-30m791" || card.id == "m60d") {
        s.barrels = 1;
    } else {
        s.barrels = (s.rateOfFireRpm >= 4500.0) ? 6 : ((s.rateOfFireRpm >= 2800.0) ? 4 : 1);
    }

    if (cardBarrelMass > 0.5) {
        s.barrelMassKg = cardBarrelMass;
    } else if (card.id == "gau-8a") {
        s.barrelMassKg = 105.0; // 7 heavy 2.3 m 30 mm rotary barrels + cluster thermal sink
    } else if (card.id == "m61a1" || card.id == "m61a2") {
        s.barrelMassKg = 28.0; // 6 x 1.52 m 20 mm rotary barrels + clamp/breech thermal sink
    } else if (card.id == "gau-22a") {
        s.barrelMassKg = 24.0; // 4 x 25 mm rotary barrels + clamp thermal sink
    } else if (card.id == "gsh-30-1") {
        s.barrelMassKg = 22.0; // Single 30 mm barrel + evaporative water jacket equivalent thermal sink
    } else if (card.id == "gsh-30-2") {
        s.barrelMassKg = 24.0; // Twin 30 mm barrels
    } else if (card.id == "gsh-23") {
        s.barrelMassKg = 15.0; // Twin 23 mm barrels
    } else if (card.id == "bk-27" || card.id == "defa-554" || card.id == "giat-30m791") {
        s.barrelMassKg = 17.0; // Heavy single-barrel 27-30 mm revolver cannon
    } else if (card.id == "m60d") {
        s.barrelMassKg = 3.8; // 7.62 mm air-cooled barrel
    } else {
        const double calScale = (s.calibreM / 0.020) * (s.calibreM / 0.020);
        s.barrelMassKg = std::max(2.5, static_cast<double>(s.barrels) * 4.5 * calScale);
    }

    // Scale per-mount cyclic rate, magazine capacity, barrel count and thermal mass by installed gun mount count.
    s.rateOfFireRpm *= static_cast<double>(n);
    s.capacity *= n;
    s.barrels *= n;
    s.barrelMassKg *= static_cast<double>(n);
    return s;
}

std::unique_ptr<Model> makeGun(const Card& card, std::uint16_t count) {
    if (card.family != Family::Gun) return nullptr;
    return std::make_unique<GunModel>(specOf(card, count));
}

} // namespace fsim::ms::gun
