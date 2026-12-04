#include "ReceiverConfiguration.h"
#include "simulation/mission_systems/components/implementations/seeker/ThermalImageReceiverV1.h"
#include "simulation/mission_systems/components/implementations/seeker/ThermalDualBandReceiverV1.h"
#include "simulation/mission_systems/components/implementations/seeker/ThermalReticleReceiverV1.h"
#include "simulation/mission_systems/components/implementations/seeker/RadioReceiverV1.h"
#include "contracts/equipment/EquipmentModels.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace fsim::ms::components {
namespace {

struct ThermalFieldSpec {
    const char* suffix;
    const char* unit;
    double ThermalImageConfigV1::*member;
};

constexpr ThermalFieldSpec kThermalDetectorFields[] = {
    {"pixel_pitch_rad", "rad", &ThermalImageConfigV1::pixelPitchRad},
    {"psf_sigma_rad", "rad", &ThermalImageConfigV1::psfSigmaRad},
    {"aperture_area_m2", "m^2", &ThermalImageConfigV1::apertureAreaM2},
    {"optical_transmission", "1", &ThermalImageConfigV1::opticalTransmission},
    {"quantum_efficiency", "1", &ThermalImageConfigV1::quantumEfficiency},
    {"effective_wavelength_m", "m", &ThermalImageConfigV1::effectiveWavelengthM},
    {"integration_s", "s", &ThermalImageConfigV1::integrationTimeS},
    {"pixel_response_s", "s", &ThermalImageConfigV1::pixelResponseTimeS},
    {"read_noise_electrons", "electron", &ThermalImageConfigV1::readNoiseElectrons},
    {"dark_current_electrons_s", "electron/s", &ThermalImageConfigV1::darkCurrentElectronsS},
    {"full_well_electrons", "electron", &ThermalImageConfigV1::fullWellElectrons},
    {"detection_sigma", "1", &ThermalImageConfigV1::detectionSigma},
    {"background_radius_pixels", "1", &ThermalImageConfigV1::backgroundRadiusPixels},
    {"minimum_feature_pixels", "1", &ThermalImageConfigV1::minimumFeaturePixels},
    {"association_gate_rad", "rad", &ThermalImageConfigV1::associationGateRad},
};

struct SceneFieldSpec {
    const char* role;
    const char* unit;
    double ReceiverScenePolicy::*member;
};

constexpr SceneFieldSpec kThermalSceneFields[] = {
    {"scene_sky_temperature_k", "K", &ReceiverScenePolicy::skyTemperatureK},
    {"scene_ground_temperature_k", "K", &ReceiverScenePolicy::groundTemperatureK},
    {"scene_body_emissivity", "1", &ReceiverScenePolicy::bodyEmissivity},
    {"scene_skin_recovery_factor", "1", &ReceiverScenePolicy::skinRecoveryFactor},
    {"scene_engine_heat_fraction", "1", &ReceiverScenePolicy::engineHeatFraction},
    {"scene_exhaust_emissivity", "1", &ReceiverScenePolicy::exhaustEmissivity},
    {"scene_exhaust_area_scale", "1", &ReceiverScenePolicy::exhaustAreaScale},
    {"scene_flare_temperature_k", "K", &ReceiverScenePolicy::flareTemperatureK},
    {"scene_flare_emissivity", "1", &ReceiverScenePolicy::flareEmissivity},
    {"scene_flare_initial_radius_m", "m", &ReceiverScenePolicy::flareInitialRadiusM},
    {"scene_flare_expansion_m_s", "m/s", &ReceiverScenePolicy::flareExpansionMs},
    {"scene_flare_cooling_s", "s", &ReceiverScenePolicy::flareCoolingS},
};

bool validThermalScene(const ReceiverScenePolicy& s) noexcept {
    return s.skyTemperatureK > 0 && s.groundTemperatureK > 0 && s.flareTemperatureK > 0 &&
           s.skyTemperatureK <= 5000 && s.groundTemperatureK <= 5000 && s.flareTemperatureK <= 5000 &&
           s.bodyEmissivity > 0 && s.bodyEmissivity <= 1 &&
           s.exhaustEmissivity > 0 && s.exhaustEmissivity <= 1 &&
           s.flareEmissivity > 0 && s.flareEmissivity <= 1 &&
           s.skinRecoveryFactor > 0 && s.skinRecoveryFactor <= 1 &&
           s.engineHeatFraction > 0 && s.engineHeatFraction <= 1 &&
           s.exhaustAreaScale > 0 && s.exhaustAreaScale <= 1 &&
           s.flareInitialRadiusM > 0 && s.flareExpansionMs > 0 && s.flareCoolingS > 0;
}

class DescriptorReader {
public:
    DescriptorReader(const DescriptorV1& source, DescriptorV1& normalized, std::string& error)
        : source_(source), normalized_(normalized), error_(error) {}

    void requireBinding(const char* name, const char* expected, bool erase = true) {
        const auto at = normalized_.bindings.find(name);
        if (at == normalized_.bindings.end() || at->second != expected)
            throw std::runtime_error(std::string("physical receiver needs ") + name + "=" + expected);
        if (erase) normalized_.bindings.erase(at);
    }

    double number(const std::string& role, const char* unit, bool erase = true) {
        double value = 0;
        if (!parameterV1(source_, role.c_str(), unit, value, error_)) throw std::runtime_error(error_);
        const auto& p = source_.parameters.at(role);
        if (!std::isfinite(value) || !std::isfinite(p.uncertainty) || p.uncertainty <= 0)
            throw std::runtime_error("physical receiver needs explicit finite uncertainty: " + role);
        if (erase) {
            normalized_.parameters.erase(role);
            normalized_.parameterRefs.erase(role);
        }
        return value;
    }

    unsigned integer(const std::string& role, double minValue = 0) {
        const double value = number(role, "1");
        if (value < minValue || value > 100000 || value != std::floor(value))
            throw std::runtime_error("physical receiver requires bounded integer: " + role);
        return static_cast<unsigned>(value);
    }

    void readThermalDetector(ThermalImageConfigV1& c, const std::string& prefix, double minInteger = 0) {
        c.version = 1;
        c.width = integer(prefix + "image_width", minInteger);
        c.height = integer(prefix + "image_height", minInteger);
        c.adcBits = integer(prefix + "adc_bits", minInteger);
        c.exposureSamples = integer(prefix + "exposure_samples", minInteger);
        for (const auto& field : kThermalDetectorFields)
            c.*field.member = number(prefix + field.suffix, field.unit);
    }

    void readThermalScene(ReceiverScenePolicy& s) {
        s.lowUm = number("ir_band_low_um", "um", false);
        s.highUm = number("ir_band_high_um", "um", false);
        s.extinctionPerM = number("ir_extinction_m_1", "1/m", false);
        for (const auto& field : kThermalSceneFields)
            s.*field.member = number(field.role, field.unit);
    }

private:
    const DescriptorV1& source_;
    DescriptorV1& normalized_;
    std::string& error_;
};

} // namespace

bool parseReceiverConfiguration(const DescriptorV1& descriptor, DescriptorV1& scalar,
                                ReceiverConfiguration& output, std::string& error) {
    try {
        auto normalized = descriptor;
        if (const auto* model = equipment::component(normalized.implementationId)) {
            if (model->kind != normalized.kind) {
                error = "named receiver has the wrong component role";
                return false;
            }
            normalized.implementationId = std::string(model->mechanismId);
        }

        const auto selection = normalized.bindings.find("receiver_model");
        if (selection == normalized.bindings.end()) {
            scalar = std::move(normalized);
            output = {};
            return true;
        }
        const std::string receiverModel = selection->second;
        normalized.bindings.erase(selection);

        ReceiverConfiguration next;
        DescriptorReader reader(descriptor, normalized, error);

        if (receiverModel == "thermal_conscan_reticle.v1") {
            if (normalized.kind != "seeker" || normalized.implementationId != "fsim.seeker.nonimaging_ir.v3" ||
                normalized.configurationVersion != 1 || normalized.availability != AvailabilityV1::Available)
                throw std::runtime_error("reticle requires an available finite nonimaging IR seeker");
            reader.requireBinding("mode", "infrared", false);
            reader.requireBinding("navigation_frame", "strapdown_body_ecef.v1");
            reader.requireBinding("reticle_pattern", "stationary_radial_spokes.v1");
            reader.requireBinding("reticle_design", "blur_response_limited.v1");

            auto& reticle = next.reticle.emplace();
            auto& policy = reticle.policy;
            policy.version = 1;
            reader.readThermalDetector(policy.detector, "receiver_", 1);
            reader.readThermalScene(reticle.scene);
            policy.periods = reader.integer("receiver_reticle_periods", 1);
            policy.samplesPerScan = reader.integer("receiver_reticle_samples_per_scan", 1);
            policy.spatialSamples = reader.integer("receiver_reticle_spatial_samples", 1);
            policy.scanRadiusRad = reader.number("receiver_reticle_scan_radius_rad", "rad");
            policy.stopRadiusRad = reader.number("receiver_reticle_stop_radius_rad", "rad");
            policy.frequencyHz = reader.number("receiver_reticle_frequency_hz", "Hz");

            constexpr double pi = 3.14159265358979323846;
            const auto& c = policy.detector;
            const auto& s = reticle.scene;
            const double stop = .5 * std::min(c.width, c.height) * c.pixelPitchRad;
            const double radius = .5 * stop;
            const double periods = std::max(1., std::floor(pi * radius / (8 * c.psfSigmaRad)));
            if (!ThermalReticleReceiverV1::validConfig(policy) ||
                policy.stopRadiusRad != stop || policy.scanRadiusRad != radius || policy.periods != periods ||
                policy.frequencyHz != 1 / (2 * pi * policy.periods * c.pixelResponseTimeS) ||
                s.lowUm <= 0 || s.highUm <= s.lowUm || s.extinctionPerM < 0 || !validThermalScene(s))
                throw std::runtime_error("reticle physical/design policy outside declared domain");

            scalar = std::move(normalized);
            output = std::move(next);
            return true;
        }

        reader.requireBinding("navigation_frame", "strapdown_body_ecef.v1");
        const auto mode = normalized.bindings.find("mode");
        if (normalized.configurationVersion != 1 || normalized.availability != AvailabilityV1::Available ||
            mode == normalized.bindings.end() || normalized.implementationId.size() < 3 ||
            normalized.implementationId.substr(normalized.implementationId.size() - 3) != ".v3")
            throw std::runtime_error("physical receiver requires an available finite V3 descriptor");

        if (receiverModel == "thermal_image.v1" || receiverModel == "thermal_quadrant.v1" ||
            receiverModel == "thermal_dual_image.v1") {
            const bool dualBand = receiverModel == "thermal_dual_image.v1";
            const bool image = dualBand || receiverModel == "thermal_image.v1";
            if (mode->second != (image ? "imaging_infrared" : "infrared"))
                throw std::runtime_error("thermal receiver family mismatch");
            next.kind = image ? PhysicalReceiverKind::Image : PhysicalReceiverKind::Quadrant;
            reader.readThermalDetector(next.thermal, "receiver_");
            reader.readThermalScene(next.scene);
            if (!ThermalImageReceiverV1::validConfig(next.thermal) || !validThermalScene(next.scene))
                throw std::runtime_error("physical thermal/scene policy outside admitted domain");

            if (dualBand) {
                ThermalDualBandConfigV1 dual;
                dual.version = 1;
                dual.channels[0] = next.thermal;
                reader.readThermalDetector(dual.channels[1], "receiver_band2_");
                const double low = reader.number("ir_band2_low_um", "um");
                const double high = reader.number("ir_band2_high_um", "um");
                const double extinction = reader.number("ir_band2_extinction_m_1", "1/m");
                dual.angularPairGateRad = reader.number("receiver_dual_pair_gate_rad", "rad");
                dual.logRatioGate = reader.number("receiver_dual_log_ratio_gate", "1");
                dual.spectralMemoryS = reader.number("receiver_dual_spectral_memory_s", "s");
                const auto& c2 = dual.channels[1];
                if (!ThermalDualBandReceiverV1::validConfig(dual) || low <= 0 || high <= low || high > 1000 ||
                    extinction < 0 || extinction > 1 || next.scene.lowUm <= 0 || next.scene.highUm <= next.scene.lowUm ||
                    (low == next.scene.lowUm && high == next.scene.highUm) ||
                    c2.effectiveWavelengthM < low * 1e-6 || c2.effectiveWavelengthM > high * 1e-6 ||
                    dual.channels[0].effectiveWavelengthM < next.scene.lowUm * 1e-6 ||
                    dual.channels[0].effectiveWavelengthM > next.scene.highUm * 1e-6)
                    throw std::runtime_error("dual thermal band/receiver policy outside admitted domain");
                next.dual = dual;
                next.secondBandScene = next.scene;
                next.secondBandScene->lowUm = low;
                next.secondBandScene->highUm = high;
                next.secondBandScene->extinctionPerM = extinction;
            }
        } else if (receiverModel == "rf_signal.v1") {
            if (mode->second != "active_radar" && mode->second != "semi_active_radar")
                throw std::runtime_error("radio receiver family mismatch");
            next.kind = PhysicalReceiverKind::Radio;
            auto& c = next.radio;
            c.version = 1;
            reader.requireBinding("rf_aperture", "circular_uniform.v1");
            reader.requireBinding("rf_waveform", "medium_prf.v1");
            c.frequencyHz = reader.number("frequency_hz", "Hz", false);
            c.temperatureK = reader.number("temperature_k", "K", false);
            c.noiseFigureDb = reader.number("noise_figure_db", "dB", false);
            c.systemLossDb = reader.number("system_loss_db", "dB", false);
            c.transmitAveragePowerW = reader.number("emitter_power_w", "W", false);
            c.temporalMemoryS = reader.number("track_memory_s", "s", false);
            c.aperture.shape = rf::ApertureShape::Circular;
            c.aperture.taper = rf::Taper::Uniform;
            c.aperture.electronic = false;
            c.aperture.widthM = reader.number("receiver_rf_aperture_width_m", "m");
            c.aperture.heightM = reader.number("receiver_rf_aperture_height_m", "m");
            c.aperture.efficiency = reader.number("receiver_rf_aperture_efficiency", "1");
            c.aperture.pedestal = reader.number("receiver_rf_aperture_pedestal", "1");
            c.aperture.peakGainDbi = reader.number("receiver_rf_aperture_peak_gain_dbi", "dBi");
            c.aperture.floorDbi = reader.number("receiver_rf_aperture_floor_dbi", "dBi");
            c.aperture.backDbi = reader.number("receiver_rf_aperture_back_dbi", "dBi");
            c.aperture.taylorSidelobeDb = reader.number("receiver_rf_taylor_sidelobe_db", "dB");
            c.aperture.taylorNbar = static_cast<int>(reader.integer("receiver_rf_taylor_nbar"));
            c.aperture.scanExponent = reader.number("receiver_rf_scan_exponent", "1");
            const double dwell = reader.number("receiver_rf_dwell_s", "s");
            const double gate = reader.number("receiver_rf_gate_m", "m");
            const double duty = reader.number("receiver_rf_duty", "1");
            c.observationWindowS = dwell;
            const unsigned prfs = reader.integer("receiver_rf_prfs");
            const unsigned m = reader.integer("receiver_rf_coincidence_m");
            if (dwell <= 0 || dwell > .25 || gate <= 0 || duty <= 0 || duty >= 1 || prfs < 1 || prfs > 5 || m < 1 || m > prfs)
                throw std::runtime_error("invalid explicit RF waveform design");
            c.waveform = radar::signal::mediumPrf(c.frequencyHz, dwell, static_cast<int>(prfs), static_cast<int>(m), gate, duty);
            c.bandwidthHz = 299792458. / (2 * gate);
            c.processing.pfaInterval = reader.number("receiver_rf_pfa_interval", "1");
            c.processing.cfarCells = static_cast<int>(reader.integer("receiver_rf_cfar_cells"));
            c.processing.cfarGuard = static_cast<int>(reader.integer("receiver_rf_cfar_guard"));
            c.processing.coincidence = static_cast<int>(reader.integer("receiver_rf_coincidence_cells"));
            c.processing.rangeScaleM = reader.number("receiver_rf_range_m", "m");
            c.processing.minRateMs = reader.number("receiver_rf_min_rate_m_s", "m/s");
            c.processing.maxRateMs = reader.number("receiver_rf_max_rate_m_s", "m/s");
            c.processing.notchMs = reader.number("receiver_rf_notch_m_s", "m/s");
            c.processing.knownNoiseThreshold = false;
            c.processing.reportAmbiguities = true;
            c.processing.velocityOnly = false;
            c.monopulseSlope = reader.number("receiver_rf_monopulse_slope", "1");
            c.clutterRateSigmaMs = reader.number("receiver_rf_clutter_sigma_m_s", "m/s");
            c.associationGateRad = reader.number("receiver_rf_association_gate_rad", "rad");

            auto& s = next.scene;
            s.groundSigma0Land = reader.number("scene_ground_sigma0_land", "1");
            s.groundSigma0Sea = reader.number("scene_ground_sigma0_sea", "1");
            s.groundGrazingExponent = reader.number("scene_ground_grazing_exponent", "1");
            s.groundRangeM = reader.number("scene_ground_range_m", "m");
            s.groundRangeBands = reader.integer("scene_ground_range_bands");
            s.groundAzimuthSamples = reader.integer("scene_ground_azimuth_samples");
            if (!RadioReceiverV1::validConfig(c) || s.groundSigma0Land <= 0 || s.groundSigma0Sea <= 0 ||
                s.groundGrazingExponent <= 0 || s.groundRangeM <= 0 ||
                !s.groundRangeBands || !s.groundAzimuthSamples || s.groundRangeBands > 512 || s.groundAzimuthSamples > 512 ||
                s.groundRangeBands * s.groundAzimuthSamples > 512)
                throw std::runtime_error("physical RF/scene policy outside admitted domain");
        } else {
            throw std::runtime_error("unknown explicit physical receiver model");
        }

        scalar = std::move(normalized);
        output = std::move(next);
        return true;
    } catch (const std::exception& failure) {
        error = failure.what();
        return false;
    }
}

} // namespace fsim::ms::components
