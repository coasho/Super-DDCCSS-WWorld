#include "applications/viewer/ScenarioLoader.h"

#include "applications/viewer/DemoLink.h"
#include "applications/viewer/DemoSessionSource.h"
#include "applications/viewer/LiveMirrorSessionSource.h"
#include "contracts/recording/RecordingFormat.h"
#include "foundation/core/Json.h"
#include "foundation/core/Log.h"
#include "foundation/platform/Paths.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <set>
#include <string_view>
#include <unordered_map>

namespace fsim::app {

namespace {

bool directoryHasExtension(const std::filesystem::path& dir, std::string_view ext) {
    std::error_code ec;
    if (dir.empty() || !std::filesystem::is_directory(dir, ec)) return false;
    for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
        if (entry.is_regular_file(ec) && entry.path().extension() == ext) return true;
    }
    return false;
}

bool directoryHasLiveScenarios(const std::filesystem::path& dir) {
    std::error_code ec;
    if (dir.empty() || !std::filesystem::is_directory(dir, ec)) return false;
    for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
        if (entry.is_directory(ec) && std::filesystem::is_regular_file(entry.path() / "scenario.py", ec)) return true;
    }
    return false;
}

std::string formatNumber(double v) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.17g", v);
    return std::string(buf);
}

std::string toLowerAscii(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char ch : s) {
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
    return out;
}

std::string toUpperAscii(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char ch : s) {
        out.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(ch))));
    }
    return out;
}

std::string stripJsbsimPrefix(std::string_view type) {
    std::string low = toLowerAscii(type);
    const std::size_t colon = low.find(':');
    if (colon != std::string::npos) {
        low = low.substr(colon + 1);
    }
    while (!low.empty() && std::isspace(static_cast<unsigned char>(low.front()))) low.erase(low.begin());
    while (!low.empty() && std::isspace(static_cast<unsigned char>(low.back()))) low.pop_back();
    return low;
}

std::string normalizeAircraftType(std::string_view raw) {
    const std::string shortId = stripJsbsimPrefix(raw);
    return shortId.empty() ? std::string("jsbsim:fa18c") : ("jsbsim:" + shortId);
}

std::string normalizeWeatherPreset(std::string_view raw) {
    const std::string w = toLowerAscii(raw);
    if (w == "clear" || w == "few" || w == "scattered" || w == "broken" || w == "overcast" || w == "rain") {
        return w;
    }
    return "few";
}

struct WeatherEnvParams {
    double cloudCover = 0.20;
    double cloudBaseM = 2400.0;
    double visibilityM = 45000.0;
    double precipitation = 0.0;
};

WeatherEnvParams weatherParamsForPreset(std::string_view preset) noexcept {
    if (preset == "clear")     return {0.00, 3500.0, 50000.0, 0.0};
    if (preset == "few")       return {0.20, 2400.0, 45000.0, 0.0};
    if (preset == "scattered") return {0.40, 1800.0, 38000.0, 0.0};
    if (preset == "broken")    return {0.70, 1200.0, 25000.0, 0.0};
    if (preset == "overcast")  return {0.95,  900.0, 16000.0, 0.1};
    if (preset == "rain")      return {1.00,  600.0,  8000.0, 0.8};
    return {0.20, 2400.0, 45000.0, 0.0};
}

std::string formatCoordTag(double latDeg, double lonDeg) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.1f°%c %.1f°%c",
                  std::abs(latDeg), latDeg >= 0.0 ? 'N' : 'S',
                  std::abs(lonDeg), lonDeg >= 0.0 ? 'E' : 'W');
    return std::string(buf);
}

std::string firstUtf8Sentence(const std::string& text, std::size_t maxBytes = 120u) {
    if (text.empty()) return {};
    const std::string delims[] = {"。", "；", ". ", "; "};
    std::size_t cut = std::string::npos;
    for (const auto& d : delims) {
        const std::size_t pos = text.find(d);
        if (pos != std::string::npos && (cut == std::string::npos || pos < cut)) {
            cut = pos;
        }
    }
    std::string s = (cut != std::string::npos && cut > 0u) ? text.substr(0, cut) : text;
    if (s.size() > maxBytes) {
        s.resize(maxBytes);
        while (!s.empty() && (static_cast<unsigned char>(s.back()) & 0xC0u) == 0x80u) {
            s.pop_back();
        }
        if (!s.empty() && (static_cast<unsigned char>(s.back()) & 0x80u) != 0u) {
            s.pop_back();
        }
    }
    return s;
}

std::string inferCategory(const ScenarioMetadata& meta) {
    if (meta.hasCarriers || meta.categoryZh.find("航母") != std::string::npos ||
        meta.categoryZh.find("舰载") != std::string::npos) {
        return "carrier";
    }
    if (meta.id.find("tanker") != std::string::npos || meta.id.find("refuel") != std::string::npos ||
        meta.titleZh.find("加油") != std::string::npos) {
        return "refuel";
    }
    if (meta.id.find("free_flight") != std::string::npos || meta.id.find("freeflight") != std::string::npos ||
        meta.categoryZh.find("自由") != std::string::npos) {
        return "freeflight";
    }
    if (meta.id.find("rcs") != std::string::npos || meta.categoryZh.find("工程") != std::string::npos ||
        meta.categoryZh.find("特情") != std::string::npos) {
        return "special";
    }
    return "combat";
}

void shipLocalToGeodeticDeg(double shipLatDeg, double shipLonDeg, double shipHdgDeg,
                            double localX, double localY, double altAboveWaterM,
                            double& outLatDeg, double& outLonDeg, double& outAltM) noexcept {
    const double hdgRad = shipHdgDeg * effects::carrier_math::kDegToRad;
    const double ch = std::cos(hdgRad);
    const double sh = std::sin(hdgRad);
    const double dN = localX * ch - localY * sh;
    const double dE = localX * sh + localY * ch;
    const double latRad = shipLatDeg * effects::carrier_math::kDegToRad;
    const double cLat = std::max(std::cos(latRad), 1e-6);
    outLatDeg = shipLatDeg + (dN / effects::carrier_math::kEarthMeanR) * effects::carrier_math::kRadToDeg;
    outLonDeg = shipLonDeg + (dE / (effects::carrier_math::kEarthMeanR * cLat)) * effects::carrier_math::kRadToDeg;
    outAltM = altAboveWaterM;
}

void offsetGeodeticDeg(double latDeg, double lonDeg, double bearingDeg, double distM,
                       double& outLatDeg, double& outLonDeg) noexcept {
    const double brgRad = bearingDeg * effects::carrier_math::kDegToRad;
    const double dN = distM * std::cos(brgRad);
    const double dE = distM * std::sin(brgRad);
    const double latRad = latDeg * effects::carrier_math::kDegToRad;
    const double cLat = std::max(std::cos(latRad), 1e-6);
    outLatDeg = latDeg + (dN / effects::carrier_math::kEarthMeanR) * effects::carrier_math::kRadToDeg;
    outLonDeg = lonDeg + (dE / (effects::carrier_math::kEarthMeanR * cLat)) * effects::carrier_math::kRadToDeg;
}

double wrapDeg360(double deg) noexcept {
    double d = std::fmod(deg, 360.0);
    if (d < 0.0) d += 360.0;
    return d;
}

double gearOffsetForAircraft(std::string_view acId) noexcept {
    if (acId == "su27s" || acId == "su57" || acId == "j20a") return 2.2;
    if (acId == "kc135r" || acId == "kc46a" || acId == "e7a" || acId == "e3g" ||
        acId == "b52h" || acId == "c17a" || acId == "rc135w" || acId == "ec130h") {
        return 3.2;
    }
    return 2.1;
}

bool isLargeNonCarrierAirframe(std::string_view acId) noexcept {
    return acId == "kc135r" || acId == "kc46a" || acId == "e7a" || acId == "e3g" ||
           acId == "b52h" || acId == "c17a" || acId == "c130j" || acId == "rc135w" ||
           acId == "ec130h" || acId == "h6k";
}

bool isHeavyStobarFighter(std::string_view acId) noexcept {
    return acId == "j20a" || acId == "f15c" || acId == "f22a" || acId == "su57";
}

bool isEasternAirframe(std::string_view acId) noexcept {
    return acId == "su27s" || acId == "su57" || acId == "mig29a" || acId == "su25" ||
           acId == "j20a" || acId == "j10a" || acId == "h6k";
}

std::string aircraftLabelZh(std::string_view acId) {
    if (acId == "su27s")      return "Su-27S 侧卫";
    if (acId == "fa18c")      return "F/A-18C 大黄蜂";
    if (acId == "ea18g")      return "EA-18G 咆哮者";
    if (acId == "rafale")     return "阵风 Rafale";
    if (acId == "j20a")       return "歼-20A 威龙";
    if (acId == "j10a")       return "歼-10A 猛龙";
    if (acId == "f35a")       return "F-35A 闪电II";
    if (acId == "f22a")       return "F-22A 猛禽";
    if (acId == "f15c")       return "F-15C 鹰";
    if (acId == "f16c")       return "F-16C 战隼";
    if (acId == "mig29a")     return "MiG-29A 支点";
    if (acId == "su57")       return "Su-57 重罪犯";
    if (acId == "typhoon")    return "台风 Typhoon";
    if (acId == "gripen")     return "鹰狮 Gripen";
    if (acId == "mirage2000") return "幻影 2000";
    if (acId == "a10c")       return "A-10C 雷电II";
    if (acId == "kc135r")     return "KC-135R 硬管加油机";
    if (acId == "kc46a")      return "KC-46A 软管加油机";
    if (acId == "e7a")        return "E-7A 楔尾预警机";
    if (acId == "e3g")        return "E-3G 望楼预警机";
    if (acId == "b52h")       return "B-52H 战略轰炸机";
    if (acId == "c17a")       return "C-17A 环球霸王";
    return toUpperAscii(acId);
}

std::pair<std::string, std::string> combatLoadoutForAircraft(std::string_view acId) {
    if (acId == "j20a") return {"internal air-to-air", "pl-15"};
    if (acId == "j10a") return {"air-to-air", "pl-15"};
    if (acId == "su57") return {"internal air-to-air", "r-77m"};
    if (acId == "su27s" || acId == "mig29a") return {"air-to-air", "r-77m"};
    if (acId == "rafale" || acId == "typhoon" || acId == "gripen") return {"air-to-air", "meteor"};
    if (acId == "mirage2000") return {"air-to-air", "mica-em"};
    if (acId == "f22a" || acId == "f35a") return {"internal air-to-air", "aim-120d"};
    if (acId == "f15c" || acId == "f16c" || acId == "fa18c") return {"air superiority", "aim-120c"};
    if (acId == "ea18g") return {"self-protection", "aim-120c"};
    if (acId == "a10c") return {"air-to-air", "aim-9m"};
    return {"", ""};
}

struct TheaterPreset {
    std::string id;
    bool hasCarrier = false;
    bool isPlan = false;
    effects::CarrierClass carrierClass = effects::CarrierClass::Type003FujianCv18;
    std::string carrierSpecId;
    std::string carrierName;
    std::string primaryCarrierClass;
    std::string side = "blue";
    std::string titleZh;
    std::string theatreNameEn;
    std::string locationLabel;
    double latDeg = 37.60;
    double lonDeg = -122.55;
    double headingDeg = 90.0;
    double carrierSpeedMs = 12.0;
};

TheaterPreset resolveTheaterPreset(std::string_view rawTheaterId) {
    const std::string key = toUpperAscii(rawTheaterId);
    if (key == "CV-16" || key == "CV16" || key == "LIAONING" || key == "16" || key == "001") {
        return {
            "CV-16", true, true, effects::CarrierClass::Type001LiaoningCv16,
            "cv-16", "CV-16 Liaoning", "CV-16", "red",
            "001型 辽宁舰 (CV-16)", "South China Sea CV-16 Liaoning Area",
            "南海训练海区 · 22.0°N 115.0°E", 22.0000, 115.0000, 0.0, 13.0
        };
    }
    if (key == "CV-17" || key == "CV17" || key == "SHANDONG" || key == "17" || key == "002") {
        return {
            "CV-17", true, true, effects::CarrierClass::Type002ShandongCv17,
            "cv-17", "CV-17 Shandong", "CV-17", "red",
            "002型 山东舰 (CV-17)", "South China Sea CV-17 Shandong Area",
            "南海训练海区 · 22.0°N 115.0°E", 22.0000, 115.0000, 0.0, 13.0
        };
    }
    if (key == "CV-18" || key == "CV18" || key == "FUJIAN" || key == "18" || key == "003") {
        return {
            "CV-18", true, true, effects::CarrierClass::Type003FujianCv18,
            "cv-18", "CV-18 Fujian", "CV-18", "red",
            "003型 福建舰 (CV-18)", "South China Sea CV-18 Fujian Area",
            "南海训练海区 · 22.0°N 115.0°E", 22.0000, 115.0000, 0.0, 13.0
        };
    }
    if (key == "CVN-78" || key == "CVN78" || key == "FORD" || key == "78") {
        return {
            "CVN-78", true, false, effects::CarrierClass::FordCvn78,
            "cvn-78", "CVN-78 Gerald R. Ford", "CVN-78", "blue",
            "福特级 福特号 (CVN-78)", "Eastern Pacific CVN-78 Operating Area",
            "东太平洋海区 · 37.4°N 123.2°W", 37.3500, -123.1500, 300.0, 12.0
        };
    }
    if (key == "CVN-76" || key == "CVN76" || key == "REAGAN" || key == "76") {
        return {
            "CVN-76", true, false, effects::CarrierClass::NimitzReaganCvn76,
            "cvn-76", "CVN-76 Ronald Reagan", "CVN-76", "blue",
            "尼米兹级 里根号 (CVN-76)", "Eastern Pacific CVN-76 Operating Area",
            "东太平洋海区 · 37.4°N 123.2°W", 37.3500, -123.1500, 300.0, 12.0
        };
    }
    if (key == "CVN-68" || key == "CVN68" || key == "NIMITZ" || key == "68") {
        return {
            "CVN-68", true, false, effects::CarrierClass::NimitzCvn68,
            "cvn-68", "CVN-68 Nimitz", "CVN-68", "blue",
            "尼米兹级 尼米兹号 (CVN-68)", "Eastern Pacific CVN-68 Operating Area",
            "东太平洋海区 · 37.4°N 123.2°W", 37.3500, -123.1500, 300.0, 12.0
        };
    }
    if (key == "KSFO" || key == "KSFO_28R" || key == "SFO") {
        return {
            "KSFO", false, false, effects::CarrierClass::FordCvn78,
            "", "", "", "blue",
            "旧金山国际机场 28R (KSFO)", "San Francisco International Airport RWY 28R",
            "旧金山国际机场 · 37.6°N 122.4°W", 37.613538, -122.357160, 297.90, 0.0
        };
    }
    return {
        "OPEN_SKY", false, false, effects::CarrierClass::FordCvn78,
        "", "", "", "blue",
        "高空自由与空战训练区", "Pacific High-Altitude Tactical Training Range",
        "加州近海训练空域 · 37.6°N 122.6°W", 37.6000, -122.5500, 90.0, 0.0
    };
}

bool seekRelative64(std::FILE* f, std::int64_t offset) noexcept {
#ifdef _WIN32
    return _fseeki64(f, offset, SEEK_CUR) == 0;
#else
    return fseeko(f, static_cast<off_t>(offset), SEEK_CUR) == 0;
#endif
}

struct FsrecProbeSummary {
    bool valid = false;
    double durationS = 0.0;
    std::size_t entityCount = 0;
    bool hasOrigin = false;
    double originLatDeg = 37.62;
    double originLonDeg = -122.38;
};

FsrecProbeSummary probeFsrecSummary(const std::filesystem::path& fsrecPath) {
    FsrecProbeSummary out{};
#ifdef _WIN32
    std::FILE* f = _wfopen(fsrecPath.wstring().c_str(), L"rb");
#else
    std::FILE* f = std::fopen(fsrecPath.string().c_str(), "rb");
#endif
    if (!f) return out;

    char magic[5]{};
    std::uint8_t version = 0;
    ipc::RecordingHeader header{};
    if (std::fread(magic, 1, 5, f) != 5 || std::memcmp(magic, ipc::kRecordingMagic, 5) != 0 ||
        std::fread(&version, 1, 1, f) != 1 || version < 1 || version > ipc::kRecordingVersion ||
        std::fread(&header, sizeof(header), 1, f) != 1) {
        std::fclose(f);
        return out;
    }

    std::size_t sampleBytes = sizeof(ipc::VehicleSample);
    if (version == 1) {
        constexpr std::size_t kStateV1 = offsetof(sim::VehicleState, engineRpm);
        constexpr std::size_t kSampleV5 = offsetof(ipc::VehicleSample, derived) + ipc::kDerivedCountV7 * sizeof(double);
        constexpr std::size_t kRest = kSampleV5 - offsetof(ipc::VehicleSample, inputs);
        constexpr std::size_t kOldInputs =
            (kStateV1 + alignof(sim::ControlInputs) - 1u) / alignof(sim::ControlInputs) * alignof(sim::ControlInputs);
        sampleBytes = kOldInputs + kRest;
    } else if (version < 6) {
        sampleBytes = offsetof(ipc::VehicleSample, derived) + ipc::kDerivedCountV7 * sizeof(double);
    } else if (version == 6) {
        sampleBytes = offsetof(ipc::VehicleSample, derived) + ipc::kDerivedCountV8 * sizeof(double);
    }

    std::set<std::uint32_t> aliveSlots;
    bool hasFirstT = false;
    double firstT = 0.0;
    double lastT = 0.0;

    for (;;) {
        std::uint8_t kind = 0;
        if (std::fread(&kind, 1, 1, f) != 1) break;
        if (kind == 'T') {
            std::uint32_t slot = 0;
            ipc::RecordedVehicle row{};
            if (std::fread(&slot, sizeof(slot), 1, f) != 1 || std::fread(&row, sizeof(row), 1, f) != 1) break;
            if (row.alive != 0u) {
                aliveSlots.insert(slot);
                if (!out.hasOrigin && std::isfinite(row.initialLatitudeDeg) && std::isfinite(row.initialLongitudeDeg) &&
                    (std::abs(row.initialLatitudeDeg) > 1e-4 || std::abs(row.initialLongitudeDeg) > 1e-4)) {
                    out.hasOrigin = true;
                    out.originLatDeg = row.initialLatitudeDeg;
                    out.originLonDeg = row.initialLongitudeDeg;
                }
            }
        } else if (kind == 'M') {
            std::uint32_t slot = 0, count = 0;
            if (std::fread(&slot, sizeof(slot), 1, f) != 1 || std::fread(&count, sizeof(count), 1, f) != 1 ||
                count > ipc::kMissionStores) {
                break;
            }
            if (count > 0u && !seekRelative64(f, static_cast<std::int64_t>(count) * static_cast<std::int64_t>(sizeof(ipc::MissionStore)))) {
                break;
            }
        } else if (kind == 'E' || kind == 'V' || kind == 'F') {
            std::uint32_t size = 0;
            if (std::fread(&size, sizeof(size), 1, f) != 1 || size > (128u * 1024u * 1024u)) break;
            if (size > 0u && !seekRelative64(f, static_cast<std::int64_t>(size))) break;
        } else if (kind == 'S') {
            ipc::RecordingSnapshotHead head{};
            if (std::fread(&head, sizeof(head), 1, f) != 1) break;
            if (std::isfinite(head.simTime)) {
                if (!hasFirstT) {
                    firstT = head.simTime;
                    hasFirstT = true;
                }
                lastT = head.simTime;
            }
            const std::int64_t skip = static_cast<std::int64_t>(head.count) *
                                      static_cast<std::int64_t>(sizeof(std::uint32_t) + sampleBytes);
            if (skip > 0 && !seekRelative64(f, skip)) break;
        } else {
            break;
        }
    }

    std::fclose(f);
    out.valid = hasFirstT || !aliveSlots.empty();
    out.durationS = hasFirstT ? std::max(0.0, lastT - firstT) : 0.0;
    out.entityCount = aliveSlots.size();
    return out;
}

std::size_t probeCarrierSidecarCount(const std::filesystem::path& fsrecPath,
                                     double* outLatDeg = nullptr,
                                     double* outLonDeg = nullptr) {
    std::error_code ec;
    std::filesystem::path sidecar = fsrecPath;
    sidecar += ".carriers.json";
    if (!std::filesystem::is_regular_file(sidecar, ec)) {
        sidecar = fsrecPath;
        sidecar.replace_extension(".carriers.json");
        if (!std::filesystem::is_regular_file(sidecar, ec)) return 0u;
    }
    try {
        std::ifstream in(sidecar, std::ios::binary);
        if (!in) return 0u;
        const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
        const core::Json doc = core::Json::parse(text, sidecar.string());
        const core::Json& frames = doc.child("frames");
        if (!frames.isArray() || frames.asArray().empty()) return 0u;
        const core::Json& cArr = frames.asArray().front().child("carriers");
        if (!cArr.isArray()) return 0u;
        if (!cArr.asArray().empty() && cArr.asArray().front().isObject()) {
            const auto& c0 = cArr.asArray().front();
            if (outLatDeg && c0.has("lat_rad")) *outLatDeg = c0.number("lat_rad", 0.0) * effects::carrier_math::kRadToDeg;
            if (outLonDeg && c0.has("lon_rad")) *outLonDeg = c0.number("lon_rad", 0.0) * effects::carrier_math::kRadToDeg;
        }
        return cArr.asArray().size();
    } catch (...) {
        return 0u;
    }
}

void applyMetaSidecarOverride(const std::filesystem::path& fsrecPath, ReplayEntry& entry) {
    std::error_code ec;
    std::filesystem::path metaPath = fsrecPath;
    metaPath.replace_extension(".meta.json");
    if (!std::filesystem::is_regular_file(metaPath, ec)) {
        metaPath = fsrecPath;
        metaPath += ".meta.json";
        if (!std::filesystem::is_regular_file(metaPath, ec)) return;
    }
    try {
        std::ifstream in(metaPath, std::ios::binary);
        if (!in) return;
        const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
        const core::Json doc = core::Json::parse(text, metaPath.string());
        if (!doc.isObject()) return;

        if (doc.has("id")) entry.id = doc.string("id", entry.id);
        if (doc.has("title_zh")) entry.titleZh = doc.string("title_zh", entry.titleZh);
        if (doc.has("subtitle_zh")) entry.subtitleZh = doc.string("subtitle_zh", entry.subtitleZh);
        if (doc.has("category")) entry.category = doc.string("category", entry.category);
        if (doc.has("duration_s")) entry.durationS = doc.number("duration_s", entry.durationS);
        if (doc.has("origin_lat_deg")) entry.originLatDeg = doc.number("origin_lat_deg", entry.originLatDeg);
        if (doc.has("origin_lon_deg")) entry.originLonDeg = doc.number("origin_lon_deg", entry.originLonDeg);
        if (doc.has("default_local_solar_hour")) {
            entry.defaultLocalSolarHour = doc.number("default_local_solar_hour", entry.defaultLocalSolarHour);
        } else if (doc.has("local_solar_hour")) {
            entry.defaultLocalSolarHour = doc.number("local_solar_hour", entry.defaultLocalSolarHour);
        }
        if (doc.has("default_weather")) {
            entry.defaultWeather = normalizeWeatherPreset(doc.string("default_weather", entry.defaultWeather));
        } else if (doc.has("weather")) {
            entry.defaultWeather = normalizeWeatherPreset(doc.string("weather", entry.defaultWeather));
        }
        if (doc.has("entity_count")) {
            entry.entityCount = static_cast<std::size_t>(std::max(0.0, doc.number("entity_count", static_cast<double>(entry.entityCount))));
        }
        if (doc.has("carrier_count")) {
            entry.carrierCount = static_cast<std::size_t>(std::max(0.0, doc.number("carrier_count", static_cast<double>(entry.carrierCount))));
        }

        const core::Json& hl = doc.child("highlights_zh");
        if (hl.isArray()) {
            entry.highlightsZh.clear();
            for (const auto& item : hl.asArray()) {
                if (item.isString() && !item.asString().empty()) entry.highlightsZh.push_back(item.asString());
            }
        }
        const core::Json& chArr = doc.child("chapters");
        if (chArr.isArray()) {
            entry.chapters.clear();
            for (const auto& ch : chArr.asArray()) {
                if (!ch.isObject()) continue;
                ReplayChapter rc{};
                rc.timeS = ch.number("time_s", ch.number("timeS", 0.0));
                rc.followSlot = static_cast<int>(ch.number("follow_slot", ch.number("followSlot", 0.0)));
                rc.labelZh = ch.string("label_zh", ch.string("labelZh", ""));
                rc.cameraDistM = ch.number("camera_dist_m", ch.number("cameraDistM", 0.0));
                rc.cameraAzDeg = ch.number("camera_az_deg", ch.number("cameraAzDeg", 148.0));
                rc.cameraElDeg = ch.number("camera_el_deg", ch.number("cameraElDeg", 14.0));
                if (!rc.labelZh.empty()) entry.chapters.push_back(std::move(rc));
            }
        }
    } catch (const std::exception& ex) {
        LOG_WARN("viewer") << "failed to parse replay meta override '" << metaPath.string() << "': " << ex.what();
    }
}

int curatedReplayPriority(std::string_view id) noexcept {
    if (id == "plan_carriers_cv16_cv17_cv18") return 0;
    if (id == "carrier_case1_trap") return 1;
    if (id == "tanker_awacs_bvr") return 2;
    if (id == "touchdown_and_midair_collision") return 3;
    return 100;
}

} // namespace

ui::ScenarioCard ScenarioMetadata::toScenarioCard() const {
    ui::ScenarioCard card{};
    card.id = id;
    card.titleZh = titleZh;
    card.titleEn = titleEn;
    card.subtitle = subtitle;
    card.summaryZh = summaryZh;
    card.category = category;
    card.categoryZh = categoryZh;
    card.locationLabel = locationLabel;
    card.theatreName = locationLabel;
    card.difficulty = difficulty;
    card.recommendedViewMode = recommendedViewMode;
    card.weatherPreset = weatherPreset;
    card.durationS = durationS;
    card.centerLatDeg = originLatDeg;
    card.centerLonDeg = originLonDeg;
    card.solarLocalHours = defaultLocalSolarHour;
    card.seaState = defaultSeaState;
    card.primaryAircraft = primaryAircraft;
    card.primaryAltitudeM = primaryAltitudeM;
    card.primaryAirspeedMs = primaryAirspeedMs;
    card.aircraftCount = aircraftCount;
    card.blueCount = blueCount;
    card.redCount = redCount;
    card.hasCarriers = hasCarriers;
    card.hasDatalinks = hasDatalinks;
    card.rosterPreview = rosterPreview;
    card.filePath = filePath;

    card.mapEntities.reserve(entityPreviews.size());
    for (const auto& ep : entityPreviews) {
        ui::ScenarioMapEntity ent{};
        ent.callsign = ep.id;
        ent.type = ep.type;
        ent.side = ep.side;
        ent.latDeg = ep.latDeg;
        ent.lonDeg = ep.lonDeg;
        ent.altitudeM = ep.altM;
        ent.headingDeg = ep.headingDeg;
        ent.isCarrier = ep.isCarrier;
        if (ep.isCarrier) {
            ent.role = "carrier";
            const std::string lo = toLowerAscii(ep.id + " " + ep.type);
            ent.isStobar = (lo.find("16") != std::string::npos || lo.find("17") != std::string::npos ||
                            lo.find("liaoning") != std::string::npos || lo.find("shandong") != std::string::npos);
            card.carrierNames.push_back(ep.id);
        } else {
            const std::string t = toLowerAscii(ep.type);
            if (t.rfind("kc", 0) == 0) {
                ent.role = "tanker";
            } else if (t == "e3g" || t == "e7a" || t == "e2d") {
                ent.role = "awacs";
            } else if (t == "ea18g" || t == "ec130h") {
                ent.role = "ew";
            } else if (t == "b52h" || t == "h6k" || t == "b1b" || t == "b2a") {
                ent.role = "bomber";
            } else {
                ent.role = "fighter";
            }
        }
        card.mapEntities.push_back(std::move(ent));
    }
    return card;
}

ScenarioLoader::ScenarioLoader() = default;
ScenarioLoader::~ScenarioLoader() { stop(); }

double ScenarioLoader::localSolarToUtcHours(double localSolarHour, double originLonDeg) noexcept {
    const double shifted = std::fmod(localSolarHour - originLonDeg / 15.0 + 48.0, 24.0);
    return shifted < 0.0 ? shifted + 24.0 : shifted;
}

std::filesystem::path ScenarioLoader::findScenariosDir(const std::filesystem::path& explicitDir) {
    std::error_code ec;
    if (!explicitDir.empty() && std::filesystem::is_directory(explicitDir, ec)) {
        return std::filesystem::weakly_canonical(explicitDir, ec);
    }

    const std::filesystem::path exeDir = platform::executableDir();
    const std::filesystem::path cwd = std::filesystem::current_path(ec);
    const std::filesystem::path candidates[] = {
        cwd / "scenarios",
        exeDir / ".." / "scenarios",
        exeDir / ".." / "share" / "flightsim" / "scenarios",
        exeDir / ".." / ".." / "scenarios",
        exeDir / ".." / ".." / ".." / "scenarios",
    };
    for (const auto& c : candidates) {
        if (directoryHasLiveScenarios(c)) return std::filesystem::weakly_canonical(c, ec);
    }
    for (const auto& c : candidates) {
        if (directoryHasExtension(c, ".json")) return std::filesystem::weakly_canonical(c, ec);
    }
    for (const auto& c : candidates) {
        if (!c.empty() && std::filesystem::is_directory(c, ec)) return std::filesystem::weakly_canonical(c, ec);
    }
    return {};
}

std::vector<ui::ScenarioCard> ScenarioLoader::discoverScenarios(const std::filesystem::path& explicitDir) {
    const auto dir = findScenariosDir(explicitDir);
    if (dir.empty()) return {};
    return ui::ScenarioHubGui::scanScenarios(dir);
}

bool ScenarioLoader::resolveScenario(const std::string& idOrPath,
                                     const std::filesystem::path& scenariosDir,
                                     ui::ScenarioCard& outCard,
                                     std::string& errorOut) {
    if (idOrPath.empty()) {
        errorOut = "empty scenario identifier";
        return false;
    }
    std::error_code ec;
    const std::filesystem::path direct(idOrPath);
    if (std::filesystem::is_regular_file(direct, ec)) {
        return ui::ScenarioHubGui::parseScenarioCard(direct, outCard, &errorOut);
    }

    const auto dir = findScenariosDir(scenariosDir);
    if (!dir.empty()) {
        const auto relJson = dir / (idOrPath + (idOrPath.size() > 5 && idOrPath.substr(idOrPath.size() - 5) == ".json" ? "" : ".json"));
        if (std::filesystem::is_regular_file(relJson, ec)) {
            return ui::ScenarioHubGui::parseScenarioCard(relJson, outCard, &errorOut);
        }
        for (const auto& card : ui::ScenarioHubGui::scanScenarios(dir)) {
            if (card.id == idOrPath || card.filePath.stem().string() == idOrPath) {
                outCard = card;
                return true;
            }
        }
    }
    errorOut = "scenario not found: " + idOrPath;
    return false;
}

bool ScenarioLoader::parseScenarioMetadata(const std::filesystem::path& path,
                                           ScenarioMetadata& out,
                                           std::string* error) {
    try {
        std::ifstream in(path, std::ios::binary);
        if (!in) {
            if (error) *error = "cannot open file: " + path.string();
            return false;
        }
        const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
        const core::Json doc = core::Json::parse(text, path.string());
        if (!doc.isObject()) {
            if (error) *error = "scenario root must be a JSON object";
            return false;
        }
        const std::string schema = doc.string("schema", "");
        if (schema != "fsim.scenario.v1") {
            if (error) *error = "unsupported schema: " + schema;
            return false;
        }
        const std::string id = doc.string("id", "");
        if (id.empty()) {
            if (error) *error = "missing scenario id";
            return false;
        }
        if (!doc.has("aircraft") || !doc.child("aircraft").isArray() || doc.child("aircraft").asArray().empty()) {
            if (error) *error = "missing or empty aircraft array";
            return false;
        }

        ScenarioMetadata meta{};
        meta.id = id;
        meta.titleZh = doc.string("title_zh", id);
        meta.titleEn = doc.string("title_en", id);
        meta.summaryZh = doc.string("summary_zh", "");
        meta.subtitle = doc.string("subtitle_zh", doc.string("subtitle", ""));
        if (meta.subtitle.empty()) {
            meta.subtitle = firstUtf8Sentence(meta.summaryZh);
        }
        meta.categoryZh = doc.string("category_zh", "综合想定");
        meta.difficulty = doc.string("difficulty", "standard");
        meta.recommendedViewMode = doc.string("recommended_view_mode", "realistic");
        if (meta.recommendedViewMode != "tacview" && meta.recommendedViewMode != "realistic") {
            meta.recommendedViewMode = "realistic";
        }
        meta.durationS = std::max(10.0, doc.number("duration_s", 180.0));
        meta.filePath = path;

        if (doc.has("environment") && doc.child("environment").isObject()) {
            const auto& env = doc.child("environment");
            meta.weatherPreset = normalizeWeatherPreset(env.string("weather_preset", "few"));
            meta.defaultLocalSolarHour = env.number("solar_local_hours", env.number("local_solar_hour", 14.2));
            meta.defaultSeaState = std::clamp(static_cast<int>(env.number("sea_state", 3.0)), 0, 6);
        }
        if (doc.has("weather")) {
            meta.weatherPreset = normalizeWeatherPreset(doc.string("weather", meta.weatherPreset));
        }
        if (doc.has("local_solar_hour")) {
            meta.defaultLocalSolarHour = doc.number("local_solar_hour", meta.defaultLocalSolarHour);
        }

        bool hasOrigin = false;
        if (doc.has("theatre") && doc.child("theatre").isObject()) {
            const auto& th = doc.child("theatre");
            if (th.has("center_lat_deg") && th.has("center_lon_deg")) {
                meta.originLatDeg = th.number("center_lat_deg", meta.originLatDeg);
                meta.originLonDeg = th.number("center_lon_deg", meta.originLonDeg);
                hasOrigin = true;
            }
            if (th.has("location_label")) {
                meta.locationLabel = th.string("location_label", "");
            }
        }
        if (doc.has("origin_lat_deg")) {
            meta.originLatDeg = doc.number("origin_lat_deg", meta.originLatDeg);
            hasOrigin = true;
        }
        if (doc.has("origin_lon_deg")) {
            meta.originLonDeg = doc.number("origin_lon_deg", meta.originLonDeg);
            hasOrigin = true;
        }
        if (doc.has("location_label")) {
            meta.locationLabel = doc.string("location_label", meta.locationLabel);
        }

        if (doc.has("datalinks") && doc.child("datalinks").isArray()) {
            meta.hasDatalinks = !doc.child("datalinks").asArray().empty();
        }

        // Populate carrier previews & primary carrier class label
        std::vector<std::string> carrierClasses;
        if (doc.has("carriers") && doc.child("carriers").isArray()) {
            const auto& carriers = doc.child("carriers").asArray();
            meta.carrierCount = carriers.size();
            meta.hasCarriers = !carriers.empty();
            for (const auto& cNode : carriers) {
                if (!cNode.isObject()) continue;
                EntityPreview ep{};
                const std::string cName = cNode.string("name", cNode.string("id", "CVN-78"));
                const auto preset = effects::makeCarrierPreset(cName);
                ep.id = cName;
                ep.type = preset.name;
                ep.side = cNode.string("side", "blue");
                ep.latDeg = cNode.number("latitude_deg", meta.originLatDeg);
                ep.lonDeg = cNode.number("longitude_deg", meta.originLonDeg);
                ep.altM = 0.0;
                ep.headingDeg = cNode.number("heading_deg", 0.0);
                ep.isCarrier = true;
                if (!hasOrigin) {
                    meta.originLatDeg = ep.latDeg;
                    meta.originLonDeg = ep.lonDeg;
                    hasOrigin = true;
                }
                if (std::find(carrierClasses.begin(), carrierClasses.end(), preset.name) == carrierClasses.end()) {
                    carrierClasses.push_back(preset.name);
                }
                meta.entityPreviews.push_back(std::move(ep));
            }
        }

        meta.primaryCarrierClass = doc.string("primary_carrier_class", "");
        if (meta.primaryCarrierClass.empty() && !carrierClasses.empty()) {
            for (std::size_t i = 0; i < carrierClasses.size(); ++i) {
                if (i > 0u) meta.primaryCarrierClass += " / ";
                meta.primaryCarrierClass += carrierClasses[i];
            }
        }

        // Populate aircraft (and optional entities) previews
        std::vector<std::string> uniqueTypes;
        const auto& aircraft = doc.child("aircraft").asArray();
        for (std::size_t i = 0; i < aircraft.size(); ++i) {
            const auto& ac = aircraft[i];
            if (!ac.isObject()) continue;
            ++meta.aircraftCount;
            const std::string side = ac.string("side", "neutral");
            if (side == "blue") ++meta.blueCount;
            else if (side == "red") ++meta.redCount;

            const std::string shortType = stripJsbsimPrefix(ac.string("type", "f16c"));
            const double latDeg = ac.number("latitude_deg", meta.originLatDeg);
            const double lonDeg = ac.number("longitude_deg", meta.originLonDeg);
            const double altM = ac.number("altitude_msl_m", meta.primaryAltitudeM);
            const double hdgDeg = ac.number("heading_deg", 0.0);

            if (i == 0u) {
                meta.primaryAircraft = shortType;
                meta.primaryAltitudeM = altM;
                meta.primaryAirspeedMs = ac.number("airspeed_ms", meta.primaryAirspeedMs);
                if (!hasOrigin) {
                    meta.originLatDeg = latDeg;
                    meta.originLonDeg = lonDeg;
                    hasOrigin = true;
                }
            }
            if (!shortType.empty() &&
                std::find(uniqueTypes.begin(), uniqueTypes.end(), shortType) == uniqueTypes.end()) {
                uniqueTypes.push_back(shortType);
            }

            EntityPreview ep{};
            ep.id = ac.string("callsign", ac.string("id", "ac-" + std::to_string(i + 1u)));
            ep.type = shortType;
            ep.side = side;
            ep.latDeg = latDeg;
            ep.lonDeg = lonDeg;
            ep.altM = altM;
            ep.headingDeg = hdgDeg;
            ep.isCarrier = false;
            meta.entityPreviews.push_back(std::move(ep));
        }

        if (doc.has("entities") && doc.child("entities").isArray()) {
            for (const auto& ent : doc.child("entities").asArray()) {
                if (!ent.isObject()) continue;
                EntityPreview ep{};
                ep.id = ent.string("id", ent.string("callsign", "entity"));
                ep.type = stripJsbsimPrefix(ent.string("type", "entity"));
                ep.side = ent.string("side", "neutral");
                ep.latDeg = ent.number("latitude_deg", meta.originLatDeg);
                ep.lonDeg = ent.number("longitude_deg", meta.originLonDeg);
                ep.altM = ent.number("altitude_msl_m", 0.0);
                ep.headingDeg = ent.number("heading_deg", 0.0);
                ep.isCarrier = ent.boolean("is_carrier", false);
                meta.entityPreviews.push_back(std::move(ep));
            }
        }

        for (std::size_t i = 0; i < uniqueTypes.size(); ++i) {
            if (i > 0u) meta.rosterPreview += " · ";
            meta.rosterPreview += uniqueTypes[i];
        }

        meta.centerLatDeg = meta.originLatDeg;
        meta.centerLonDeg = meta.originLonDeg;

        if (doc.has("category")) {
            meta.category = toLowerAscii(doc.string("category", "combat"));
        } else {
            meta.category = inferCategory(meta);
        }
        if (meta.locationLabel.empty()) {
            const std::string thName = (doc.has("theatre") && doc.child("theatre").isObject())
                ? doc.child("theatre").string("name", "")
                : std::string{};
            meta.locationLabel = thName.empty()
                ? formatCoordTag(meta.originLatDeg, meta.originLonDeg)
                : (thName + " · " + formatCoordTag(meta.originLatDeg, meta.originLonDeg));
        }

        out = std::move(meta);
        return true;
    } catch (const std::exception& ex) {
        if (error) *error = ex.what();
        return false;
    } catch (...) {
        if (error) *error = "unknown parse error";
        return false;
    }
}

std::vector<ScenarioMetadata> ScenarioLoader::discoverScenarioMetadata(const std::filesystem::path& explicitDir) {
    std::vector<ScenarioMetadata> out;
    const auto dir = findScenariosDir(explicitDir);
    std::error_code ec;
    if (dir.empty() || !std::filesystem::is_directory(dir, ec)) return out;

    std::vector<std::filesystem::path> files;
    for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
        if (entry.is_regular_file(ec) && entry.path().extension() == ".json") {
            files.push_back(entry.path());
        }
    }
    std::sort(files.begin(), files.end());

    for (const auto& f : files) {
        ScenarioMetadata meta;
        if (parseScenarioMetadata(f, meta)) {
            out.push_back(std::move(meta));
        }
    }
    return out;
}

bool ScenarioLoader::resolveScenarioMetadata(const std::string& idOrPath,
                                             const std::filesystem::path& scenariosDir,
                                             ScenarioMetadata& out,
                                             std::string& errorOut) {
    if (idOrPath.empty()) {
        errorOut = "empty scenario identifier";
        return false;
    }
    std::error_code ec;
    const std::filesystem::path direct(idOrPath);
    if (std::filesystem::is_regular_file(direct, ec)) {
        return parseScenarioMetadata(direct, out, &errorOut);
    }

    const auto dir = findScenariosDir(scenariosDir);
    if (!dir.empty()) {
        const auto relJson = dir / (idOrPath + (idOrPath.size() > 5u && idOrPath.substr(idOrPath.size() - 5u) == ".json" ? "" : ".json"));
        if (std::filesystem::is_regular_file(relJson, ec)) {
            return parseScenarioMetadata(relJson, out, &errorOut);
        }
        for (const auto& meta : discoverScenarioMetadata(dir)) {
            if (meta.id == idOrPath || meta.filePath.stem().string() == idOrPath) {
                out = meta;
                return true;
            }
        }
    }
    errorOut = "scenario not found: " + idOrPath;
    return false;
}

bool ScenarioLoader::isFlyingBoomAircraft(const std::string& aircraftType) noexcept {
    const std::string id = stripJsbsimPrefix(aircraftType);
    return id == "f15c" || id == "f16c" || id == "f22a" || id == "f35a" ||
           id == "a10c" || id == "b52h" || id == "e7a" || id == "e3g" ||
           id == "c17a" || id == "ec130h" || id == "rc135w" || id == "kc135r";
}

bool ScenarioLoader::isCarrierTheater(const std::string& theaterId) noexcept {
    return resolveTheaterPreset(theaterId).hasCarrier;
}

std::string ScenarioLoader::buildQuickSortieJson(const QuickSortieSpec& spec) {
    TheaterPreset th = resolveTheaterPreset(spec.theaterId);
    const std::string acFull = normalizeAircraftType(spec.aircraftType);
    const std::string acShort = stripJsbsimPrefix(acFull);
    const std::string acLabel = aircraftLabelZh(acShort);
    const std::string action = toLowerAscii(spec.actionId.empty() ? std::string("carrier_launch") : spec.actionId);
    const std::string weather = normalizeWeatherPreset(spec.weatherPreset);
    const WeatherEnvParams wEnv = weatherParamsForPreset(weather);
    const int seaState = std::clamp(spec.seaState, 0, 6);
    const double solarLocal = std::fmod(spec.localSolarHour + 240.0, 24.0);
    const bool wantCarrierAction = (action == "carrier_launch" || action == "carrier_trap" || action == "deck_inspect");

    // If a carrier action was chosen with a non-carrier theater, attach CVN-78 so the sortie is physically valid.
    if (wantCarrierAction && !th.hasCarrier) {
        th = resolveTheaterPreset("CVN-78");
    }

    const std::string playerSide = th.isPlan ? "red" : "blue";
    const std::string oppSide = (playerSide == "red") ? "blue" : "red";
    const std::string leadCallsign = playerSide + "-hero-1";
    const std::string wingCallsign = playerSide + "-wing-2";
    const std::string wing2Callsign = playerSide + "-wing-3";
    const std::string wingType = th.isPlan
        ? (isLargeNonCarrierAirframe(acShort) ? "jsbsim:fa18c" : (acShort == "su27s" ? "jsbsim:su27s" : "jsbsim:fa18c"))
        : (isLargeNonCarrierAirframe(acShort) ? "jsbsim:fa18c" : acFull);

    std::string category = "freeflight";
    std::string categoryZh = "自由出击";
    std::string actionTitleZh = "自由巡航";
    std::string subtitleZh;
    std::string summaryZh;
    std::string recViewMode = (spec.viewMode == static_cast<int>(ui::ViewMode::Tacview)) ? "tacview" : "realistic";
    std::string winCondition = "complete_free_sortie";
    double durationS = 240.0;

    core::Json carriersArr(core::Json::Array{});
    core::Json aircraftArr(core::Json::Array{});
    core::Json datalinksArr(core::Json::Array{});
    core::Json teamsArr(core::Json::Array{});

    auto pushTeam = [&](const std::string& sideId) {
        core::Json t;
        t.set("id", sideId);
        t.set("name_zh", sideId == "red" ? "红方编队" : "蓝方编队");
        t.set("color", sideId == "red" ? "#FF5A4E" : "#38B6FF");
        teamsArr.push(std::move(t));
    };
    pushTeam(playerSide);

    if (th.hasCarrier) {
        core::Json cObj;
        cObj.set("id", th.carrierSpecId);
        cObj.set("name", th.carrierName);
        cObj.set("side", playerSide);
        cObj.set("latitude_deg", th.latDeg);
        cObj.set("longitude_deg", th.lonDeg);
        cObj.set("heading_deg", th.headingDeg);
        cObj.set("speed_ms", th.carrierSpeedMs);
        cObj.set("sea_state", seaState);
        carriersArr.push(std::move(cObj));
    }

    auto makeDatalink = [](const std::string& name, const std::string& side, double rangeM,
                           const std::vector<std::string>& members, double posPeriodS = 1.0) {
        core::Json dl;
        dl.set("name", name);
        dl.set("side", side);
        dl.set("range_m", rangeM);
        core::Json mArr(core::Json::Array{});
        for (const auto& m : members) mArr.push(m);
        dl.set("members", std::move(mArr));
        core::Json dissem;
        dissem.set("position_period_s", posPeriodS);
        dissem.set("status_period_s", 2.0);
        dissem.set("tracks_period_s", 1.0);
        dl.set("dissemination", std::move(dissem));
        return dl;
    };

    if (action == "carrier_launch") {
        category = "carrier";
        categoryZh = "舰载起降";
        winCondition = "complete_carrier_launch";
        const auto geom = effects::makeCarrierGeometry(th.carrierClass);
        const bool isStobar = geom.hasSkiJump();

        if (isLargeNonCarrierAirframe(acShort)) {
            actionTitleZh = "航母低空通场检视";
            subtitleZh = th.titleZh + " · " + acLabel + " 舰队低空编队通场（大型机安全保护）";
            summaryZh = subtitleZh + "。";

            double acLat = th.latDeg, acLon = th.lonDeg, acAlt = 320.0;
            shipLocalToGeodeticDeg(th.latDeg, th.lonDeg, th.headingDeg, -650.0, 0.0, 320.0, acLat, acLon, acAlt);
            core::Json bp;
            bp.set("carrier_id", th.carrierSpecId);
            bp.set("phase", "cap_overhead");
            bp.set("orbit_radius_m", 4500.0);
            bp.set("pattern_altitude_m", 320.0);
            bp.set("target_speed_ms", 165.0);

            core::Json ac;
            ac.set("callsign", leadCallsign);
            ac.set("type", acFull);
            ac.set("side", playerSide);
            ac.set("latitude_deg", acLat);
            ac.set("longitude_deg", acLon);
            ac.set("altitude_msl_m", acAlt);
            ac.set("heading_deg", th.headingDeg);
            ac.set("airspeed_ms", 165.0);
            ac.set("loadout", "");
            ac.set("fuel_fraction", 0.65);
            ac.set("behavior", "carrier_case1");
            ac.set("behavior_params", std::move(bp));
            aircraftArr.push(std::move(ac));
            datalinksArr.push(makeDatalink("sortie-link", playerSide, 260000.0, {leadCallsign}));
        } else if (isStobar) {
            actionTitleZh = "滑跃甲板起飞";
            const int spotIdx = isHeavyStobarFighter(acShort) ? 2 : 0; // C1 (105 m) or C3 (195 m heavy waist)
            const auto spot = geom.stobarSpot(static_cast<std::size_t>(spotIdx));
            const double deckH = geom.deckSurfaceHeightLocalM(spot.startX, spot.startY);
            double acLat = th.latDeg, acLon = th.lonDeg, acAlt = deckH + gearOffsetForAircraft(acShort);
            shipLocalToGeodeticDeg(th.latDeg, th.lonDeg, th.headingDeg,
                                   spot.startX, spot.startY, deckH + gearOffsetForAircraft(acShort),
                                   acLat, acLon, acAlt);

            subtitleZh = th.titleZh + " · " + acLabel + (spotIdx == 2 ? " 重载位 C3 轮挡滑跃满加力起飞" : " 短距位 C1 轮挡滑跃满加力起飞");
            summaryZh = subtitleZh + "，完全基于原生 FGLGear 移动甲板接触与曲面滑跃坡道动力起飞。";

            core::Json bp;
            bp.set("carrier_id", th.carrierSpecId);
            bp.set("phase", "stobar");
            bp.set("stobar_spot", spotIdx);
            bp.set("fire_delay_s", 1.2);
            bp.set("complete_agl_m", 140.0);

            core::Json ac;
            ac.set("callsign", leadCallsign);
            ac.set("type", acFull);
            ac.set("side", playerSide);
            ac.set("latitude_deg", acLat);
            ac.set("longitude_deg", acLon);
            ac.set("altitude_msl_m", acAlt);
            ac.set("heading_deg", wrapDeg360(th.headingDeg + spot.headingOffsetRad * effects::carrier_math::kRadToDeg));
            ac.set("airspeed_ms", 0.0);
            ac.set("on_ground", true);
            ac.set("loadout", "");
            ac.set("fuel_fraction", 0.42);
            ac.set("behavior", "carrier_case1");
            ac.set("behavior_params", std::move(bp));
            aircraftArr.push(std::move(ac));

            // Add wingman on the alternate STOBAR spot for dual-wave deck launch
            const int wingSpotIdx = (spotIdx == 0) ? 2 : 0;
            const auto wSpot = geom.stobarSpot(static_cast<std::size_t>(wingSpotIdx));
            const double wDeckH = geom.deckSurfaceHeightLocalM(wSpot.startX, wSpot.startY);
            double wLat = th.latDeg, wLon = th.lonDeg, wAlt = wDeckH + 2.1;
            shipLocalToGeodeticDeg(th.latDeg, th.lonDeg, th.headingDeg,
                                   wSpot.startX, wSpot.startY, wDeckH + gearOffsetForAircraft(stripJsbsimPrefix(wingType)),
                                   wLat, wLon, wAlt);
            core::Json wbp;
            wbp.set("carrier_id", th.carrierSpecId);
            wbp.set("phase", "stobar");
            wbp.set("stobar_spot", wingSpotIdx);
            wbp.set("fire_delay_s", 6.5);
            wbp.set("complete_agl_m", 140.0);
            core::Json wing;
            wing.set("callsign", wingCallsign);
            wing.set("type", wingType);
            wing.set("side", playerSide);
            wing.set("latitude_deg", wLat);
            wing.set("longitude_deg", wLon);
            wing.set("altitude_msl_m", wAlt);
            wing.set("heading_deg", wrapDeg360(th.headingDeg + wSpot.headingOffsetRad * effects::carrier_math::kRadToDeg));
            wing.set("airspeed_ms", 0.0);
            wing.set("on_ground", true);
            wing.set("loadout", "");
            wing.set("fuel_fraction", 0.48);
            wing.set("behavior", "carrier_case1");
            wing.set("behavior_params", std::move(wbp));
            aircraftArr.push(std::move(wing));

            datalinksArr.push(makeDatalink("carrier-sortie-link", playerSide, 260000.0, {leadCallsign, wingCallsign}));
        } else {
            actionTitleZh = (geom.launchSystem == effects::LaunchSystemKind::EmalsCatapult) ? "电磁弹射起飞" : "蒸汽弹射起飞";
            const auto cat = geom.catapultTrack(0); // Bow Catapult #1
            double acLat = th.latDeg, acLon = th.lonDeg, acAlt = geom.deckHeightMslM + gearOffsetForAircraft(acShort);
            shipLocalToGeodeticDeg(th.latDeg, th.lonDeg, th.headingDeg,
                                   cat.startX, cat.startY, geom.deckHeightMslM + gearOffsetForAircraft(acShort),
                                   acLat, acLon, acAlt);

            subtitleZh = th.titleZh + " · " + acLabel + " 舰艏 1 号弹射器全功率放飞";
            summaryZh = subtitleZh + "，联动喷气偏流板与弹射滑梭推进离舰。";

            core::Json bp;
            bp.set("carrier_id", th.carrierSpecId);
            bp.set("phase", "catapult");
            bp.set("catapult_index", 0);
            bp.set("fire_delay_s", 1.5);
            bp.set("target_end_airspeed_ms", 76.0);
            bp.set("complete_agl_m", 140.0);

            core::Json ac;
            ac.set("callsign", leadCallsign);
            ac.set("type", acFull);
            ac.set("side", playerSide);
            ac.set("latitude_deg", acLat);
            ac.set("longitude_deg", acLon);
            ac.set("altitude_msl_m", acAlt);
            ac.set("heading_deg", wrapDeg360(th.headingDeg + cat.headingOffsetRad * effects::carrier_math::kRadToDeg));
            ac.set("airspeed_ms", 0.0);
            ac.set("on_ground", true);
            ac.set("loadout", "");
            ac.set("fuel_fraction", 0.65);
            ac.set("behavior", "carrier_case1");
            ac.set("behavior_params", std::move(bp));
            aircraftArr.push(std::move(ac));

            // Wingman on Waist Catapult #3 (idx 2)
            const auto catW = geom.catapultTrack(2);
            double wLat = th.latDeg, wLon = th.lonDeg, wAlt = geom.deckHeightMslM + 2.1;
            shipLocalToGeodeticDeg(th.latDeg, th.lonDeg, th.headingDeg,
                                   catW.startX, catW.startY, geom.deckHeightMslM + gearOffsetForAircraft(stripJsbsimPrefix(wingType)),
                                   wLat, wLon, wAlt);
            core::Json wbp;
            wbp.set("carrier_id", th.carrierSpecId);
            wbp.set("phase", "catapult");
            wbp.set("catapult_index", 2);
            wbp.set("fire_delay_s", 6.0);
            wbp.set("target_end_airspeed_ms", 76.0);
            wbp.set("complete_agl_m", 140.0);
            core::Json wing;
            wing.set("callsign", wingCallsign);
            wing.set("type", wingType);
            wing.set("side", playerSide);
            wing.set("latitude_deg", wLat);
            wing.set("longitude_deg", wLon);
            wing.set("altitude_msl_m", wAlt);
            wing.set("heading_deg", wrapDeg360(th.headingDeg + catW.headingOffsetRad * effects::carrier_math::kRadToDeg));
            wing.set("airspeed_ms", 0.0);
            wing.set("on_ground", true);
            wing.set("loadout", "");
            wing.set("fuel_fraction", 0.65);
            wing.set("behavior", "carrier_case1");
            wing.set("behavior_params", std::move(wbp));
            aircraftArr.push(std::move(wing));

            datalinksArr.push(makeDatalink("carrier-sortie-link", playerSide, 260000.0, {leadCallsign, wingCallsign}));
        }
    } else if (action == "carrier_trap") {
        category = "carrier";
        categoryZh = "舰载起降";
        actionTitleZh = "Case I 阻拦着舰";
        winCondition = "complete_carrier_recovery";
        const auto geom = effects::makeCarrierGeometry(th.carrierClass);
        constexpr double kRangeAftM = 2200.0;
        constexpr double kGlideslopeDeg = 3.5;
        const double aimAlong = geom.wireStationAlongM(geom.targetWireIdx());
        double sx = 0.0, sy = 0.0;
        geom.angledToShipXY(aimAlong - kRangeAftM, 0.0, sx, sy);
        const double startH = 2.65 + kRangeAftM * std::tan(kGlideslopeDeg * effects::carrier_math::kDegToRad);
        double acLat = th.latDeg, acLon = th.lonDeg, acAlt = geom.deckHeightMslM + startH;
        shipLocalToGeodeticDeg(th.latDeg, th.lonDeg, th.headingDeg, sx, sy, geom.deckHeightMslM + startH, acLat, acLon, acAlt);
        const double finalHdg = wrapDeg360(th.headingDeg + geom.angledDeckDeg);

        subtitleZh = th.titleZh + " · " + acLabel + " 舰尾 2.2 km 3.5° Case I 光学助降进近与挂索着舰";
        summaryZh = subtitleZh + "，全流程模拟舰尾乱流、着舰钩挂索阻拦与轮胎擦烟。";

        core::Json bp;
        bp.set("carrier_id", th.carrierSpecId);
        if (isLargeNonCarrierAirframe(acShort)) {
            bp.set("phase", "cap_overhead");
            bp.set("orbit_radius_m", 5000.0);
            bp.set("pattern_altitude_m", 450.0);
            bp.set("target_speed_ms", 165.0);
        } else {
            bp.set("phase", "approach");
            bp.set("range_aft_m", kRangeAftM);
            bp.set("target_speed_ms", 69.0);
            bp.set("glideslope_deg", kGlideslopeDeg);
            bp.set("hook_down", true);
        }

        core::Json ac;
        ac.set("callsign", leadCallsign);
        ac.set("type", acFull);
        ac.set("side", playerSide);
        ac.set("latitude_deg", acLat);
        ac.set("longitude_deg", acLon);
        ac.set("altitude_msl_m", isLargeNonCarrierAirframe(acShort) ? 450.0 : acAlt);
        ac.set("heading_deg", finalHdg);
        ac.set("airspeed_ms", isLargeNonCarrierAirframe(acShort) ? 165.0 : 69.0);
        ac.set("loadout", "");
        ac.set("fuel_fraction", 0.35);
        ac.set("behavior", "carrier_case1");
        ac.set("behavior_params", std::move(bp));
        aircraftArr.push(std::move(ac));

        // Overhead CAP wingman
        double wLat = th.latDeg, wLon = th.lonDeg;
        offsetGeodeticDeg(th.latDeg, th.lonDeg, wrapDeg360(th.headingDeg + 45.0), 3500.0, wLat, wLon);
        core::Json wbp;
        wbp.set("carrier_id", th.carrierSpecId);
        wbp.set("phase", "cap_overhead");
        wbp.set("orbit_radius_m", 6000.0);
        wbp.set("pattern_altitude_m", 1500.0);
        wbp.set("target_speed_ms", 175.0);
        core::Json wing;
        wing.set("callsign", wingCallsign);
        wing.set("type", wingType);
        wing.set("side", playerSide);
        wing.set("latitude_deg", wLat);
        wing.set("longitude_deg", wLon);
        wing.set("altitude_msl_m", 1500.0);
        wing.set("heading_deg", th.headingDeg);
        wing.set("airspeed_ms", 175.0);
        wing.set("loadout", "");
        wing.set("fuel_fraction", 0.70);
        wing.set("behavior", "carrier_case1");
        wing.set("behavior_params", std::move(wbp));
        aircraftArr.push(std::move(wing));

        datalinksArr.push(makeDatalink("carrier-trap-link", playerSide, 260000.0, {leadCallsign, wingCallsign}));
    } else if (action == "deck_inspect") {
        category = "carrier";
        categoryZh = "舰载起降";
        actionTitleZh = "甲板停机近景检视";
        winCondition = "complete_deck_inspection";
        const auto geom = effects::makeCarrierGeometry(th.carrierClass);

        subtitleZh = th.titleZh + " · " + acLabel + " 与僚机编组停泊飞行甲板，原生 FGLGear 轮刹随舰纵摇";
        summaryZh = subtitleZh + "，适合近距离检视舰岛相控阵、甲板标线、起落架支撑与机表 PBR 材质。";

        struct DeckSpot { double x; double y; double hdgOff; std::string cs; std::string type; };
        const std::vector<DeckSpot> spots = {
            {-15.0,  -8.0, 15.0, leadCallsign,  acFull},
            {-44.0, -16.0, 26.0, wingCallsign,  wingType},
            { 18.0, -12.0, 10.0, wing2Callsign, th.isPlan ? "jsbsim:su27s" : "jsbsim:ea18g"},
        };
        std::vector<std::string> members;
        for (const auto& sp : spots) {
            const double deckH = geom.deckSurfaceHeightLocalM(sp.x, sp.y);
            const double gearOff = gearOffsetForAircraft(stripJsbsimPrefix(sp.type));
            double lat = th.latDeg, lon = th.lonDeg, alt = deckH + gearOff;
            shipLocalToGeodeticDeg(th.latDeg, th.lonDeg, th.headingDeg, sp.x, sp.y, deckH + gearOff, lat, lon, alt);
            core::Json ac;
            ac.set("callsign", sp.cs);
            ac.set("type", sp.type);
            ac.set("side", playerSide);
            ac.set("latitude_deg", lat);
            ac.set("longitude_deg", lon);
            ac.set("altitude_msl_m", alt);
            ac.set("heading_deg", wrapDeg360(th.headingDeg + sp.hdgOff));
            ac.set("airspeed_ms", 0.0);
            ac.set("on_ground", true);
            ac.set("loadout", "");
            ac.set("fuel_fraction", 0.55);
            ac.set("behavior", "none");
            ac.set("behavior_params", core::Json(core::Json::Object{}));
            aircraftArr.push(std::move(ac));
            members.push_back(sp.cs);
        }
        datalinksArr.push(makeDatalink("deck-inspect-link", playerSide, 200000.0, members));
    } else if (action == "air_refuel") {
        category = "refuel";
        categoryZh = "特情保障";
        actionTitleZh = "空中受油实训";
        winCondition = "complete_aerial_refuel";
        const bool userIsTanker = (acShort == "kc135r" || acShort == "kc46a");
        const bool useBoom = userIsTanker ? (acShort == "kc135r") : isFlyingBoomAircraft(acShort);
        const std::string refuelMethod = useBoom ? "boom" : "drogue";
        const std::string tankerType = useBoom ? "jsbsim:kc135r" : "jsbsim:kc46a";
        const std::string receiverType = userIsTanker ? (useBoom ? "jsbsim:f15c" : "jsbsim:fa18c") : acFull;
        const std::string tankerCs = userIsTanker ? leadCallsign : (playerSide + (useBoom ? "-shell-1" : "-texaco-1"));
        const std::string receiverCs = userIsTanker ? wingCallsign : leadCallsign;
        const double refuelAltM = 6500.0;
        const double refuelHdgDeg = 90.0;

        subtitleZh = (useBoom ? "KC-135R 硬管加油机 × " : "KC-46A 软管锥套加油机 × ") +
                     aircraftLabelZh(stripJsbsimPrefix(receiverType)) + " 千米外 Link-16 真实会合对接";
        summaryZh = subtitleZh + "，完整模拟尾流补偿、对接盒稳定保持、实际燃油传输与向后下方安全脱离。";

        double recLat = th.latDeg, recLon = th.lonDeg;
        offsetGeodeticDeg(th.latDeg, th.lonDeg, wrapDeg360(refuelHdgDeg + 180.0), 1050.0, recLat, recLon);

        auto buildTankerObj = [&]() {
            core::Json bp;
            bp.set("role", "tanker");
            bp.set("refuel_method", refuelMethod);
            bp.set("track_heading_deg", refuelHdgDeg);
            bp.set("orbit_lat_deg", th.latDeg);
            bp.set("orbit_lon_deg", th.lonDeg);
            bp.set("orbit_altitude_m", refuelAltM);
            bp.set("orbit_radius_m", 14000.0);
            bp.set("orbit_speed_ms", 205.0);
            bp.set("boom_ready", true);

            core::Json ac;
            ac.set("callsign", tankerCs);
            ac.set("type", tankerType);
            ac.set("side", playerSide);
            ac.set("latitude_deg", th.latDeg);
            ac.set("longitude_deg", th.lonDeg);
            ac.set("altitude_msl_m", refuelAltM);
            ac.set("heading_deg", refuelHdgDeg);
            ac.set("airspeed_ms", 205.0);
            ac.set("loadout", "");
            ac.set("fuel_fraction", 0.90);
            ac.set("behavior", "tanker_orbit");
            ac.set("behavior_params", std::move(bp));
            return ac;
        };

        auto buildReceiverObj = [&]() {
            core::Json bp;
            bp.set("role", "receiver");
            bp.set("tanker_callsign", tankerCs);
            bp.set("refuel_method", refuelMethod);
            bp.set("queue_position", 1);
            bp.set("target_transfer_kg", useBoom ? 700.0 : 360.0);
            bp.set("orbit_altitude_m", refuelAltM - 7.0);
            bp.set("orbit_speed_ms", 205.0);

            core::Json ac;
            ac.set("callsign", receiverCs);
            ac.set("type", receiverType);
            ac.set("side", playerSide);
            ac.set("latitude_deg", recLat);
            ac.set("longitude_deg", recLon);
            ac.set("altitude_msl_m", refuelAltM - 28.0);
            ac.set("heading_deg", refuelHdgDeg);
            ac.set("airspeed_ms", 252.0);
            ac.set("loadout", "");
            ac.set("fuel_fraction", 0.34);
            ac.set("behavior", "tanker_orbit");
            ac.set("behavior_params", std::move(bp));
            return ac;
        };

        // Put user's chosen aircraft at Slot 0 so camera immediately focuses on it!
        if (userIsTanker) {
            aircraftArr.push(buildTankerObj());
            aircraftArr.push(buildReceiverObj());
        } else {
            aircraftArr.push(buildReceiverObj());
            aircraftArr.push(buildTankerObj());
        }
        datalinksArr.push(makeDatalink("ar-sortie-link16", playerSide, 250000.0, {tankerCs, receiverCs}, 0.2));
    } else if (action == "dogfight_1v1") {
        category = "combat";
        categoryZh = "超视距空战";
        actionTitleZh = "1v1 空中对抗";
        winCondition = "eliminate_opposing_fighters";
        durationS = 180.0;
        pushTeam(oppSide);

        const std::string oppShort = isEasternAirframe(acShort)
            ? ((acShort == "j20a" || acShort == "su57") ? "f22a" : "f16c")
            : ((acShort == "f22a" || acShort == "f35a") ? "j20a" : "su27s");
        const std::string oppFull = "jsbsim:" + oppShort;
        const std::string oppCallsign = oppSide + "-bandit-1";
        const auto [pLoadout, pStore] = combatLoadoutForAircraft(acShort);
        const auto [oLoadout, oStore] = combatLoadoutForAircraft(oppShort);
        const double combatAltM = 7500.0;
        const double pHdg = 90.0;
        const double oHdg = 270.0;

        double pLat = th.latDeg, pLon = th.lonDeg;
        double oLat = th.latDeg, oLon = th.lonDeg;
        offsetGeodeticDeg(th.latDeg, th.lonDeg, 270.0, 9000.0, pLat, pLon);
        offsetGeodeticDeg(th.latDeg, th.lonDeg,  90.0, 9000.0, oLat, oLon); // 18 km head-on separation!

        subtitleZh = acLabel + " vs " + aircraftLabelZh(oppShort) + " · 18 km 对头高空 BVR/WVR 实弹对抗";
        summaryZh = subtitleZh + "，双方开启火控雷达搜索与主动中距空空导弹交战。";

        core::Json pbp;
        pbp.set("patrol_heading_deg", pHdg);
        pbp.set("patrol_altitude_m", combatAltM);
        pbp.set("patrol_speed_ms", 270.0);
        pbp.set("radar_search", true);
        if (!pStore.empty()) {
            pbp.set("engage_range_m", 35000.0);
            pbp.set("weapon_store", pStore);
        }
        core::Json playerAc;
        playerAc.set("callsign", leadCallsign);
        playerAc.set("type", acFull);
        playerAc.set("side", playerSide);
        playerAc.set("latitude_deg", pLat);
        playerAc.set("longitude_deg", pLon);
        playerAc.set("altitude_msl_m", combatAltM);
        playerAc.set("heading_deg", pHdg);
        playerAc.set("airspeed_ms", 270.0);
        playerAc.set("loadout", pLoadout);
        playerAc.set("fuel_fraction", 0.78);
        playerAc.set("behavior", "bvr_patrol");
        playerAc.set("behavior_params", std::move(pbp));
        aircraftArr.push(std::move(playerAc));

        core::Json obp;
        obp.set("patrol_heading_deg", oHdg);
        obp.set("patrol_altitude_m", combatAltM + 200.0);
        obp.set("patrol_speed_ms", 270.0);
        obp.set("radar_search", true);
        if (!oStore.empty()) {
            obp.set("engage_range_m", 35000.0);
            obp.set("weapon_store", oStore);
        }
        core::Json oppAc;
        oppAc.set("callsign", oppCallsign);
        oppAc.set("type", oppFull);
        oppAc.set("side", oppSide);
        oppAc.set("latitude_deg", oLat);
        oppAc.set("longitude_deg", oLon);
        oppAc.set("altitude_msl_m", combatAltM + 200.0);
        oppAc.set("heading_deg", oHdg);
        oppAc.set("airspeed_ms", 270.0);
        oppAc.set("loadout", oLoadout);
        oppAc.set("fuel_fraction", 0.78);
        oppAc.set("behavior", "bvr_patrol");
        oppAc.set("behavior_params", std::move(obp));
        aircraftArr.push(std::move(oppAc));

        datalinksArr.push(makeDatalink("player-link", playerSide, 260000.0, {leadCallsign}));
        datalinksArr.push(makeDatalink("bandit-link", oppSide, 260000.0, {oppCallsign}));
    } else if (action == "runway_takeoff") {
        category = "freeflight";
        categoryZh = "陆基起降";
        actionTitleZh = "KSFO 28R 跑道滑跑起飞";
        winCondition = "complete_runway_takeoff";
        const TheaterPreset ksfo = resolveTheaterPreset("KSFO");
        th = ksfo;

        // Place 60 m down 28R from threshold so wheels rest squarely on flat graded concrete pavement
        double rwyLat = ksfo.latDeg, rwyLon = ksfo.lonDeg;
        offsetGeodeticDeg(ksfo.latDeg, ksfo.lonDeg, ksfo.headingDeg, 60.0, rwyLat, rwyLon);
        const double rwyElevM = 4.26 + gearOffsetForAircraft(acShort);

        subtitleZh = "旧金山国际机场 28R 跑道 · " + acLabel + " 满推力滑跑离地与爬升巡航";
        summaryZh = subtitleZh + "，基于平坦跑道剖面与起落架摩擦物理离地。";

        core::Json bp;
        bp.set("patrol_heading_deg", ksfo.headingDeg);
        bp.set("patrol_altitude_m", 1500.0);
        bp.set("patrol_speed_ms", 210.0);
        bp.set("radar_search", false);

        core::Json ac;
        ac.set("callsign", leadCallsign);
        ac.set("type", acFull);
        ac.set("side", "blue");
        ac.set("latitude_deg", rwyLat);
        ac.set("longitude_deg", rwyLon);
        ac.set("altitude_msl_m", rwyElevM);
        ac.set("heading_deg", ksfo.headingDeg);
        ac.set("airspeed_ms", 0.0);
        ac.set("on_ground", true);
        ac.set("loadout", "");
        ac.set("fuel_fraction", 0.65);
        ac.set("behavior", "bvr_patrol");
        ac.set("behavior_params", std::move(bp));
        aircraftArr.push(std::move(ac));
        datalinksArr.push(makeDatalink("ksfo-tower-link", "blue", 180000.0, {leadCallsign}));
    } else if (action == "runway_approach") {
        category = "freeflight";
        categoryZh = "陆基起降";
        actionTitleZh = "KSFO 28R 五边进近着陆";
        winCondition = "complete_runway_approach";
        const TheaterPreset ksfo = resolveTheaterPreset("KSFO");
        th = ksfo;

        // 2.2 km SE along extended centerline (back-course 117.90 deg) on 3.0 deg glideslope
        double appLat = ksfo.latDeg, appLon = ksfo.lonDeg;
        offsetGeodeticDeg(ksfo.latDeg, ksfo.lonDeg, wrapDeg360(ksfo.headingDeg + 180.0), 2200.0, appLat, appLon);
        const double appAltM = 4.26 + 2200.0 * std::tan(3.0 * effects::carrier_math::kDegToRad);

        subtitleZh = "旧金山国际机场 28R 跑道 · " + acLabel + " 2.2 km 3° 下滑道进近接地擦烟";
        summaryZh = subtitleZh + "，精准对准混凝土跑道接地带与轮胎摩擦烟雾。";

        core::Json bp;
        bp.set("patrol_heading_deg", ksfo.headingDeg);
        bp.set("patrol_altitude_m", 15.0);
        bp.set("patrol_speed_ms", 72.0);
        bp.set("radar_search", false);

        core::Json ac;
        ac.set("callsign", leadCallsign);
        ac.set("type", acFull);
        ac.set("side", "blue");
        ac.set("latitude_deg", appLat);
        ac.set("longitude_deg", appLon);
        ac.set("altitude_msl_m", appAltM);
        ac.set("heading_deg", ksfo.headingDeg);
        ac.set("airspeed_ms", 74.0);
        ac.set("loadout", "");
        ac.set("fuel_fraction", 0.35);
        ac.set("behavior", "bvr_patrol");
        ac.set("behavior_params", std::move(bp));
        aircraftArr.push(std::move(ac));
        datalinksArr.push(makeDatalink("ksfo-app-link", "blue", 180000.0, {leadCallsign}));
    } else {
        // Default: free_flight scenic sortie + echelon wingman
        category = "freeflight";
        categoryZh = "自由出击";
        actionTitleZh = "自由飞行与编队巡航";
        winCondition = "complete_free_flight";
        const double cruiseAltM = th.hasCarrier ? 1200.0 : (th.id == "KSFO" ? 1500.0 : 6500.0);
        const double cruiseSpdMs = isLargeNonCarrierAirframe(acShort) ? 205.0 : 240.0;

        subtitleZh = th.titleZh + " · " + acLabel + " 双机自由巡航与云海穿行";
        summaryZh = subtitleZh + "，自由切换写实与 Tacview 态势模式观察真实空气动力响应。";

        double wLat = th.latDeg, wLon = th.lonDeg;
        offsetGeodeticDeg(th.latDeg, th.lonDeg, wrapDeg360(th.headingDeg + 135.0), 140.0, wLat, wLon);

        auto buildCruiser = [&](const std::string& cs, const std::string& type, double lat, double lon) {
            core::Json bp;
            bp.set("patrol_heading_deg", th.headingDeg);
            bp.set("patrol_altitude_m", cruiseAltM);
            bp.set("patrol_speed_ms", cruiseSpdMs);
            bp.set("radar_search", false);

            core::Json ac;
            ac.set("callsign", cs);
            ac.set("type", type);
            ac.set("side", playerSide);
            ac.set("latitude_deg", lat);
            ac.set("longitude_deg", lon);
            ac.set("altitude_msl_m", cruiseAltM);
            ac.set("heading_deg", th.headingDeg);
            ac.set("airspeed_ms", cruiseSpdMs);
            ac.set("loadout", "");
            ac.set("fuel_fraction", 0.78);
            ac.set("behavior", "bvr_patrol");
            ac.set("behavior_params", std::move(bp));
            return ac;
        };

        aircraftArr.push(buildCruiser(leadCallsign, acFull, th.latDeg, th.lonDeg));
        aircraftArr.push(buildCruiser(wingCallsign, wingType, wLat, wLon));
        datalinksArr.push(makeDatalink("free-flight-link", playerSide, 240000.0, {leadCallsign, wingCallsign}));
    }

    std::string scenarioId = "quick_" + toLowerAscii(th.id) + "_" + acShort + "_" + action;
    for (char& ch : scenarioId) {
        if (!((ch >= 'a' && ch <= 'z') || (ch >= '0' && ch <= '9') || ch == '_')) ch = '_';
    }

    core::Json worldObj;
    worldObj.set("dt", 1.0 / 120.0);
    worldObj.set("frame_skip", 2);
    worldObj.set("seed", 701);
    worldObj.set("destruction_mode", "lightweight_debris");

    core::Json envObj;
    envObj.set("weather_preset", weather);
    envObj.set("cloud_cover", wEnv.cloudCover);
    envObj.set("cloud_base_m", wEnv.cloudBaseM);
    envObj.set("visibility_m", wEnv.visibilityM);
    envObj.set("wind_direction_deg", th.headingDeg);
    envObj.set("wind_speed_ms", th.hasCarrier ? 6.0 : 5.0);
    envObj.set("precipitation", wEnv.precipitation);
    envObj.set("sea_state", seaState);
    envObj.set("solar_local_hours", solarLocal);

    core::Json theatreObj;
    theatreObj.set("name", th.theatreNameEn);
    theatreObj.set("center_lat_deg", th.latDeg);
    theatreObj.set("center_lon_deg", th.lonDeg);

    core::Json criteriaObj;
    criteriaObj.set("win_condition", winCondition);
    criteriaObj.set("max_duration_s", durationS);
    core::Json metricsArr(core::Json::Array{});
    metricsArr.push("fuel_remaining_kg");
    criteriaObj.set("debrief_metrics", std::move(metricsArr));

    core::Json root;
    root.set("schema", "fsim.scenario.v1");
    root.set("id", scenarioId);
    root.set("title_zh", th.titleZh + " · " + acLabel + " " + actionTitleZh);
    root.set("title_en", "Quick Sortie: " + th.id + " / " + toUpperAscii(acShort) + " / " + action);
    root.set("subtitle_zh", subtitleZh);
    root.set("summary_zh", summaryZh);
    root.set("category", category);
    root.set("category_zh", categoryZh);
    root.set("location_label", th.locationLabel);
    root.set("local_solar_hour", solarLocal);
    root.set("weather", weather);
    root.set("primary_carrier_class", th.primaryCarrierClass);
    root.set("difficulty", "custom");
    root.set("recommended_view_mode", recViewMode);
    root.set("duration_s", durationS);
    root.set("world", std::move(worldObj));
    root.set("environment", std::move(envObj));
    root.set("theatre", std::move(theatreObj));
    root.set("teams", std::move(teamsArr));
    if (!carriersArr.asArray().empty()) {
        root.set("carriers", std::move(carriersArr));
    }
    root.set("datalinks", std::move(datalinksArr));
    root.set("c2_roles", core::Json(core::Json::Array{}));
    root.set("aircraft", std::move(aircraftArr));
    root.set("criteria", std::move(criteriaObj));
    return root.dump();
}

std::unique_ptr<IViewerSessionSource> ScenarioLoader::launchQuickSortie(const QuickSortieSpec& spec,
                                                                        const ScenarioLaunchConfig& cfg,
                                                                        ScenarioMetadata& outMeta,
                                                                        std::string& statusOut,
                                                                        std::string& errorOut) {
    stop();

    const std::string jsonText = buildQuickSortieJson(spec);
    std::error_code ec;
    const auto tempDir = std::filesystem::temp_directory_path(ec) / "fsim_quick_sortie";
    std::filesystem::create_directories(tempDir, ec);
    const auto stamp = static_cast<unsigned long long>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
    const auto tempPath = tempDir / ("quick_sortie_" + std::to_string(stamp) + "_" + std::to_string(launchSeq_ + 1u) + ".json");

    {
        std::ofstream out(tempPath, std::ios::binary | std::ios::trunc);
        if (!out) {
            errorOut = "cannot write temporary quick-sortie scenario: " + tempPath.string();
            return nullptr;
        }
        out.write(jsonText.data(), static_cast<std::streamsize>(jsonText.size()));
        if (!out.good()) {
            errorOut = "failed writing temporary quick-sortie scenario: " + tempPath.string();
            return nullptr;
        }
    }

    std::string parseErr;
    if (!parseScenarioMetadata(tempPath, outMeta, &parseErr)) {
        std::filesystem::remove(tempPath, ec);
        errorOut = "generated quick-sortie scenario failed validation: " + parseErr;
        return nullptr;
    }

    ui::ScenarioLaunchRequest req{};
    req.scenarioId = outMeta.id;
    req.filePath = tempPath;
    req.weatherOverride = normalizeWeatherPreset(spec.weatherPreset);
    req.viewMode = spec.viewMode;
    req.recordFsrec = spec.recordFsrec;

    ui::ScenarioCard launchedCard{};
    auto session = launch(req, cfg, launchedCard, statusOut, errorOut);
    if (!session) {
        std::filesystem::remove(tempPath, ec);
        return nullptr;
    }
    tempSortieJsonPath_ = tempPath;
    return session;
}

std::unique_ptr<IViewerSessionSource> ScenarioLoader::launchQuickSortie(const QuickSortieSpec& spec,
                                                                        const ScenarioLaunchConfig& cfg,
                                                                        ui::ScenarioCard& outCard,
                                                                        std::string& statusOut,
                                                                        std::string& errorOut) {
    ScenarioMetadata meta{};
    auto session = launchQuickSortie(spec, cfg, meta, statusOut, errorOut);
    if (session) {
        outCard = meta.toScenarioCard();
    }
    return session;
}

std::filesystem::path ScenarioLoader::findRecordingsDir(const std::filesystem::path& explicitDir) {
    std::error_code ec;
    if (!explicitDir.empty() && std::filesystem::is_directory(explicitDir, ec)) {
        return std::filesystem::weakly_canonical(explicitDir, ec);
    }

    const std::filesystem::path exeDir = platform::executableDir();
    const std::filesystem::path cwd = std::filesystem::current_path(ec);
    const std::filesystem::path candidates[] = {
        cwd / "recordings",
        exeDir / ".." / "recordings",
        exeDir / ".." / "share" / "flightsim" / "recordings",
        exeDir / ".." / ".." / "recordings",
        exeDir / ".." / ".." / ".." / "recordings",
    };
    for (const auto& c : candidates) {
        if (directoryHasExtension(c, ".fsrec")) return std::filesystem::weakly_canonical(c, ec);
    }
    for (const auto& c : candidates) {
        if (!c.empty() && std::filesystem::is_directory(c, ec)) return std::filesystem::weakly_canonical(c, ec);
    }
    return {};
}

bool ScenarioLoader::lookupBuiltinReplayCatalog(const std::string& stem, ReplayEntry& out) {
    const std::string key = toLowerAscii(stem);
    if (key == "plan_carriers_cv16_cv17_cv18") {
        out = ReplayEntry{};
        out.id = "plan_carriers_cv16_cv17_cv18";
        out.titleZh = "中国海军三航母编队起降实录 (辽宁 / 山东 / 福建舰)";
        out.subtitleZh = "南海三级海况 · 14°/12° 滑跃起飞、003型三电磁弹射与四道阻拦索着舰全流程";
        out.category = "carrier";
        out.durationS = 38.0;
        out.originLatDeg = 22.0;
        out.originLonDeg = 115.0;
        out.defaultLocalSolarHour = 14.2;
        out.defaultWeather = "few";
        out.entityCount = 7u;
        out.carrierCount = 3u;
        out.highlightsZh = {
            "辽宁舰16号 14°滑跃",
            "山东舰17号 双层舰桥",
            "福建舰18号 3电磁弹射",
            "四道索阻拦着舰"
        };
        out.chapters = {
            { 4.1, 0, "辽宁舰16号 14°滑跃满加力起飞",    0.0, 148.0, 14.0},
            { 6.7, 2, "山东舰17号 重载位12°滑跃",         0.0, 148.0, 14.0},
            { 1.8, 3, "福建舰18号 电磁弹射起飞",          0.0, 148.0, 14.0},
            {24.0, 1, "辽宁舰四道索阻拦着舰",             0.0, 148.0, 14.0},
            {12.0, 5, "山东舰17号 双层舰桥与甲板检视",  115.0,  38.0, 19.0},
            { 9.2, 6, "福建舰18号 隐身舰岛与相控阵检视", 135.0,  42.0, 20.0},
        };
        return true;
    }
    if (key == "carrier_case1_trap") {
        out = ReplayEntry{};
        out.id = "carrier_case1_trap";
        out.titleZh = "美国海军双航母弹射与阻拦实录 (福特号 / 尼米兹号)";
        out.subtitleZh = "东太平洋三级海况 · CVN-78 电磁弹射/3道AAG 与 CVN-68 蒸汽弹射/4道Mk7 同场对比";
        out.category = "carrier";
        out.durationS = 38.0;
        out.originLatDeg = 37.35;
        out.originLonDeg = -122.4;
        out.defaultLocalSolarHour = 14.2;
        out.defaultWeather = "few";
        out.entityCount = 5u;
        out.carrierCount = 2u;
        out.highlightsZh = {
            "福特号78 电磁弹射",
            "尼米兹号68 蒸汽弹射",
            "阻拦着舰轮胎擦烟",
            "EA-18G 甲板驻留"
        };
        out.chapters = {
            { 1.6, 1, "福特号78 电磁弹射起飞",           0.0, 148.0, 14.0},
            { 1.6, 2, "尼米兹号68 蒸汽弹射起飞",         0.0, 148.0, 14.0},
            {26.0, 0, "福特号78 三道索阻拦着舰擦烟",     0.0, 148.0, 14.0},
            {26.0, 3, "尼米兹号68 四道索阻拦着舰",       0.0, 148.0, 14.0},
            {15.0, 4, "EA-18G 咆哮者甲板驻留检视",     125.0, 215.0, 20.0},
        };
        return true;
    }
    if (key == "tanker_awacs_bvr") {
        out = ReplayEntry{};
        out.id = "tanker_awacs_bvr";
        out.titleZh = "硬管与软管双模空中加油实录 (KC-135R + KC-46A)";
        out.subtitleZh = "千米外 Link-16 真实编队会合 · 伸缩硬管插入翼根受油口与 16 瓣软管锥套对接";
        out.category = "refuel";
        out.durationS = 105.0;
        out.originLatDeg = 37.55;
        out.originLonDeg = -122.4;
        out.defaultLocalSolarHour = 14.2;
        out.defaultWeather = "few";
        out.entityCount = 6u;
        out.carrierCount = 0u;
        out.highlightsZh = {
            "KC-135R 硬管对接 F-15C",
            "KC-46A 软管咬合 F/A-18C",
            "向后下方安全脱离",
            "Link-16 编队会合"
        };
        out.chapters = {
            {72.0, 2, "KC-135R 硬管插入 F-15C 左翼根受油口",   28.0, 138.0, 15.0},
            {86.0, 4, "KC-46A 软管锥套咬合 F/A-18C 机鼻探头",  24.0, 226.0, 11.0},
            {81.0, 2, "硬管受油完成后向后下方安全脱离",        34.0, 142.0, 14.0},
            {15.0, 2, "远距 Link-16 编队会合进近",              0.0, 148.0, 14.0},
        };
        return true;
    }
    if (key == "touchdown_and_midair_collision") {
        out = ReplayEntry{};
        out.id = "touchdown_and_midair_collision";
        out.titleZh = "KSFO 跑道接地擦烟与高速空中碰撞实录";
        out.subtitleZh = "旧金山 28R 混凝土跑道轮胎摩擦烟雾接地与双机近距高速碰撞碎片解体";
        out.category = "special";
        out.durationS = 20.0;
        out.originLatDeg = 37.61;
        out.originLonDeg = -122.4;
        out.defaultLocalSolarHour = 14.2;
        out.defaultWeather = "few";
        out.entityCount = 3u;
        out.carrierCount = 0u;
        out.highlightsZh = {
            "KSFO 28R 跑道接地擦烟",
            "轮胎摩擦物理模型",
            "高速空中物理碰撞",
            "结构残骸解体"
        };
        out.chapters = {
            {7.8, 0, "KSFO 28R 混凝土跑道接地擦烟",         0.0, 148.0, 14.0},
            {7.6, 1, "双机高速空中物理碰撞与残骸解体",       0.0, 148.0, 14.0},
        };
        return true;
    }
    return false;
}

bool ScenarioLoader::resolveReplayEntry(const std::filesystem::path& fsrecPath, ReplayEntry& out) {
    std::error_code ec;
    if (fsrecPath.empty() || !std::filesystem::is_regular_file(fsrecPath, ec)) return false;

    const std::string stem = fsrecPath.stem().string();
    const bool isBuiltin = lookupBuiltinReplayCatalog(stem, out);
    if (!isBuiltin) {
        out = ReplayEntry{};
        out.id = stem;
        out.titleZh = stem;
        out.subtitleZh = "仿真录制回放文件 (.fsrec)";
        out.category = "general";
        out.defaultLocalSolarHour = 14.2;
        out.defaultWeather = "few";
    }
    out.fsrecPath = std::filesystem::weakly_canonical(fsrecPath, ec);
    if (ec) out.fsrecPath = fsrecPath;

    const FsrecProbeSummary probe = probeFsrecSummary(out.fsrecPath);
    if (probe.valid) {
        if (probe.durationS > 0.0) out.durationS = probe.durationS;
        if (probe.entityCount > 0u) out.entityCount = probe.entityCount;
        if (!isBuiltin && probe.hasOrigin) {
            out.originLatDeg = probe.originLatDeg;
            out.originLonDeg = probe.originLonDeg;
        }
    }

    double cLat = 0.0, cLon = 0.0;
    const std::size_t sidecarCarriers = probeCarrierSidecarCount(out.fsrecPath, &cLat, &cLon);
    if (sidecarCarriers > 0u) {
        out.carrierCount = sidecarCarriers;
        if (!isBuiltin) {
            out.category = "carrier";
            if (!probe.hasOrigin) {
                out.originLatDeg = cLat;
                out.originLonDeg = cLon;
            }
        }
    }

    if (!isBuiltin && out.highlightsZh.empty()) {
        char buf[64];
        std::snprintf(buf, sizeof buf, "时长 %.0fs · %zu 实体", out.durationS, out.entityCount);
        out.highlightsZh.push_back(buf);
        if (out.carrierCount > 0u) {
            out.highlightsZh.push_back(std::to_string(out.carrierCount) + " 艘航母编队");
        }
        out.highlightsZh.push_back(formatCoordTag(out.originLatDeg, out.originLonDeg));
    }

    applyMetaSidecarOverride(out.fsrecPath, out);
    return true;
}

std::vector<ReplayEntry> ScenarioLoader::discoverReplays(const std::filesystem::path& recordingsDir) {
    std::vector<ReplayEntry> out;
    const auto dir = findRecordingsDir(recordingsDir);
    std::error_code ec;
    if (dir.empty() || !std::filesystem::is_directory(dir, ec)) return out;

    std::vector<std::filesystem::path> files;
    for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
        if (entry.is_regular_file(ec) && entry.path().extension() == ".fsrec") {
            files.push_back(entry.path());
        }
    }
    std::sort(files.begin(), files.end());

    for (const auto& f : files) {
        ReplayEntry re;
        if (resolveReplayEntry(f, re)) {
            out.push_back(std::move(re));
        }
    }

    std::stable_sort(out.begin(), out.end(), [](const ReplayEntry& a, const ReplayEntry& b) {
        const int pa = curatedReplayPriority(a.id);
        const int pb = curatedReplayPriority(b.id);
        if (pa != pb) return pa < pb;
        return a.id < b.id;
    });
    return out;
}

std::filesystem::path ScenarioLoader::findArenaCli(const std::filesystem::path& scenariosDir) {
    std::error_code ec;
    const std::filesystem::path exeDir = platform::executableDir();
    const std::filesystem::path cwd = std::filesystem::current_path(ec);
    std::vector<std::filesystem::path> candidates;
    if (!scenariosDir.empty()) {
        candidates.push_back(scenariosDir.parent_path() / "tools" / "arena" / "fsim_arena_cli.py");
    }
    candidates.push_back(cwd / "tools" / "arena" / "fsim_arena_cli.py");
    candidates.push_back(exeDir / ".." / "tools" / "arena" / "fsim_arena_cli.py");
    candidates.push_back(exeDir / ".." / ".." / ".." / "tools" / "arena" / "fsim_arena_cli.py");

    for (const auto& c : candidates) {
        if (!c.empty() && std::filesystem::is_regular_file(c, ec)) {
            return std::filesystem::weakly_canonical(c, ec);
        }
    }
    return {};
}

bool ScenarioLoader::findPythonRuntime(std::filesystem::path& pythonExe, std::filesystem::path& pythonPkgDir) {
    std::error_code ec;
    const std::filesystem::path exeDir = platform::executableDir();
    const std::filesystem::path metaCandidates[] = {
        exeDir / ".." / "python" / "fsim-python.json",
        exeDir / ".." / ".." / "ucrt64-headless" / "python" / "fsim-python.json",
        exeDir / ".." / ".." / "ucrt64-release" / "python" / "fsim-python.json",
    };

    for (const auto& meta : metaCandidates) {
        if (!std::filesystem::is_regular_file(meta, ec)) continue;
        try {
            std::ifstream in(meta, std::ios::binary);
            if (!in) continue;
            const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
            const core::Json doc = core::Json::parse(text, meta.string());
            const std::filesystem::path exe(doc.string("executable", ""));
            const std::filesystem::path pkgDir = meta.parent_path();
            if (!exe.empty() && std::filesystem::is_regular_file(exe, ec) &&
                std::filesystem::is_directory(pkgDir / "fsim", ec)) {
                pythonExe = exe;
                pythonPkgDir = std::filesystem::weakly_canonical(pkgDir, ec);
                return true;
            }
        } catch (...) {
        }
    }
    return false;
}

std::unique_ptr<IViewerSessionSource> ScenarioLoader::launch(const ui::ScenarioLaunchRequest& req,
                                                             const ScenarioLaunchConfig& cfg,
                                                             ui::ScenarioCard& outCard,
                                                             std::string& statusOut,
                                                             std::string& errorOut) {
    stop();

    std::string parseErr;
    if (!req.filePath.empty() && std::filesystem::is_regular_file(req.filePath)) {
        if (!ui::ScenarioHubGui::parseScenarioCard(req.filePath, outCard, &parseErr)) {
            errorOut = "invalid scenario file: " + parseErr;
            return nullptr;
        }
    } else if (!resolveScenario(req.scenarioId, cfg.scenariosDir, outCard, parseErr)) {
        errorOut = parseErr;
        return nullptr;
    }

    ++launchSeq_;
    const auto stamp = static_cast<unsigned long long>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
    char worldBuf[96];
    std::snprintf(worldBuf, sizeof worldBuf, "hub-%s-%llu", outCard.id.c_str(), stamp ^ launchSeq_);
    std::string worldName(worldBuf);
    for (char& ch : worldName) {
        if (!((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') || ch == '-' || ch == '_')) {
            ch = '-';
        }
    }
    if (worldName.size() > 48u) worldName.resize(48u);

    // Strategy 1: Launch full multi-aircraft tactical scenario via tools/arena/fsim_arena_cli.py
    activeScenarioPath_ = outCard.filePath;
    liveCarriersPath_.clear();
    std::filesystem::path pyExe, pyPkgDir;
    const auto cliPath = findArenaCli(outCard.filePath.parent_path());
    if (!cliPath.empty() && findPythonRuntime(pyExe, pyPkgDir)) {
        std::error_code tmpEc;
        const auto liveCarrierDir = std::filesystem::temp_directory_path(tmpEc);
        const auto liveCarrierFile = liveCarrierDir / (worldName + ".carriers.live.json");
        std::vector<std::string> args{
            "-B", cliPath.string(), "run", outCard.filePath.string(),
            "--publish", "--world", worldName, "--realtime",
            "--python-path", pyPkgDir.string(),
            "--live-carriers", liveCarrierFile.string(),
        };
        if (!req.weatherOverride.empty()) {
            args.push_back("--weather");
            args.push_back(req.weatherOverride);
        }
        if (!req.loadoutOverride.empty()) {
            args.push_back("--loadout");
            args.push_back(req.loadoutOverride);
        }
        if (req.recordFsrec) {
            std::filesystem::path recDir = cfg.recordingsDir.empty()
                ? findRecordingsDir()
                : cfg.recordingsDir;
            if (recDir.empty()) {
                recDir = outCard.filePath.parent_path().parent_path() / "recordings";
            }
            std::error_code ec;
            std::filesystem::create_directories(recDir, ec);
            const auto recFile = recDir / (worldName + ".fsrec");
            args.push_back("--record");
            args.push_back(recFile.string());
        }
        if (managedPublisher_.start(pyExe, args)) {
            publisherActive_ = true;
            liveCarriersPath_ = liveCarrierFile;
            statusOut = "已启动实时战术想定：" + outCard.titleZh;
            LOG_INFO("hub") << "launched arena scenario '" << outCard.id << "' on world '" << worldName << "'";
            return std::make_unique<LiveMirrorSessionSource>(cfg.capacity, worldName, outCard.titleZh);
        }
        LOG_WARN("hub") << "arena CLI launch failed; falling back to flightsim-demo";
    }

    // Strategy 2: Zero-Python fallback via flightsim-demo.exe configured to scenario theatre & primary aircraft
    const std::string primary = outCard.primaryAircraft.empty() ? "f16c" : outCard.primaryAircraft;
    const std::size_t count = std::clamp<std::size_t>(outCard.aircraftCount, 1u, 16u);
    std::vector<std::string> demoArgs{
        "--aircraft", primary,
        "--vehicles", std::to_string(count),
        "--workers", "0",
        "--dt", formatNumber(1.0 / 120.0),
        "--frame-skip", "2",
        "--seed", std::to_string(100u + launchSeq_),
        "--throttle", "0.75",
        "--speed", formatNumber(std::max(70.0, outCard.primaryAirspeedMs)),
        "--time-factor", "1",
        "--lat", formatNumber(outCard.centerLatDeg),
        "--lon", formatNumber(outCard.centerLonDeg),
        "--alt", formatNumber(std::max(500.0, outCard.primaryAltitudeM)),
        "--spread", "0.025",
        "--elevation", cfg.hasTerrain ? cfg.elevationUrl : std::string("none"),
        "--terrain-zoom", std::to_string(cfg.terrainZoom),
        "--tile-cache", cfg.tileCache.string(),
        cfg.offline ? "--offline" : "--online",
    };
    if (!cfg.jsbsimRoot.empty()) {
        demoArgs.push_back("--jsbsim-root");
        demoArgs.push_back(cfg.jsbsimRoot.string());
    }
    for (const auto& dir : cfg.assetDirs) {
        demoArgs.push_back("--assets");
        demoArgs.push_back(dir);
    }
#ifdef _WIN32
    const auto demoExe = platform::executableDir() / "flightsim-demo.exe";
#else
    const auto demoExe = platform::executableDir() / "flightsim-demo";
#endif
    auto runner = DemoLink::launch(demoExe, std::move(demoArgs), 1.0, false, 60.0);
    if (!runner) {
        errorOut = "failed to launch scenario publisher (both arena CLI and flightsim-demo unavailable)";
        return nullptr;
    }
    statusOut = "已启动基础飞行想定：" + outCard.titleZh + " (flightsim-demo)";
    return std::make_unique<DemoSessionSource>(std::move(runner), primary);
}

void ScenarioLoader::stop() noexcept {
    if (publisherActive_) {
        managedPublisher_.finish(2.0);
        publisherActive_ = false;
    }
    if (!liveCarriersPath_.empty()) {
        std::error_code ec;
        std::filesystem::remove(liveCarriersPath_, ec);
        liveCarriersPath_.clear();
    }
    if (!tempSortieJsonPath_.empty()) {
        std::error_code ec;
        std::filesystem::remove(tempSortieJsonPath_, ec);
        tempSortieJsonPath_.clear();
    }
    activeScenarioPath_.clear();
}

bool ScenarioLoader::hasManagedPublisher() noexcept {
    if (!publisherActive_) return false;
    int exitCode = 0;
    if (!managedPublisher_.alive(exitCode)) {
        publisherActive_ = false;
        return false;
    }
    return true;
}

namespace {

void readDoubleArray(const core::Json& node, double* out, std::size_t count) noexcept {
    if (!node.isArray()) return;
    const auto& arr = node.asArray();
    for (std::size_t i = 0; i < count && i < arr.size(); ++i) {
        if (arr[i].isNumber()) out[i] = arr[i].asNumber();
    }
}

void orthonormalizeRotation(double R[9]) noexcept {
    // Columns 0, 1, 2 of row-major 3x3 matrix
    auto normCol = [&](int c) {
        const double len = std::sqrt(R[0 * 3 + c] * R[0 * 3 + c] +
                                     R[1 * 3 + c] * R[1 * 3 + c] +
                                     R[2 * 3 + c] * R[2 * 3 + c]);
        if (len > 1e-9) {
            R[0 * 3 + c] /= len;
            R[1 * 3 + c] /= len;
            R[2 * 3 + c] /= len;
        }
    };
    normCol(0);
    const double d01 = R[0] * R[1] + R[3] * R[4] + R[6] * R[7];
    R[1] -= d01 * R[0];
    R[4] -= d01 * R[3];
    R[7] -= d01 * R[6];
    normCol(1);
    R[2] = R[3] * R[7] - R[6] * R[4];
    R[5] = R[6] * R[1] - R[0] * R[7];
    R[8] = R[0] * R[4] - R[3] * R[1];
    normCol(2);
}

void resolveCarrierPlaybackGeometry(effects::CarrierState& st, const core::Json& cNode,
                                    const std::string& fallbackName = "CVN-78") {
    std::string rawName = cNode.string("name", "");
    if (rawName.empty()) rawName = cNode.string("id", "");
    st.name = rawName.empty() ? fallbackName : rawName;

    effects::CarrierClass cls = effects::CarrierClass::FordCvn78;
    if (!effects::tryResolveCarrierClass(st.name, cls)) {
        cls = effects::CarrierClass::FordCvn78;
    }
    st.geometry = effects::makeCarrierGeometry(cls);

    // Honor explicit geometry overrides if authored in JSON sidecar/scenario
    if (cNode.has("deck_height_msl_m")) st.geometry.deckHeightMslM = cNode.number("deck_height_msl_m", st.geometry.deckHeightMslM);
    if (cNode.has("angled_deck_deg")) st.geometry.angledDeckDeg = cNode.number("angled_deck_deg", st.geometry.angledDeckDeg);
    if (cNode.has("length_m")) st.geometry.lengthM = cNode.number("length_m", st.geometry.lengthM);
    if (cNode.has("flight_deck_width_m")) st.geometry.flightDeckWidthM = cNode.number("flight_deck_width_m", st.geometry.flightDeckWidthM);
}

double lerpAngleRad(double a0, double a1, double alpha) noexcept {
    constexpr double kTwoPi = 2.0 * effects::carrier_math::kPi;
    double d = std::fmod(a1 - a0 + effects::carrier_math::kPi, kTwoPi);
    if (d < 0.0) d += kTwoPi;
    d -= effects::carrier_math::kPi;
    return a0 + d * alpha;
}

} // namespace

bool CarrierPlaybackTrack::loadSidecar(const std::filesystem::path& fsrecPath) {
    clear();
    if (fsrecPath.empty()) return false;
    std::error_code ec;
    std::filesystem::path sidecar = fsrecPath;
    sidecar += ".carriers.json";
    if (!std::filesystem::is_regular_file(sidecar, ec)) {
        sidecar = fsrecPath;
        sidecar.replace_extension(".carriers.json");
        if (!std::filesystem::is_regular_file(sidecar, ec)) return false;
    }

    try {
        std::ifstream in(sidecar, std::ios::binary);
        if (!in) return false;
        const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
        const core::Json doc = core::Json::parse(text, sidecar.string());
        const core::Json& framesNode = doc.child("frames");
        if (!framesNode.isArray()) return false;

        frames_.reserve(framesNode.asArray().size());
        for (const auto& fNode : framesNode.asArray()) {
            if (!fNode.isObject()) continue;
            Frame fr{};
            fr.simTimeS = fNode.number("t", 0.0);

            const core::Json& cArr = fNode.child("carriers");
            if (cArr.isArray()) {
                for (const auto& cNode : cArr.asArray()) {
                    if (!cNode.isObject()) continue;
                    effects::CarrierState st{};
                    st.id = static_cast<effects::CarrierId>(std::max(1.0, cNode.number("id", 1.0)));
                    resolveCarrierPlaybackGeometry(st, cNode);
                    st.simTimeS = fr.simTimeS;
                    st.latitudeRad = cNode.number("lat_rad", 0.0);
                    st.longitudeRad = cNode.number("lon_rad", 0.0);
                    st.altitudeMslM = cNode.number("alt_m", 0.0);
                    st.rollRad = cNode.number("roll_rad", 0.0);
                    st.pitchRad = cNode.number("pitch_rad", 0.0);
                    st.yawRad = cNode.number("yaw_rad", 0.0);
                    st.steadyHeadingRad = cNode.number("steady_heading_rad", st.yawRad);
                    st.steadySpeedMs = cNode.number("speed_ms", cNode.number("steady_speed_ms", 12.0));
                    st.seaState = static_cast<int>(cNode.number("sea_state", 0.0));
                    effects::carrier_math::eulerToRotationShipToNed(st.rollRad, st.pitchRad, st.yawRad, st.rotationShipToNed);
                    readDoubleArray(cNode.child("pos_ecef"), st.positionEcef, 3u);
                    readDoubleArray(cNode.child("rot_ship_to_ecef"), st.rotationShipToEcef, 9u);
                    orthonormalizeRotation(st.rotationShipToEcef);
                    fr.carriers.push_back(st);
                }
            }

            const core::Json& oArr = fNode.child("overlays");
            if (oArr.isArray()) {
                for (const auto& oNode : oArr.asArray()) {
                    if (!oNode.isObject()) continue;
                    effects::CarrierVisualOverlayState ov{};
                    ov.carrierId = static_cast<effects::CarrierId>(std::max(1.0, oNode.number("carrier_id", 1.0)));
                    ov.meatballNorm = oNode.number("meatball", 0.0);
                    ov.waveOffLights = oNode.boolean("wave_off", false);
                    ov.cutLights = oNode.boolean("cut", false);
                    const core::Json& we = oNode.child("wire_engaged");
                    if (we.isArray()) {
                        for (std::size_t i = 0; i < effects::CarrierGeometry::kWireCount && i < we.asArray().size(); ++i) {
                            if (we.asArray()[i].isBool()) ov.wireEngaged[i] = we.asArray()[i].asBool();
                        }
                    }
                    const core::Json& wh = oNode.child("wire_hook_local");
                    if (wh.isArray()) {
                        for (std::size_t i = 0; i < effects::CarrierGeometry::kWireCount && i < wh.asArray().size(); ++i) {
                            readDoubleArray(wh.asArray()[i], ov.wireHookShipLocal[i].data(), 3u);
                        }
                    }
                    const core::Json& wt = oNode.child("wire_tension_n");
                    if (wt.isArray()) {
                        for (std::size_t i = 0; i < effects::CarrierGeometry::kWireCount && i < wt.asArray().size(); ++i) {
                            if (wt.asArray()[i].isNumber()) ov.wireTensionN[i] = wt.asArray()[i].asNumber();
                        }
                    }
                    const core::Json& cf = oNode.child("cat_firing");
                    if (cf.isArray()) {
                        for (std::size_t i = 0; i < effects::CarrierGeometry::kCatapultCount && i < cf.asArray().size(); ++i) {
                            if (cf.asArray()[i].isBool()) ov.catapultFiring[i] = cf.asArray()[i].asBool();
                        }
                    }
                    const core::Json& cp = oNode.child("cat_progress");
                    if (cp.isArray()) {
                        for (std::size_t i = 0; i < effects::CarrierGeometry::kCatapultCount && i < cp.asArray().size(); ++i) {
                            if (cp.asArray()[i].isNumber()) ov.catapultShuttleProgress[i] = cp.asArray()[i].asNumber();
                        }
                    }
                    fr.overlays.push_back(ov);
                }
            }

            const core::Json& hArr = fNode.child("hooks");
            if (hArr.isArray()) {
                for (const auto& hNode : hArr.asArray()) {
                    if (!hNode.isObject()) continue;
                    HookSample hs{};
                    hs.slot = static_cast<std::size_t>(std::max(0.0, hNode.number("slot", 0.0)));
                    hs.deployed01 = std::clamp(hNode.number("deployed", 0.0), 0.0, 1.0);
                    fr.hooks.push_back(hs);
                }
            }

            frames_.push_back(std::move(fr));
        }
        std::sort(frames_.begin(), frames_.end(), [](const Frame& a, const Frame& b) {
            return a.simTimeS < b.simTimeS;
        });
        if (!frames_.empty()) {
            LOG_INFO("viewer") << "loaded carrier playback sidecar '" << sidecar.filename().string()
                               << "' (" << frames_.size() << " keyframes)";
            return true;
        }
    } catch (const std::exception& ex) {
        LOG_WARN("viewer") << "failed to parse carrier sidecar '" << sidecar.string() << "': " << ex.what();
    }
    return false;
}

bool CarrierPlaybackTrack::loadScenarioCarriers(const std::filesystem::path& scenarioJsonPath) {
    clear();
    std::error_code ec;
    if (scenarioJsonPath.empty() || !std::filesystem::is_regular_file(scenarioJsonPath, ec)) return false;

    try {
        std::ifstream in(scenarioJsonPath, std::ios::binary);
        if (!in) return false;
        const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
        const core::Json doc = core::Json::parse(text, scenarioJsonPath.string());
        const core::Json& cArr = doc.child("carriers");
        if (!cArr.isArray() || cArr.asArray().empty()) return false;

        Frame fr{};
        fr.simTimeS = 0.0;
        effects::CarrierId nextId = 1;
        for (const auto& cNode : cArr.asArray()) {
            if (!cNode.isObject()) continue;
            effects::CarrierState st{};
            st.id = nextId++;
            resolveCarrierPlaybackGeometry(st, cNode);
            st.latitudeRad = cNode.number("latitude_deg", 0.0) * effects::carrier_math::kDegToRad;
            st.longitudeRad = cNode.number("longitude_deg", 0.0) * effects::carrier_math::kDegToRad;
            st.altitudeMslM = cNode.number("altitude_msl_m", 0.0);
            st.steadyHeadingRad = cNode.number("heading_deg", 0.0) * effects::carrier_math::kDegToRad;
            st.yawRad = st.steadyHeadingRad;
            st.steadySpeedMs = cNode.number("speed_ms", 0.0);
            st.seaState = static_cast<int>(cNode.number("sea_state", 0.0));
            effects::carrier_math::geodeticToEcef(st.latitudeRad, st.longitudeRad, st.altitudeMslM, st.positionEcef);
            double rNedToEcef[9];
            effects::carrier_math::nedToEcefMatrix(st.latitudeRad, st.longitudeRad, rNedToEcef);
            effects::carrier_math::eulerToRotationShipToNed(0.0, 0.0, st.yawRad, st.rotationShipToNed);
            effects::carrier_math::mulMat3(rNedToEcef, st.rotationShipToNed, st.rotationShipToEcef);
            fr.carriers.push_back(st);

            effects::CarrierVisualOverlayState ov{};
            ov.carrierId = st.id;
            fr.overlays.push_back(ov);
        }
        if (!fr.carriers.empty()) {
            frames_.push_back(std::move(fr));
            return true;
        }
    } catch (const std::exception& ex) {
        LOG_WARN("viewer") << "failed to parse scenario carriers from '" << scenarioJsonPath.string() << "': " << ex.what();
    }
    return false;
}

bool CarrierPlaybackTrack::pollLiveCarriers(const std::filesystem::path& liveCarriersJsonPath) {
    std::error_code ec;
    if (liveCarriersJsonPath.empty() || !std::filesystem::is_regular_file(liveCarriersJsonPath, ec)) return false;
    try {
        std::ifstream in(liveCarriersJsonPath, std::ios::binary);
        if (!in) return false;
        const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
        if (text.empty()) return false;
        const core::Json doc = core::Json::parse(text, liveCarriersJsonPath.string());
        const core::Json& framesNode = doc.child("frames");
        if (!framesNode.isArray() || framesNode.asArray().empty()) return false;
        const auto& fNode = framesNode.asArray().back();
        if (!fNode.isObject()) return false;

        Frame fr{};
        fr.simTimeS = fNode.number("t", 0.0);
        const core::Json& cArr = fNode.child("carriers");
        if (cArr.isArray()) {
            for (const auto& cNode : cArr.asArray()) {
                if (!cNode.isObject()) continue;
                effects::CarrierState st{};
                st.id = static_cast<effects::CarrierId>(std::max(1.0, cNode.number("id", 1.0)));
                resolveCarrierPlaybackGeometry(st, cNode);
                st.simTimeS = fr.simTimeS;
                st.latitudeRad = cNode.number("lat_rad", 0.0);
                st.longitudeRad = cNode.number("lon_rad", 0.0);
                st.altitudeMslM = cNode.number("alt_m", 0.0);
                st.rollRad = cNode.number("roll_rad", 0.0);
                st.pitchRad = cNode.number("pitch_rad", 0.0);
                st.yawRad = cNode.number("yaw_rad", 0.0);
                st.steadyHeadingRad = cNode.number("steady_heading_rad", st.yawRad);
                st.steadySpeedMs = cNode.number("speed_ms", cNode.number("steady_speed_ms", 12.0));
                st.seaState = static_cast<int>(cNode.number("sea_state", 0.0));
                effects::carrier_math::eulerToRotationShipToNed(st.rollRad, st.pitchRad, st.yawRad, st.rotationShipToNed);
                readDoubleArray(cNode.child("pos_ecef"), st.positionEcef, 3u);
                readDoubleArray(cNode.child("rot_ship_to_ecef"), st.rotationShipToEcef, 9u);
                orthonormalizeRotation(st.rotationShipToEcef);
                fr.carriers.push_back(st);
            }
        }
        const core::Json& oArr = fNode.child("overlays");
        if (oArr.isArray()) {
            for (const auto& oNode : oArr.asArray()) {
                if (!oNode.isObject()) continue;
                effects::CarrierVisualOverlayState ov{};
                ov.carrierId = static_cast<effects::CarrierId>(std::max(1.0, oNode.number("carrier_id", 1.0)));
                ov.meatballNorm = oNode.number("meatball", 0.0);
                ov.waveOffLights = oNode.boolean("wave_off", false);
                ov.cutLights = oNode.boolean("cut", false);
                const core::Json& we = oNode.child("wire_engaged");
                if (we.isArray()) {
                    for (std::size_t i = 0; i < effects::CarrierGeometry::kWireCount && i < we.asArray().size(); ++i) {
                        if (we.asArray()[i].isBool()) ov.wireEngaged[i] = we.asArray()[i].asBool();
                    }
                }
                const core::Json& wh = oNode.child("wire_hook_local");
                if (wh.isArray()) {
                    for (std::size_t i = 0; i < effects::CarrierGeometry::kWireCount && i < wh.asArray().size(); ++i) {
                        readDoubleArray(wh.asArray()[i], ov.wireHookShipLocal[i].data(), 3u);
                    }
                }
                const core::Json& wt = oNode.child("wire_tension_n");
                if (wt.isArray()) {
                    for (std::size_t i = 0; i < effects::CarrierGeometry::kWireCount && i < wt.asArray().size(); ++i) {
                        if (wt.asArray()[i].isNumber()) ov.wireTensionN[i] = wt.asArray()[i].asNumber();
                    }
                }
                const core::Json& cf = oNode.child("cat_firing");
                if (cf.isArray()) {
                    for (std::size_t i = 0; i < effects::CarrierGeometry::kCatapultCount && i < cf.asArray().size(); ++i) {
                        if (cf.asArray()[i].isBool()) ov.catapultFiring[i] = cf.asArray()[i].asBool();
                    }
                }
                const core::Json& cp = oNode.child("cat_progress");
                if (cp.isArray()) {
                    for (std::size_t i = 0; i < effects::CarrierGeometry::kCatapultCount && i < cp.asArray().size(); ++i) {
                        if (cp.asArray()[i].isNumber()) ov.catapultShuttleProgress[i] = cp.asArray()[i].asNumber();
                    }
                }
                fr.overlays.push_back(ov);
            }
        }
        const core::Json& hArr = fNode.child("hooks");
        if (hArr.isArray()) {
            for (const auto& hNode : hArr.asArray()) {
                if (!hNode.isObject()) continue;
                HookSample hs{};
                hs.slot = static_cast<std::size_t>(std::max(0.0, hNode.number("slot", 0.0)));
                hs.deployed01 = std::clamp(hNode.number("deployed", 0.0), 0.0, 1.0);
                fr.hooks.push_back(hs);
            }
        }
        if (!fr.carriers.empty()) {
            frames_.clear();
            frames_.push_back(std::move(fr));
            return true;
        }
    } catch (...) {
    }
    return false;
}

void CarrierPlaybackTrack::sample(double simTimeS,
                                  std::vector<effects::CarrierState>& carriersOut,
                                  std::vector<effects::CarrierVisualOverlayState>& overlaysOut,
                                  std::vector<HookSample>& hooksOut) const {
    carriersOut.clear();
    overlaysOut.clear();
    hooksOut.clear();
    if (frames_.empty()) return;

    if (frames_.size() == 1u || simTimeS <= frames_.front().simTimeS) {
        carriersOut = frames_.front().carriers;
        overlaysOut = frames_.front().overlays;
        hooksOut = frames_.front().hooks;
        return;
    }
    if (simTimeS >= frames_.back().simTimeS) {
        carriersOut = frames_.back().carriers;
        overlaysOut = frames_.back().overlays;
        hooksOut = frames_.back().hooks;
        return;
    }

    const auto it = std::upper_bound(frames_.begin(), frames_.end(), simTimeS,
                                     [](double t, const Frame& f) { return t < f.simTimeS; });
    const Frame& f1 = *it;
    const Frame& f0 = *(it - 1);
    const double span = std::max(f1.simTimeS - f0.simTimeS, 1e-6);
    const double alpha = std::clamp((simTimeS - f0.simTimeS) / span, 0.0, 1.0);

    carriersOut = f0.carriers;
    for (std::size_t i = 0; i < carriersOut.size() && i < f1.carriers.size(); ++i) {
        if (carriersOut[i].id != f1.carriers[i].id) continue;
        carriersOut[i].latitudeRad = f0.carriers[i].latitudeRad * (1.0 - alpha) + f1.carriers[i].latitudeRad * alpha;
        carriersOut[i].longitudeRad = f0.carriers[i].longitudeRad * (1.0 - alpha) + f1.carriers[i].longitudeRad * alpha;
        carriersOut[i].altitudeMslM = f0.carriers[i].altitudeMslM * (1.0 - alpha) + f1.carriers[i].altitudeMslM * alpha;
        carriersOut[i].rollRad = f0.carriers[i].rollRad * (1.0 - alpha) + f1.carriers[i].rollRad * alpha;
        carriersOut[i].pitchRad = f0.carriers[i].pitchRad * (1.0 - alpha) + f1.carriers[i].pitchRad * alpha;
        carriersOut[i].yawRad = lerpAngleRad(f0.carriers[i].yawRad, f1.carriers[i].yawRad, alpha);
        effects::carrier_math::eulerToRotationShipToNed(
            carriersOut[i].rollRad, carriersOut[i].pitchRad, carriersOut[i].yawRad,
            carriersOut[i].rotationShipToNed);
        for (int k = 0; k < 3; ++k) {
            carriersOut[i].positionEcef[k] =
                f0.carriers[i].positionEcef[k] * (1.0 - alpha) + f1.carriers[i].positionEcef[k] * alpha;
        }
        for (int k = 0; k < 9; ++k) {
            carriersOut[i].rotationShipToEcef[k] =
                f0.carriers[i].rotationShipToEcef[k] * (1.0 - alpha) + f1.carriers[i].rotationShipToEcef[k] * alpha;
        }
        orthonormalizeRotation(carriersOut[i].rotationShipToEcef);
        carriersOut[i].simTimeS = simTimeS;
    }

    overlaysOut = f0.overlays;
    for (std::size_t i = 0; i < overlaysOut.size() && i < f1.overlays.size(); ++i) {
        if (overlaysOut[i].carrierId != f1.overlays[i].carrierId) continue;
        overlaysOut[i].meatballNorm =
            f0.overlays[i].meatballNorm * (1.0 - alpha) + f1.overlays[i].meatballNorm * alpha;
        for (std::size_t w = 0; w < effects::CarrierGeometry::kWireCount; ++w) {
            if (f0.overlays[i].wireEngaged[w] && f1.overlays[i].wireEngaged[w]) {
                for (std::size_t k = 0; k < 3u; ++k) {
                    overlaysOut[i].wireHookShipLocal[w][k] =
                        f0.overlays[i].wireHookShipLocal[w][k] * (1.0 - alpha) +
                        f1.overlays[i].wireHookShipLocal[w][k] * alpha;
                }
                overlaysOut[i].wireTensionN[w] =
                    f0.overlays[i].wireTensionN[w] * (1.0 - alpha) + f1.overlays[i].wireTensionN[w] * alpha;
            }
        }
        for (std::size_t c = 0; c < effects::CarrierGeometry::kCatapultCount; ++c) {
            if (f0.overlays[i].catapultFiring[c] && f1.overlays[i].catapultFiring[c]) {
                overlaysOut[i].catapultShuttleProgress[c] =
                    f0.overlays[i].catapultShuttleProgress[c] * (1.0 - alpha) +
                    f1.overlays[i].catapultShuttleProgress[c] * alpha;
            }
        }
    }

    hooksOut = f0.hooks;
    for (std::size_t i = 0; i < hooksOut.size() && i < f1.hooks.size(); ++i) {
        if (hooksOut[i].slot == f1.hooks[i].slot) {
            hooksOut[i].deployed01 =
                f0.hooks[i].deployed01 * (1.0 - alpha) + f1.hooks[i].deployed01 * alpha;
        }
    }
}

} // namespace fsim::app
