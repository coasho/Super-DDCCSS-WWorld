#include "foundation/transport/TacviewAcmiExporter.h"

#include "foundation/core/Log.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <sstream>
#include <string_view>

namespace fsim::ipc {

namespace {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

std::string toLowerAscii(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    }
    return out;
}

bool containsAny(std::string_view hay, std::initializer_list<const char*> needles) {
    for (const char* n : needles) {
        if (hay.find(n) != std::string_view::npos) return true;
    }
    return false;
}

std::string sanitizeAcmiField(std::string_view raw) {
    std::string out;
    out.reserve(raw.size());
    for (char c : raw) {
        if (c == '\r' || c == '\n') {
            out.push_back(' ');
        } else if (c == ',' || c == '\\' || c == '|') {
            out.push_back('\\');
            out.push_back(c);
        } else {
            out.push_back(c);
        }
    }
    return out;
}

std::string stripTypePrefix(std::string_view type) {
    if (type.rfind("jsbsim:", 0) == 0) type.remove_prefix(7);
    if (type.rfind("missile:", 0) == 0) type.remove_prefix(8);
    if (type.rfind("weapon:", 0) == 0) type.remove_prefix(7);
    return std::string(type);
}

const char* classifyAcmiType(std::string_view typeRaw, std::string_view callsignRaw) {
    const std::string t = toLowerAscii(typeRaw);
    const std::string n = toLowerAscii(callsignRaw);
    if (containsAny(t, {"aim-", "aim9", "aim120", "aim7", "aim54", "pl-", "r-77", "r-73", "r-27", "r-37",
                        "agm-", "kh-", "mim-", "48n6", "40n6", "9m3", "hq-9", "meteor", "mica", "iris-t",
                        "python", "asraam", "missile", "sam_msl", "harm", "aarGM", "aargm"}) ||
        containsAny(n, {"aim-", "pl-", "r-77", "r-73", "agm-", "mim-", "missile", "msl"})) {
        return "Weapon+Missile";
    }
    if (containsAny(t, {"gbu-", "mk-", "mk82", "mk84", "jdam", "sdb", "fab-", "kab-", "bomb", "lgb"}) ||
        containsAny(n, {"gbu-", "mk82", "mk84", "jdam", "bomb"})) {
        return "Weapon+Bomb";
    }
    if (containsAny(t, {"patriot", "s400", "s-400", "s300", "s-300", "buk", "tor", "pantsir", "sa-",
                        "sam_", "ewr", "radar_site", "ground", "launcher", "battery"}) ||
        containsAny(n, {"patriot", "s400", "s-400", "sam-", "sam_", "ewr", "battery"})) {
        return "Ground+AntiAircraft";
    }
    if (containsAny(t, {"ah-64", "uh-60", "mh-60", "ch-47", "ka-52", "mi-28", "mi-8", "z-10", "z-20", "heli", "rotor"})) {
        return "Air+Rotorcraft";
    }
    if (containsAny(t, {"mq-", "rq-", "wingloong", "ch-4", "ch-5", "gj-", "uav", "ucav", "drone"})) {
        return "Air+FixedWing+Unmanned";
    }
    return "Air+FixedWing";
}

const char* classifyAcmiColor(std::string_view callsignRaw, std::string_view typeRaw) {
    const std::string n = toLowerAscii(callsignRaw);
    const std::string t = toLowerAscii(typeRaw);
    if (containsAny(n, {"blue", "usn", "usaf", "nato", "eagle", "viper", "raptor", "hornet",
                        "growler", "lightning", "hawkeye", "sentry", "stratotanker", "patriot"})) {
        return "Blue";
    }
    if (containsAny(n, {"red", "pla", "plaf", "ruaf", "opfor", "hostile", "flanker", "fulcrum",
                        "felon", "dragon", "firebird", "s400", "s-400", "hq9", "hq-9"})) {
        return "Red";
    }
    if (containsAny(t, {"f-15", "f15", "f-16", "f16", "f-18", "f18", "f-22", "f22", "f-35", "f35",
                        "ea-18", "e-2", "e-3", "kc-135", "kc-46", "b-1", "b-2", "b-52", "aim-", "mim-", "gbu-"})) {
        return "Blue";
    }
    if (containsAny(t, {"j-10", "j10", "j-11", "j11", "j-15", "j15", "j-16", "j16", "j-20", "j20", "j-35", "j35",
                        "su-27", "su27", "su-30", "su30", "su-35", "su35", "su-57", "su57", "mig-",
                        "kj-", "y-20", "pl-", "r-77", "r-73", "r-27", "s400", "48n6"})) {
        return "Red";
    }
    return "Green";
}

double wrapDeg360(double deg) noexcept {
    double r = std::fmod(deg, 360.0);
    if (r < 0.0) r += 360.0;
    return r;
}

double wrapDegSigned180(double deg) noexcept {
    double r = std::fmod(deg + 180.0, 360.0);
    if (r < 0.0) r += 360.0;
    return r - 180.0;
}

std::string hexIdString(std::uint64_t id) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%llX", static_cast<unsigned long long>(id));
    return std::string(buf);
}

std::uint64_t makeAcmiObjectId(std::uint32_t slot, const RecordedVehicle& row) noexcept {
    // Combine generation and entity id (or slot+1 fallback) into a strictly positive unique 64-bit Tacview hex ID.
    const std::uint64_t low = (row.id != 0u) ? static_cast<std::uint64_t>(row.id)
                                             : (static_cast<std::uint64_t>(slot) + 1ull);
    const std::uint64_t gen = static_cast<std::uint64_t>(row.generation & 0xFFFFull);
    const std::uint64_t combined = (gen << 32) | low;
    return combined != 0ull ? combined : (static_cast<std::uint64_t>(slot) + 1ull);
}

struct ActiveSlotState {
    bool alive = false;
    bool emittedBirth = false;
    std::uint64_t acmiId = 0;
    std::string callsign;
    std::string type;
    std::string acmiType;
    std::string color;
    bool hasLastPose = false;
    std::array<double, 6> lastPose{}; // lonDeg, latDeg, altM, rollDeg, pitchDeg, yawDeg
};

std::string formatDoubleTrimmed(double v, int decimals) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.*f", decimals, v);
    std::string s(buf);
    if (s.find('.') != std::string::npos) {
        while (!s.empty() && s.back() == '0') s.pop_back();
        if (!s.empty() && s.back() == '.') s.pop_back();
    }
    if (s == "-0") s = "0";
    return s;
}

std::FILE* openWriteFile(const std::filesystem::path& path) noexcept {
#ifdef _WIN32
    return _wfopen(path.wstring().c_str(), L"wb");
#else
    return std::fopen(path.string().c_str(), "wb");
#endif
}

} // namespace

bool exportRecordingToTacviewAcmi(const Recording& recording,
                                  const std::filesystem::path& outputPath,
                                  const TacviewAcmiExportOptions& options,
                                  TacviewAcmiExportStats* statsOut,
                                  std::string* error) {
    const auto& frames = recording.frames();
    if (frames.empty()) {
        if (error) *error = "cannot export empty recording to ACMI";
        return false;
    }

    std::error_code ec;
    if (outputPath.has_parent_path()) {
        std::filesystem::create_directories(outputPath.parent_path(), ec);
    }

    std::FILE* out = openWriteFile(outputPath);
    if (!out) {
        if (error) *error = "cannot open ACMI output file: " + outputPath.string();
        return false;
    }

    TacviewAcmiExportStats stats{};
    auto writeLine = [&](const std::string& line) -> bool {
        const std::size_t n = line.size();
        if (n > 0 && std::fwrite(line.data(), 1, n, out) != n) return false;
        const char nl = '\n';
        if (std::fwrite(&nl, 1, 1, out) != 1) return false;
        stats.bytesWritten += static_cast<std::uint64_t>(n + 1u);
        return true;
    };

    const std::string worldName(recording.header().name,
                                ::strnlen(recording.header().name, kNameLength));
    const std::string title = !options.title.empty() ? options.title
                            : (!worldName.empty() ? worldName : "Super-DDCCSS-WWorld Replay");
    const std::string refTime = !options.referenceTimeUtc.empty() ? options.referenceTimeUtc
                                                                  : "2026-01-01T00:00:00Z";
    const std::string dataSource = !options.dataSource.empty() ? options.dataSource
                                                               : "Super-DDCCSS-WWorld";

    // Tacview ACMI 2.2 header
    bool ok = writeLine("FileType=text/acmi/tacview") &&
              writeLine("FileVersion=2.2") &&
              writeLine("0,ReferenceTime=" + sanitizeAcmiField(refTime)) &&
              writeLine("0,DataSource=" + sanitizeAcmiField(dataSource)) &&
              writeLine("0,Title=" + sanitizeAcmiField(title));

    const double t0 = frames.front().simTime;
    std::map<std::uint32_t, ActiveSlotState> slots;
    std::uint64_t uniqueObjCounter = 0;

    for (std::size_t fi = 0; ok && fi < frames.size(); ++fi) {
        const auto& frame = frames[fi];
        std::vector<std::string> frameLines;

        // 1) Process vehicle table lifecycle updates (deaths / respawns / spawns)
        for (const auto& [slot, row] : frame.tableChanges) {
            auto& st = slots[slot];
            const std::uint64_t nextId = makeAcmiObjectId(slot, row);
            if (st.alive && st.emittedBirth && (!row.alive || st.acmiId != nextId)) {
                frameLines.push_back("-" + hexIdString(st.acmiId));
                st.emittedBirth = false;
                st.hasLastPose = false;
            }
            if (row.alive) {
                const bool isNew = !st.alive || st.acmiId != nextId;
                st.alive = true;
                st.acmiId = nextId;
                st.callsign.assign(row.name, ::strnlen(row.name, kNameLength));
                st.type = stripTypePrefix(std::string(row.type, ::strnlen(row.type, kTypeLength)));
                if (st.callsign.empty()) st.callsign = "v" + std::to_string(slot);
                st.acmiType = classifyAcmiType(st.type, st.callsign);
                st.color = classifyAcmiColor(st.callsign, st.type);
                if (isNew) {
                    st.emittedBirth = false;
                    st.hasLastPose = false;
                }
            } else {
                st.alive = false;
                st.hasLastPose = false;
            }
        }

        // 2) Process vehicle kinematics samples with delta compression
        for (const auto& [slot, sample] : frame.samples) {
            auto it = slots.find(slot);
            if (it == slots.end() || !it->second.alive) continue;
            auto& st = it->second;

            const auto& vs = sample.state;
            if (!std::isfinite(vs.latitudeRad) || !std::isfinite(vs.longitudeRad) || !std::isfinite(vs.altitudeMslM)) {
                continue;
            }

            const double lonDeg = vs.longitudeRad * kRadToDeg;
            const double latDeg = vs.latitudeRad * kRadToDeg;
            const double altM = vs.altitudeMslM;
            const double rollDeg = std::isfinite(vs.eulerRad[0]) ? wrapDegSigned180(vs.eulerRad[0] * kRadToDeg) : 0.0;
            const double pitchDeg = std::isfinite(vs.eulerRad[1]) ? std::clamp(vs.eulerRad[1] * kRadToDeg, -90.0, 90.0) : 0.0;
            const double yawDeg = std::isfinite(vs.eulerRad[2]) ? wrapDeg360(vs.eulerRad[2] * kRadToDeg) : 0.0;
            const std::array<double, 6> cur{lonDeg, latDeg, altM, rollDeg, pitchDeg, yawDeg};

            if (!st.emittedBirth) {
                st.emittedBirth = true;
                st.hasLastPose = true;
                st.lastPose = cur;
                ++uniqueObjCounter;

                std::string line = hexIdString(st.acmiId) + ",T=" +
                                   formatDoubleTrimmed(lonDeg, 7) + "|" +
                                   formatDoubleTrimmed(latDeg, 7) + "|" +
                                   formatDoubleTrimmed(altM, 2) + "|" +
                                   formatDoubleTrimmed(rollDeg, 2) + "|" +
                                   formatDoubleTrimmed(pitchDeg, 2) + "|" +
                                   formatDoubleTrimmed(yawDeg, 2) +
                                   ",Type=" + st.acmiType +
                                   ",Color=" + st.color;
                if (!st.type.empty()) line += ",Name=" + sanitizeAcmiField(st.type);
                if (!st.callsign.empty()) line += ",CallSign=" + sanitizeAcmiField(st.callsign);
                frameLines.push_back(std::move(line));
            } else {
                const bool chgLon = !st.hasLastPose || std::abs(cur[0] - st.lastPose[0]) >= options.minAngleDeltaDeg;
                const bool chgLat = !st.hasLastPose || std::abs(cur[1] - st.lastPose[1]) >= options.minAngleDeltaDeg;
                const bool chgAlt = !st.hasLastPose || std::abs(cur[2] - st.lastPose[2]) >= options.minAltitudeDeltaM;
                const bool chgRoll = !st.hasLastPose || std::abs(wrapDegSigned180(cur[3] - st.lastPose[3])) >= options.minAttitudeDeltaDeg;
                const bool chgPitch = !st.hasLastPose || std::abs(cur[4] - st.lastPose[4]) >= options.minAttitudeDeltaDeg;
                const bool chgYaw = !st.hasLastPose || std::abs(wrapDegSigned180(cur[5] - st.lastPose[5])) >= options.minAttitudeDeltaDeg;

                if (chgLon || chgLat || chgAlt || chgRoll || chgPitch || chgYaw) {
                    std::string tVal;
                    if (chgLon) { tVal += formatDoubleTrimmed(cur[0], 7); st.lastPose[0] = cur[0]; }
                    tVal += '|';
                    if (chgLat) { tVal += formatDoubleTrimmed(cur[1], 7); st.lastPose[1] = cur[1]; }
                    tVal += '|';
                    if (chgAlt) { tVal += formatDoubleTrimmed(cur[2], 2); st.lastPose[2] = cur[2]; }
                    if (chgRoll || chgPitch || chgYaw) {
                        tVal += '|';
                        if (chgRoll) { tVal += formatDoubleTrimmed(cur[3], 2); st.lastPose[3] = cur[3]; }
                        tVal += '|';
                        if (chgPitch) { tVal += formatDoubleTrimmed(cur[4], 2); st.lastPose[4] = cur[4]; }
                        tVal += '|';
                        if (chgYaw) { tVal += formatDoubleTrimmed(cur[5], 2); st.lastPose[5] = cur[5]; }
                    }
                    st.hasLastPose = true;
                    frameLines.push_back(hexIdString(st.acmiId) + ",T=" + tVal);
                }
            }
        }

        // 3) Engagement events (Detonation, Hit, Fire, CrewLost, Separated, Impact)
        for (const auto& ev : frame.events) {
            const auto kind = static_cast<EngagementKind>(ev.kind);
            const std::string evName(ev.name, ::strnlen(ev.name, sizeof(ev.name)));
            auto lookupHex = [&](std::uint32_t slotIdx) -> std::string {
                auto it = slots.find(slotIdx);
                if (it != slots.end() && it->second.acmiId != 0ull) return hexIdString(it->second.acmiId);
                return {};
            };

            std::string evLine;
            if (kind == EngagementKind::Detonation) {
                const std::string wHex = lookupHex(ev.slot);
                const std::string tHex = (ev.target > 0u) ? lookupHex(ev.target - 1u) : std::string();
                const std::string primary = !tHex.empty() ? tHex : wHex;
                evLine = "0,Event=Message|" + primary + "|Detonation " + sanitizeAcmiField(evName);
            } else if (kind == EngagementKind::Hit) {
                const std::string victimHex = lookupHex(ev.slot);
                evLine = "0,Event=Hit|" + victimHex + "|" + sanitizeAcmiField(evName) +
                         " (" + std::to_string(ev.index) + " frags)";
            } else if (kind == EngagementKind::CrewLost || kind == EngagementKind::Separated || kind == EngagementKind::Impact) {
                const std::string victimHex = lookupHex(ev.slot);
                const char* tag = (kind == EngagementKind::CrewLost) ? "Crew lost"
                                : (kind == EngagementKind::Separated) ? "Structural breakup"
                                                                      : "Terrain impact";
                evLine = "0,Event=Destroyed|" + victimHex + "|" + tag +
                         (evName.empty() ? "" : (": " + sanitizeAcmiField(evName)));
            } else if (kind == EngagementKind::Fire) {
                const std::string victimHex = lookupHex(ev.slot);
                evLine = "0,Event=Message|" + victimHex + "|Fire: " + sanitizeAcmiField(evName);
            } else if (kind == EngagementKind::EngineOut) {
                const std::string victimHex = lookupHex(ev.slot);
                evLine = "0,Event=Message|" + victimHex + "|Engine out: " + sanitizeAcmiField(evName);
            }
            if (!evLine.empty()) {
                frameLines.push_back(std::move(evLine));
                ++stats.eventsExported;
            }
        }

        if (!frameLines.empty()) {
            const double relT = std::max(0.0, frame.simTime - t0);
            char timeBuf[48];
            std::snprintf(timeBuf, sizeof timeBuf, "#%.3f", relT);
            ok = ok && writeLine(timeBuf);
            for (const auto& l : frameLines) {
                ok = ok && writeLine(l);
            }
        }
        ++stats.framesExported;
    }

    stats.uniqueObjects = static_cast<std::size_t>(uniqueObjCounter);
    const bool written = std::ferror(out) == 0;
    const bool flushed = std::fflush(out) == 0;
    const bool closed = std::fclose(out) == 0;
    if (!ok || !written || !flushed || !closed) {
        if (error) *error = "failed writing Tacview ACMI file: " + outputPath.string();
        return false;
    }
    if (statsOut) *statsOut = stats;
    LOG_INFO("ipc") << "exported Tacview ACMI 2.2: " << outputPath.string()
                    << " (" << stats.framesExported << " frames, " << stats.uniqueObjects
                    << " objects, " << stats.eventsExported << " events, " << stats.bytesWritten << " bytes)";
    return true;
}

bool exportRecordingFileToTacviewAcmi(const std::filesystem::path& fsrecPath,
                                      const std::filesystem::path& outputPath,
                                      const TacviewAcmiExportOptions& options,
                                      TacviewAcmiExportStats* statsOut,
                                      std::string* error) {
    Recording rec;
    if (!rec.load(fsrecPath, error)) return false;
    return exportRecordingToTacviewAcmi(rec, outputPath, options, statsOut, error);
}

} // namespace fsim::ipc
