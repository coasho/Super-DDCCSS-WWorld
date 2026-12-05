#include "adapters/oms/OmsSchema.h"

#include "foundation/core/Json.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <unordered_set>

namespace fsim::oms {

using fsim::core::Json;

namespace {

Json numOrNull(double v) {
    return std::isfinite(v) ? Json(v) : Json(nullptr);
}

Json vec3Json(const double v[3]) {
    Json arr(Json::Array{});
    arr.push(numOrNull(v[0]));
    arr.push(numOrNull(v[1]));
    arr.push(numOrNull(v[2]));
    return arr;
}

const char* commandStatusUpper(control::CommandStatus status) noexcept {
    switch (status) {
    case control::CommandStatus::Accepted: return "ACCEPTED";
    case control::CommandStatus::Rejected: return "REJECTED";
    case control::CommandStatus::Canceled: return "CANCELED";
    case control::CommandStatus::Valid: return "VALID";
    }
    return "REJECTED";
}

bool checkAllowedKeys(const Json& obj,
                      const std::unordered_set<std::string_view>& allowed,
                      std::string* error) {
    if (!obj.isObject()) {
        if (error) *error = "expected JSON object";
        return false;
    }
    for (const auto& [k, _] : obj.asObject()) {
        if (allowed.find(k) == allowed.end()) {
            if (error) *error = "unknown field '" + k + "'";
            return false;
        }
    }
    return true;
}

bool reqString(const Json& obj, std::string_view key, std::string& out, std::string* error) {
    const Json* v = obj.find(key);
    if (!v || !v->isString()) {
        if (error) *error = "missing or non-string field '" + std::string(key) + "'";
        return false;
    }
    out = v->asString();
    return true;
}

bool reqUint64Str(const Json& obj, std::string_view key, std::uint64_t& out, std::string* error) {
    std::string text;
    if (!reqString(obj, key, text, error)) return false;
    if (!parseUint64Strict(text, out)) {
        if (error) *error = "invalid 64-bit unsigned decimal string for field '" + std::string(key) + "'";
        return false;
    }
    return true;
}

bool optUint64Str(const Json& obj, std::string_view key, std::uint64_t fallback, std::uint64_t& out, std::string* error) {
    const Json* v = obj.find(key);
    if (!v || v->isNull()) {
        out = fallback;
        return true;
    }
    if (!v->isString() || !parseUint64Strict(v->asString(), out)) {
        if (error) *error = "invalid 64-bit unsigned decimal string for field '" + std::string(key) + "'";
        return false;
    }
    return true;
}

bool reqFiniteDouble(const Json& obj, std::string_view key, double& out, std::string* error) {
    const Json* v = obj.find(key);
    if (!v || !v->isNumber() || !std::isfinite(v->asNumber())) {
        if (error) *error = "missing or non-finite numeric field '" + std::string(key) + "'";
        return false;
    }
    out = v->asNumber();
    return true;
}

bool optFiniteDouble(const Json& obj, std::string_view key, double fallback, double& out, std::string* error) {
    const Json* v = obj.find(key);
    if (!v || v->isNull()) {
        out = fallback;
        return true;
    }
    if (!v->isNumber() || !std::isfinite(v->asNumber())) {
        if (error) *error = "non-finite or non-numeric field '" + std::string(key) + "'";
        return false;
    }
    out = v->asNumber();
    return true;
}

bool reqNonNegInt(const Json& obj, std::string_view key, std::uint64_t maxVal, std::uint64_t& out, std::string* error) {
    const Json* v = obj.find(key);
    if (!v || !v->isNumber() || !std::isfinite(v->asNumber())) {
        if (error) *error = "missing or non-numeric integer field '" + std::string(key) + "'";
        return false;
    }
    const double d = v->asNumber();
    if (d < 0.0 || std::floor(d) != d || d > static_cast<double>(maxVal)) {
        if (error) *error = "out-of-range integer field '" + std::string(key) + "'";
        return false;
    }
    out = static_cast<std::uint64_t>(d);
    return true;
}

bool optNonNegInt(const Json& obj, std::string_view key, std::uint64_t maxVal, std::uint64_t fallback, std::uint64_t& out, std::string* error) {
    const Json* v = obj.find(key);
    if (!v || v->isNull()) {
        out = fallback;
        return true;
    }
    return reqNonNegInt(obj, key, maxVal, out, error);
}

bool optBool(const Json& obj, std::string_view key, bool fallback, bool& out, std::string* error) {
    const Json* v = obj.find(key);
    if (!v || v->isNull()) {
        out = fallback;
        return true;
    }
    if (!v->isBool()) {
        if (error) *error = "non-boolean field '" + std::string(key) + "'";
        return false;
    }
    out = v->asBool();
    return true;
}

bool parsePayloadStateStr(std::string_view s, ms::PayloadState& out) noexcept {
    if (s == "off" || s == "OFF") { out = ms::PayloadState::Off; return true; }
    if (s == "standby" || s == "STANDBY") { out = ms::PayloadState::Standby; return true; }
    if (s == "operate" || s == "OPERATE") { out = ms::PayloadState::Operate; return true; }
    return false;
}

bool parseAmtiModeStr(std::string_view s, ms::AmtiMode& out) noexcept {
    if (s == "range_while_search" || s == "RANGE_WHILE_SEARCH") { out = ms::AmtiMode::RangeWhileSearch; return true; }
    if (s == "velocity_search" || s == "VELOCITY_SEARCH") { out = ms::AmtiMode::VelocitySearch; return true; }
    if (s == "track_while_scan" || s == "TRACK_WHILE_SCAN") { out = ms::AmtiMode::TrackWhileScan; return true; }
    if (s == "surveillance" || s == "SURVEILLANCE") { out = ms::AmtiMode::Surveillance; return true; }
    if (s == "single_target_track" || s == "SINGLE_TARGET_TRACK") { out = ms::AmtiMode::SingleTargetTrack; return true; }
    return false;
}

bool parseAmtiTaskStr(std::string_view s, ms::AmtiTask& out) noexcept {
    if (s == "volume" || s == "VOLUME") { out = ms::AmtiTask::Volume; return true; }
    if (s == "cued" || s == "CUED") { out = ms::AmtiTask::Cued; return true; }
    if (s == "track" || s == "TRACK") { out = ms::AmtiTask::Track; return true; }
    return false;
}

bool parseTaskKindStr(std::string_view s, ms::TaskKind& out) noexcept {
    if (s == "dispense" || s == "CM_DISPENSE") { out = ms::TaskKind::Dispense; return true; }
    if (s == "fire" || s == "GUN_FIRE") { out = ms::TaskKind::Fire; return true; }
    if (s == "jam" || s == "EA_JAM") { out = ms::TaskKind::Jam; return true; }
    if (s == "search" || s == "PO_SEARCH" || s == "WEATHER_SEARCH" || s == "SMTI_SEARCH") { out = ms::TaskKind::Search; return true; }
    if (s == "track" || s == "PO_TRACK") { out = ms::TaskKind::Track; return true; }
    if (s == "image" || s == "SAR_IMAGE") { out = ms::TaskKind::Image; return true; }
    if (s == "refuel" || s == "REFUEL") { out = ms::TaskKind::Refuel; return true; }
    if (s == "relay" || s == "COMM_RELAY") { out = ms::TaskKind::Relay; return true; }
    if (s == "cargo_drop" || s == "CARGO_DROP") { out = ms::TaskKind::CargoDrop; return true; }
    return false;
}

bool parseSystemIdStr(const Json& obj, std::string_view key, comm::SystemId& out, std::string* error) {
    std::uint64_t v = 0;
    if (!reqUint64Str(obj, key, v, error)) return false;
    if (v > 0xFFFFFFFFull) {
        if (error) *error = "system id out of 32-bit range for field '" + std::string(key) + "'";
        return false;
    }
    out = static_cast<comm::SystemId>(v);
    return true;
}

bool optSystemIdStr(const Json& obj, std::string_view key, comm::SystemId fallback, comm::SystemId& out, std::string* error) {
    std::uint64_t v = fallback;
    if (!optUint64Str(obj, key, fallback, v, error)) return false;
    if (v > 0xFFFFFFFFull) {
        if (error) *error = "system id out of 32-bit range for field '" + std::string(key) + "'";
        return false;
    }
    out = static_cast<comm::SystemId>(v);
    return true;
}

bool optSystemIdArray(const Json& obj, std::string_view key, std::vector<comm::SystemId>& out, std::string* error) {
    out.clear();
    const Json* arr = obj.find(key);
    if (!arr || arr->isNull()) return true;
    if (!arr->isArray()) {
        if (error) *error = "field '" + std::string(key) + "' must be an array";
        return false;
    }
    for (const Json& el : arr->asArray()) {
        std::uint64_t id = 0;
        if (!el.isString() || !parseUint64Strict(el.asString(), id) || id == 0 || id > 0xFFFFFFFFull) {
            if (error) *error = "invalid destination system_id string in '" + std::string(key) + "'";
            return false;
        }
        out.push_back(static_cast<comm::SystemId>(id));
    }
    return true;
}

double findPayloadVal(const std::vector<ms::PayloadValue>& values, std::string_view name,
                      double fallback = std::numeric_limits<double>::quiet_NaN()) noexcept {
    for (const auto& v : values) {
        if (v.name && name == v.name) return v.value;
    }
    return fallback;
}

const char* comintBandForFreq(double f) noexcept {
    if (!std::isfinite(f) || !(f > 0.0)) return "unknown";
    if (f >= 30.0e6 && f < 300.0e6) return "vhf";
    if (f >= 300.0e6 && f < 960.0e6) return "uhf";
    if (f >= 960.0e6 && f < 2.0e9) return "l_band";
    if (f >= 2.0e9 && f < 4.0e9) return "s_band";
    if (f >= 4.0e9 && f < 8.0e9) return "c_band";
    if (f >= 8.0e9 && f < 12.0e9) return "x_band";
    if (f >= 12.0e9 && f <= 18.0e9) return "ku_band";
    return "unknown";
}

const char* comintNetForFreq(double f) noexcept {
    if (!std::isfinite(f) || !(f > 0.0)) return "unknown";
    if (f >= 30.0e6 && f < 225.0e6) return "vhf_voice";
    if (f >= 225.0e6 && f < 960.0e6) return "uhf_tactical";
    if (f >= 960.0e6 && f <= 1215.0e6) return "link16_tdma";
    if (f >= 4.0e9 && f < 12.0e9) return "wideband_cdl";
    if (f >= 12.0e9 && f <= 18.0e9) return "directional_lpi";
    return "unknown";
}

bool parseTaskOrderTypeStr(std::string_view s, std::uint32_t& out) noexcept {
    if (s == "patrol" || s == "PATROL") { out = comm::TaskOrder::Patrol; return true; }
    if (s == "strike" || s == "STRIKE") { out = comm::TaskOrder::Strike; return true; }
    if (s == "reconnaissance" || s == "RECONNAISSANCE") { out = comm::TaskOrder::Reconnaissance; return true; }
    if (s == "escort" || s == "ESCORT") { out = comm::TaskOrder::Escort; return true; }
    if (s == "transit" || s == "TRANSIT") { out = comm::TaskOrder::Transit; return true; }
    if (s == "other" || s == "OTHER") { out = comm::TaskOrder::Other; return true; }
    return false;
}

const char* taskOrderTypeName(std::uint32_t t) noexcept {
    switch (t) {
    case comm::TaskOrder::Patrol: return "patrol";
    case comm::TaskOrder::Strike: return "strike";
    case comm::TaskOrder::Reconnaissance: return "reconnaissance";
    case comm::TaskOrder::Escort: return "escort";
    case comm::TaskOrder::Transit: return "transit";
    case comm::TaskOrder::Other: return "other";
    }
    return "other";
}

const char* receivedTaskStateName(comm::ReceivedTask::State s) noexcept {
    switch (s) {
    case comm::ReceivedTask::Received: return "received";
    case comm::ReceivedTask::Accepted: return "accepted";
    case comm::ReceivedTask::Rejected: return "rejected";
    case comm::ReceivedTask::Completed: return "completed";
    case comm::ReceivedTask::Failed: return "failed";
    }
    return "received";
}

bool parsePeerEmconStr(std::string_view s, comm::PeerEmconStateV1& out) noexcept {
    if (s == "active" || s == "ACTIVE") { out = comm::PeerEmconStateV1::Active; return true; }
    if (s == "receive_only" || s == "RECEIVE_ONLY") { out = comm::PeerEmconStateV1::ReceiveOnly; return true; }
    if (s == "silent" || s == "SILENT") { out = comm::PeerEmconStateV1::Silent; return true; }
    return false;
}

bool parsePeerIntentStr(std::string_view s, comm::PeerTacticalIntentV1& out) noexcept {
    for (std::uint8_t i = 0; i < static_cast<std::uint8_t>(comm::PeerTacticalIntentV1::Count); ++i) {
        const auto v = static_cast<comm::PeerTacticalIntentV1>(i);
        if (s == comm::peerTacticalIntentNameV1(v)) { out = v; return true; }
    }
    return false;
}

bool parsePeerAssignActionStr(std::string_view s, comm::PeerAssignActionV1& out) noexcept {
    for (std::uint8_t i = 0; i < static_cast<std::uint8_t>(comm::PeerAssignActionV1::Count); ++i) {
        const auto v = static_cast<comm::PeerAssignActionV1>(i);
        if (s == comm::peerAssignActionNameV1(v)) { out = v; return true; }
    }
    return false;
}

bool parsePeerNackReasonStr(std::string_view s, comm::PeerAssignNackReasonV1& out) noexcept {
    for (std::uint8_t i = 0; i < static_cast<std::uint8_t>(comm::PeerAssignNackReasonV1::Count); ++i) {
        const auto v = static_cast<comm::PeerAssignNackReasonV1>(i);
        if (s == comm::peerAssignNackReasonNameV1(v)) { out = v; return true; }
    }
    return false;
}

bool parsePeerCueKindStr(std::string_view s, comm::PeerCueKindV1& out) noexcept {
    for (std::uint8_t i = 0; i < static_cast<std::uint8_t>(comm::PeerCueKindV1::Count); ++i) {
        const auto v = static_cast<comm::PeerCueKindV1>(i);
        if (s == comm::peerCueKindNameV1(v)) { out = v; return true; }
    }
    return false;
}

bool parsePeerHandoverReasonStr(std::string_view s, comm::PeerHandoverReasonV1& out) noexcept {
    for (std::uint8_t i = 0; i < static_cast<std::uint8_t>(comm::PeerHandoverReasonV1::Count); ++i) {
        const auto v = static_cast<comm::PeerHandoverReasonV1>(i);
        if (s == comm::peerHandoverReasonNameV1(v)) { out = v; return true; }
    }
    return false;
}

} // namespace

const char* serviceHealthName(ServiceHealth health) noexcept {
    switch (health) {
    case ServiceHealth::Operational: return "OPERATIONAL";
    case ServiceHealth::Degraded: return "DEGRADED";
    case ServiceHealth::Faulted: return "FAULTED";
    case ServiceHealth::Offline: return "OFFLINE";
    }
    return "OFFLINE";
}

bool parseServiceHealth(std::string_view name, ServiceHealth& out) noexcept {
    if (name == "OPERATIONAL") { out = ServiceHealth::Operational; return true; }
    if (name == "DEGRADED") { out = ServiceHealth::Degraded; return true; }
    if (name == "FAULTED") { out = ServiceHealth::Faulted; return true; }
    if (name == "OFFLINE") { out = ServiceHealth::Offline; return true; }
    return false;
}

const char* messageTypeName(MessageType type) noexcept {
    switch (type) {
    case MessageType::ServiceRegistrationMT: return "ServiceRegistrationMT";
    case MessageType::ServiceHeartbeatMT: return "ServiceHeartbeatMT";
    case MessageType::ServiceStatusMT: return "ServiceStatusMT";
    case MessageType::SubsystemStatusMT: return "SubsystemStatusMT";
    case MessageType::CapabilityStatusMT: return "CapabilityStatusMT";
    case MessageType::ActivityStatusMT: return "ActivityStatusMT";
    case MessageType::SubsystemStateCommandMT: return "SubsystemStateCommandMT";
    case MessageType::SubsystemBITCommandMT: return "SubsystemBITCommandMT";
    case MessageType::AMTI_CommandMT: return "AMTI_CommandMT";
    case MessageType::PayloadTaskCommandMT: return "PayloadTaskCommandMT";
    case MessageType::StrikeCommandMT: return "StrikeCommandMT";
    case MessageType::JettisonCommandMT: return "JettisonCommandMT";
    case MessageType::ActivityCancelCommandMT: return "ActivityCancelCommandMT";
    case MessageType::ControlGrantCommandMT: return "ControlGrantCommandMT";
    case MessageType::CommandResponseMT: return "CommandResponseMT";
    case MessageType::OwnShipMDT: return "OwnShipMDT";
    case MessageType::AMTI_TrackMT: return "AMTI_TrackMT";
    case MessageType::ContactMT: return "ContactMT";
    case MessageType::PayloadReportMT: return "PayloadReportMT";
    case MessageType::StoreInventoryMT: return "StoreInventoryMT";
    case MessageType::RefuelCommandMT: return "RefuelCommandMT";
    case MessageType::RefuelStatusMT: return "RefuelStatusMT";
    case MessageType::CommRelayCommandMT: return "CommRelayCommandMT";
    case MessageType::CommRelayStatusMT: return "CommRelayStatusMT";
    case MessageType::COMINT_ContactMT: return "COMINT_ContactMT";
    case MessageType::CargoDeliveryCommandMT: return "CargoDeliveryCommandMT";
    case MessageType::TacticalOrderMT: return "TacticalOrderMT";
    case MessageType::TaskOrderMT: return "TaskOrderMT";
    case MessageType::StrikeConsentRequestMT: return "StrikeConsentRequestMT";
    case MessageType::StrikeConsentAnswerMT: return "StrikeConsentAnswerMT";
    case MessageType::PeerStateShareMT: return "PeerStateShareMT";
    case MessageType::PeerTargetAssignMT: return "PeerTargetAssignMT";
    case MessageType::PeerSensorCueMT: return "PeerSensorCueMT";
    case MessageType::PeerLeaderHandoverMT: return "PeerLeaderHandoverMT";
    case MessageType::ProtocolErrorMT: return "ProtocolErrorMT";
    }
    return "ProtocolErrorMT";
}

bool parseMessageType(std::string_view name, MessageType& out) noexcept {
    static constexpr MessageType kAll[] = {
        MessageType::ServiceRegistrationMT,
        MessageType::ServiceHeartbeatMT,
        MessageType::ServiceStatusMT,
        MessageType::SubsystemStatusMT,
        MessageType::CapabilityStatusMT,
        MessageType::ActivityStatusMT,
        MessageType::SubsystemStateCommandMT,
        MessageType::SubsystemBITCommandMT,
        MessageType::AMTI_CommandMT,
        MessageType::PayloadTaskCommandMT,
        MessageType::StrikeCommandMT,
        MessageType::JettisonCommandMT,
        MessageType::ActivityCancelCommandMT,
        MessageType::ControlGrantCommandMT,
        MessageType::CommandResponseMT,
        MessageType::OwnShipMDT,
        MessageType::AMTI_TrackMT,
        MessageType::ContactMT,
        MessageType::PayloadReportMT,
        MessageType::StoreInventoryMT,
        MessageType::RefuelCommandMT,
        MessageType::RefuelStatusMT,
        MessageType::CommRelayCommandMT,
        MessageType::CommRelayStatusMT,
        MessageType::COMINT_ContactMT,
        MessageType::CargoDeliveryCommandMT,
        MessageType::TacticalOrderMT,
        MessageType::TaskOrderMT,
        MessageType::StrikeConsentRequestMT,
        MessageType::StrikeConsentAnswerMT,
        MessageType::PeerStateShareMT,
        MessageType::PeerTargetAssignMT,
        MessageType::PeerSensorCueMT,
        MessageType::PeerLeaderHandoverMT,
        MessageType::ProtocolErrorMT,
    };
    for (MessageType t : kAll) {
        if (name == messageTypeName(t)) {
            out = t;
            return true;
        }
    }
    return false;
}

std::string formatUint64(std::uint64_t value) {
    return std::to_string(value);
}

bool parseUint64Strict(std::string_view text, std::uint64_t& out) noexcept {
    if (text.empty()) return false;
    std::uint64_t acc = 0;
    constexpr std::uint64_t kMax = std::numeric_limits<std::uint64_t>::max();
    for (char c : text) {
        if (c < '0' || c > '9') return false;
        const auto digit = static_cast<std::uint64_t>(c - '0');
        if (acc > (kMax - digit) / 10u) return false;
        acc = acc * 10u + digit;
    }
    out = acc;
    return true;
}

bool serializeEnvelope(const OmsEnvelope& env, std::string& outJson, std::string* error) {
    if (env.schema != kSchemaVersion) {
        if (error) *error = "unsupported schema version";
        return false;
    }
    if (env.transportDomain != kTransportDomain) {
        if (error) *error = "transport_domain must be external_oms";
        return false;
    }
    if (env.authorityScope != kAuthorityScope) {
        if (error) *error = "authority_scope must be agent_only";
        return false;
    }
    if (!std::isfinite(env.timestampS)) {
        if (error) *error = "timestamp_s must be finite";
        return false;
    }
    Json body;
    try {
        body = Json::parse(env.bodyJson, "oms.body");
    } catch (const std::exception& ex) {
        if (error) *error = ex.what();
        return false;
    }
    if (!body.isObject()) {
        if (error) *error = "body must be a JSON object";
        return false;
    }

    Json doc(Json::Object{});
    doc.set("schema", env.schema);
    doc.set("transport_domain", env.transportDomain);
    doc.set("authority_scope", env.authorityScope);
    doc.set("message_type", messageTypeName(env.messageType));
    doc.set("message_id", formatUint64(env.messageId));
    doc.set("correlation_id", formatUint64(env.correlationId));
    doc.set("source_service_id", formatUint64(env.sourceServiceId));
    doc.set("timestamp_s", env.timestampS);
    doc.set("body", std::move(body));
    outJson = doc.dump();
    return true;
}

bool parseEnvelope(std::string_view jsonText, OmsEnvelope& outEnv, std::string* error) {
    Json doc;
    try {
        doc = Json::parse(jsonText, "oms.envelope");
    } catch (const std::exception& ex) {
        if (error) *error = ex.what();
        return false;
    }

    static const std::unordered_set<std::string_view> kTopKeys = {
        "schema", "transport_domain", "authority_scope", "message_type",
        "message_id", "correlation_id", "source_service_id", "timestamp_s", "body",
    };
    if (!checkAllowedKeys(doc, kTopKeys, error)) return false;

    std::string schema, domain, scope, typeStr;
    if (!reqString(doc, "schema", schema, error)) return false;
    if (schema != kSchemaVersion) {
        if (error) *error = "unsupported schema version '" + schema + "'";
        return false;
    }
    if (!reqString(doc, "transport_domain", domain, error)) return false;
    if (domain != kTransportDomain) {
        if (error) *error = "invalid transport_domain '" + domain + "'";
        return false;
    }
    if (!reqString(doc, "authority_scope", scope, error)) return false;
    if (scope != kAuthorityScope) {
        if (error) *error = "invalid authority_scope '" + scope + "'";
        return false;
    }
    if (!reqString(doc, "message_type", typeStr, error)) return false;
    MessageType mt = MessageType::ProtocolErrorMT;
    if (!parseMessageType(typeStr, mt)) {
        if (error) *error = "unknown message_type '" + typeStr + "'";
        return false;
    }

    std::uint64_t msgId = 0, corrId = 0, svcId = 0;
    double ts = 0.0;
    if (!reqUint64Str(doc, "message_id", msgId, error)) return false;
    if (!optUint64Str(doc, "correlation_id", 0, corrId, error)) return false;
    if (!reqUint64Str(doc, "source_service_id", svcId, error)) return false;
    if (!reqFiniteDouble(doc, "timestamp_s", ts, error)) return false;

    const Json* body = doc.find("body");
    if (!body || !body->isObject()) {
        if (error) *error = "missing or non-object field 'body'";
        return false;
    }

    outEnv.schema = std::move(schema);
    outEnv.transportDomain = std::move(domain);
    outEnv.authorityScope = std::move(scope);
    outEnv.messageType = mt;
    outEnv.messageId = msgId;
    outEnv.correlationId = corrId;
    outEnv.sourceServiceId = svcId;
    outEnv.timestampS = ts;
    outEnv.bodyJson = body->dump();
    return true;
}

bool parseServiceHeartbeatBody(std::string_view bodyJson, ServiceHeartbeatPayload& out, std::string* error) {
    Json obj;
    try {
        obj = Json::parse(bodyJson, "oms.heartbeat");
    } catch (const std::exception& ex) {
        if (error) *error = ex.what();
        return false;
    }
    static const std::unordered_set<std::string_view> kKeys = {"service_id", "sequence", "health"};
    if (!checkAllowedKeys(obj, kKeys, error)) return false;
    if (!reqUint64Str(obj, "service_id", out.serviceId, error)) return false;
    if (!reqUint64Str(obj, "sequence", out.sequence, error)) return false;
    std::string healthStr;
    if (!reqString(obj, "health", healthStr, error)) return false;
    if (!parseServiceHealth(healthStr, out.health)) {
        if (error) *error = "invalid service health '" + healthStr + "'";
        return false;
    }
    return true;
}

bool parseCommandBody(MessageType type, std::string_view bodyJson, ParsedCommand& out, std::string* error) {
    Json obj;
    try {
        obj = Json::parse(bodyJson, "oms.command");
    } catch (const std::exception& ex) {
        if (error) *error = ex.what();
        return false;
    }
    if (!obj.isObject()) {
        if (error) *error = "command body must be an object";
        return false;
    }

    std::uint64_t cmdId = 0;
    if (!reqUint64Str(obj, "command_id", cmdId, error)) return false;
    if (cmdId == 0) {
        if (error) *error = "command_id must be non-zero";
        return false;
    }

    out.commandId = cmdId;
    out.messageType = type;

    if (type == MessageType::SubsystemStateCommandMT) {
        static const std::unordered_set<std::string_view> kKeys = {"command_id", "payload", "state"};
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        std::uint64_t payload = 0;
        if (!reqNonNegInt(obj, "payload", 0xFFFFu, payload, error)) return false;
        std::string stateStr;
        if (!reqString(obj, "state", stateStr, error)) return false;
        ms::StateCommand cmd{};
        cmd.payload = static_cast<std::uint16_t>(payload);
        if (!parsePayloadStateStr(stateStr, cmd.state)) {
            if (error) *error = "invalid payload state '" + stateStr + "'";
            return false;
        }
        Json canon(Json::Object{});
        canon.set("payload", static_cast<int>(cmd.payload));
        canon.set("state", ms::payloadStateName(cmd.state));
        out.canonicalBody = canon.dump();
        out.payload = cmd;
        return true;
    }

    if (type == MessageType::SubsystemBITCommandMT) {
        static const std::unordered_set<std::string_view> kKeys = {"command_id", "payload"};
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        std::uint64_t payload = 0;
        if (!reqNonNegInt(obj, "payload", 0xFFFFu, payload, error)) return false;
        ms::BitCommand cmd{};
        cmd.payload = static_cast<std::uint16_t>(payload);
        Json canon(Json::Object{});
        canon.set("payload", static_cast<int>(cmd.payload));
        out.canonicalBody = canon.dump();
        out.payload = cmd;
        return true;
    }

    if (type == MessageType::AMTI_CommandMT) {
        static const std::unordered_set<std::string_view> kKeys = {
            "command_id", "payload", "mode", "task", "track_id",
            "azimuth_centre_rad", "azimuth_half_width_rad",
            "elevation_centre_rad", "elevation_half_width_rad",
            "bars", "range_scale_m", "signal_level", "illuminate",
        };
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        std::uint64_t payload = 0;
        if (!reqNonNegInt(obj, "payload", 0xFFFFu, payload, error)) return false;
        ms::AmtiCommand cmd{};
        cmd.payload = static_cast<std::uint16_t>(payload);
        if (const Json* m = obj.find("mode"); m && !m->isNull()) {
            if (!m->isString() || !parseAmtiModeStr(m->asString(), cmd.mode)) {
                if (error) *error = "invalid AMTI mode";
                return false;
            }
        }
        if (const Json* t = obj.find("task"); t && !t->isNull()) {
            if (!t->isString() || !parseAmtiTaskStr(t->asString(), cmd.task)) {
                if (error) *error = "invalid AMTI task";
                return false;
            }
        }
        if (!optUint64Str(obj, "track_id", 0, cmd.track, error)) return false;
        if (!optFiniteDouble(obj, "azimuth_centre_rad", cmd.azimuthCentreRad, cmd.azimuthCentreRad, error)) return false;
        if (!optFiniteDouble(obj, "azimuth_half_width_rad", cmd.azimuthHalfWidthRad, cmd.azimuthHalfWidthRad, error)) return false;
        if (!optFiniteDouble(obj, "elevation_centre_rad", cmd.elevationCentreRad, cmd.elevationCentreRad, error)) return false;
        if (!optFiniteDouble(obj, "elevation_half_width_rad", cmd.elevationHalfWidthRad, cmd.elevationHalfWidthRad, error)) return false;
        std::uint64_t bars = static_cast<std::uint64_t>(cmd.bars);
        if (!optNonNegInt(obj, "bars", 64u, bars, bars, error)) return false;
        cmd.bars = static_cast<int>(bars);
        if (!optFiniteDouble(obj, "range_scale_m", cmd.rangeScaleM, cmd.rangeScaleM, error)) return false;
        if (!optBool(obj, "signal_level", false, cmd.signalLevel, error)) return false;
        if (!optBool(obj, "illuminate", false, cmd.illuminate, error)) return false;

        Json canon(Json::Object{});
        canon.set("payload", static_cast<int>(cmd.payload));
        canon.set("mode", ms::amtiModeName(cmd.mode));
        canon.set("task", ms::amtiTaskName(cmd.task));
        canon.set("track_id", formatUint64(cmd.track));
        canon.set("azimuth_centre_rad", cmd.azimuthCentreRad);
        canon.set("azimuth_half_width_rad", cmd.azimuthHalfWidthRad);
        canon.set("elevation_centre_rad", cmd.elevationCentreRad);
        canon.set("elevation_half_width_rad", numOrNull(cmd.elevationHalfWidthRad));
        canon.set("bars", cmd.bars);
        canon.set("range_scale_m", cmd.rangeScaleM);
        canon.set("signal_level", cmd.signalLevel);
        canon.set("illuminate", cmd.illuminate);
        out.canonicalBody = canon.dump();
        out.payload = cmd;
        return true;
    }

    if (type == MessageType::PayloadTaskCommandMT) {
        static const std::unordered_set<std::string_view> kKeys = {
            "command_id", "payload", "kind", "contact_id",
            "chaff", "flares", "salvos", "interval_s", "rounds",
            "azimuth_centre_rad", "elevation_centre_rad",
            "azimuth_half_width_rad", "elevation_half_width_rad",
            "range_scale_m", "frequency_hz", "bandwidth_hz",
            "latitude_rad", "longitude_rad", "resolution_m", "duration_s",
        };
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        std::uint64_t payload = 0;
        if (!reqNonNegInt(obj, "payload", 0xFFFFu, payload, error)) return false;
        std::string kindStr;
        if (!reqString(obj, "kind", kindStr, error)) return false;
        ms::PayloadTask task{};
        task.payload = static_cast<std::uint16_t>(payload);
        if (!parseTaskKindStr(kindStr, task.kind)) {
            if (error) *error = "invalid payload task kind '" + kindStr + "'";
            return false;
        }
        if (!optUint64Str(obj, "contact_id", 0, task.contact, error)) return false;
        std::uint64_t chaff = 0, flares = 0, salvos = 1, rounds = 0;
        if (!optNonNegInt(obj, "chaff", 10000u, 0u, chaff, error)) return false;
        if (!optNonNegInt(obj, "flares", 10000u, 0u, flares, error)) return false;
        if (!optNonNegInt(obj, "salvos", 10000u, 1u, salvos, error)) return false;
        if (!optNonNegInt(obj, "rounds", 100000u, 0u, rounds, error)) return false;
        task.chaff = static_cast<int>(chaff);
        task.flares = static_cast<int>(flares);
        task.salvos = static_cast<int>(salvos);
        task.rounds = static_cast<int>(rounds);
        if (!optFiniteDouble(obj, "interval_s", task.intervalS, task.intervalS, error)) return false;
        if (!optFiniteDouble(obj, "azimuth_centre_rad", task.azimuthCentreRad, task.azimuthCentreRad, error)) return false;
        if (!optFiniteDouble(obj, "elevation_centre_rad", task.elevationCentreRad, task.elevationCentreRad, error)) return false;
        if (!optFiniteDouble(obj, "azimuth_half_width_rad", task.azimuthHalfWidthRad, task.azimuthHalfWidthRad, error)) return false;
        if (!optFiniteDouble(obj, "elevation_half_width_rad", task.elevationHalfWidthRad, task.elevationHalfWidthRad, error)) return false;
        if (!optFiniteDouble(obj, "range_scale_m", task.rangeScaleM, task.rangeScaleM, error)) return false;
        if (!optFiniteDouble(obj, "frequency_hz", task.frequencyHz, task.frequencyHz, error)) return false;
        if (!optFiniteDouble(obj, "bandwidth_hz", task.bandwidthHz, task.bandwidthHz, error)) return false;
        if (!optFiniteDouble(obj, "latitude_rad", task.latitudeRad, task.latitudeRad, error)) return false;
        if (!optFiniteDouble(obj, "longitude_rad", task.longitudeRad, task.longitudeRad, error)) return false;
        if (!optFiniteDouble(obj, "resolution_m", task.resolutionM, task.resolutionM, error)) return false;
        if (!optFiniteDouble(obj, "duration_s", task.durationS, task.durationS, error)) return false;

        Json canon(Json::Object{});
        canon.set("payload", static_cast<int>(task.payload));
        canon.set("kind", ms::taskKindName(task.kind));
        canon.set("contact_id", formatUint64(task.contact));
        canon.set("chaff", task.chaff);
        canon.set("flares", task.flares);
        canon.set("salvos", task.salvos);
        canon.set("interval_s", numOrNull(task.intervalS));
        canon.set("rounds", task.rounds);
        canon.set("azimuth_centre_rad", numOrNull(task.azimuthCentreRad));
        canon.set("elevation_centre_rad", numOrNull(task.elevationCentreRad));
        canon.set("azimuth_half_width_rad", numOrNull(task.azimuthHalfWidthRad));
        canon.set("elevation_half_width_rad", numOrNull(task.elevationHalfWidthRad));
        canon.set("range_scale_m", numOrNull(task.rangeScaleM));
        canon.set("frequency_hz", numOrNull(task.frequencyHz));
        canon.set("bandwidth_hz", numOrNull(task.bandwidthHz));
        canon.set("latitude_rad", numOrNull(task.latitudeRad));
        canon.set("longitude_rad", numOrNull(task.longitudeRad));
        canon.set("resolution_m", numOrNull(task.resolutionM));
        canon.set("duration_s", numOrNull(task.durationS));
        out.canonicalBody = canon.dump();
        out.payload = task;
        return true;
    }

    if (type == MessageType::StrikeCommandMT) {
        static const std::unordered_set<std::string_view> kKeys = {
            "command_id", "payload", "store", "quantity", "stores", "target", "consent", "ripple_s",
        };
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        std::uint64_t payload = 0;
        if (!reqNonNegInt(obj, "payload", 0xFFFFu, payload, error)) return false;
        ms::StrikeCommand cmd{};
        cmd.payload = static_cast<std::uint16_t>(payload);
        if (const Json* s = obj.find("store"); s && !s->isNull()) {
            if (!s->isString()) { if (error) *error = "non-string store"; return false; }
            cmd.store = s->asString();
        }
        std::uint64_t qty = 1, target = 0;
        if (!optNonNegInt(obj, "quantity", 64u, 1u, qty, error)) return false;
        if (!optNonNegInt(obj, "target", 0xFFFFFFFFu, 0u, target, error)) return false;
        cmd.quantity = static_cast<int>(qty);
        cmd.target = static_cast<std::uint32_t>(target);
        if (!optBool(obj, "consent", false, cmd.consent, error)) return false;
        if (!optFiniteDouble(obj, "ripple_s", cmd.rippleS, cmd.rippleS, error)) return false;
        if (const Json* arr = obj.find("stores"); arr && !arr->isNull()) {
            if (!arr->isArray()) { if (error) *error = "stores must be an array"; return false; }
            for (const Json& el : arr->asArray()) {
                if (!el.isNumber() || !std::isfinite(el.asNumber()) || el.asNumber() < 0.0 ||
                    std::floor(el.asNumber()) != el.asNumber() || el.asNumber() > 65535.0) {
                    if (error) *error = "invalid store index";
                    return false;
                }
                cmd.stores.push_back(static_cast<std::uint16_t>(el.asNumber()));
            }
        }
        Json canon(Json::Object{});
        canon.set("payload", static_cast<int>(cmd.payload));
        canon.set("store", cmd.store);
        canon.set("quantity", cmd.quantity);
        canon.set("target", static_cast<double>(cmd.target));
        canon.set("consent", cmd.consent);
        canon.set("ripple_s", cmd.rippleS);
        Json storesJson(Json::Array{});
        for (std::uint16_t st : cmd.stores) storesJson.push(static_cast<int>(st));
        canon.set("stores", std::move(storesJson));
        out.canonicalBody = canon.dump();
        out.payload = std::move(cmd);
        return true;
    }

    if (type == MessageType::JettisonCommandMT) {
        static const std::unordered_set<std::string_view> kKeys = {
            "command_id", "payload", "stores", "emergency",
        };
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        std::uint64_t payload = 0;
        if (!reqNonNegInt(obj, "payload", 0xFFFFu, payload, error)) return false;
        ms::JettisonCommand cmd{};
        cmd.payload = static_cast<std::uint16_t>(payload);
        if (!optBool(obj, "emergency", false, cmd.emergency, error)) return false;
        if (const Json* arr = obj.find("stores"); arr && !arr->isNull()) {
            if (!arr->isArray()) { if (error) *error = "stores must be an array"; return false; }
            for (const Json& el : arr->asArray()) {
                if (!el.isNumber() || !std::isfinite(el.asNumber()) || el.asNumber() < 0.0 ||
                    std::floor(el.asNumber()) != el.asNumber() || el.asNumber() > 65535.0) {
                    if (error) *error = "invalid store index";
                    return false;
                }
                cmd.stores.push_back(static_cast<std::uint16_t>(el.asNumber()));
            }
        }
        Json canon(Json::Object{});
        canon.set("payload", static_cast<int>(cmd.payload));
        canon.set("emergency", cmd.emergency);
        Json storesJson(Json::Array{});
        for (std::uint16_t st : cmd.stores) storesJson.push(static_cast<int>(st));
        canon.set("stores", std::move(storesJson));
        out.canonicalBody = canon.dump();
        out.payload = std::move(cmd);
        return true;
    }

    if (type == MessageType::ActivityCancelCommandMT) {
        static const std::unordered_set<std::string_view> kKeys = {"command_id", "activity_id"};
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        ActivityCancelPayload cmd{};
        if (!reqUint64Str(obj, "activity_id", cmd.activityId, error)) return false;
        Json canon(Json::Object{});
        canon.set("activity_id", formatUint64(cmd.activityId));
        out.canonicalBody = canon.dump();
        out.payload = cmd;
        return true;
    }

    if (type == MessageType::ControlGrantCommandMT) {
        static const std::unordered_set<std::string_view> kKeys = {"command_id", "capability", "action"};
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        ControlGrantPayload cmd{};
        if (!reqString(obj, "capability", cmd.capability, error)) return false;
        std::string action;
        if (!reqString(obj, "action", action, error)) return false;
        if (action == "request" || action == "REQUEST") {
            cmd.request = true;
        } else if (action == "release" || action == "RELEASE") {
            cmd.request = false;
        } else {
            if (error) *error = "invalid control grant action '" + action + "'";
            return false;
        }
        Json canon(Json::Object{});
        canon.set("capability", cmd.capability);
        canon.set("action", cmd.request ? "REQUEST" : "RELEASE");
        out.canonicalBody = canon.dump();
        out.payload = std::move(cmd);
        return true;
    }

    if (type == MessageType::RefuelCommandMT) {
        static const std::unordered_set<std::string_view> kKeys = {
            "command_id", "payload", "action", "method", "max_rate_kg_s", "reserve_fuel_kg",
        };
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        std::uint64_t payload = 0;
        if (!reqNonNegInt(obj, "payload", 0xFFFFu, payload, error)) return false;
        std::string actionStr;
        if (!reqString(obj, "action", actionStr, error)) return false;
        ms::PayloadTask task{};
        task.payload = static_cast<std::uint16_t>(payload);
        task.kind = ms::TaskKind::Refuel;
        if (actionStr == "deploy" || actionStr == "DEPLOY") task.rounds = static_cast<int>(ms::RefuelActionV1::Deploy);
        else if (actionStr == "stow" || actionStr == "STOW") task.rounds = static_cast<int>(ms::RefuelActionV1::Stow);
        else if (actionStr == "breakaway" || actionStr == "BREAKAWAY") task.rounds = static_cast<int>(ms::RefuelActionV1::Breakaway);
        else { if (error) *error = "invalid refuel action '" + actionStr + "'"; return false; }

        if (const Json* m = obj.find("method"); m && !m->isNull()) {
            if (!m->isString()) { if (error) *error = "non-string refuel method"; return false; }
            const std::string& ms = m->asString();
            if (ms == "flying_boom" || ms == "FLYING_BOOM") task.chaff = 0;
            else if (ms == "probe_and_drogue" || ms == "PROBE_AND_DROGUE") task.chaff = 1;
            else { if (error) *error = "invalid refuel method '" + ms + "'"; return false; }
        }
        if (!optFiniteDouble(obj, "reserve_fuel_kg", std::numeric_limits<double>::quiet_NaN(), task.rangeScaleM, error)) return false;
        if (!optFiniteDouble(obj, "max_rate_kg_s", std::numeric_limits<double>::quiet_NaN(), task.resolutionM, error)) return false;

        Json canon(Json::Object{});
        canon.set("payload", static_cast<int>(task.payload));
        canon.set("action", task.rounds);
        canon.set("method", task.chaff);
        canon.set("reserve_fuel_kg", numOrNull(task.rangeScaleM));
        canon.set("max_rate_kg_s", numOrNull(task.resolutionM));
        out.canonicalBody = canon.dump();
        out.payload = task;
        return true;
    }

    if (type == MessageType::CommRelayCommandMT) {
        static const std::unordered_set<std::string_view> kKeys = {
            "command_id", "payload", "enabled", "frequency_hz", "bandwidth_hz", "max_hops", "max_range_m",
        };
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        std::uint64_t payload = 0;
        if (!reqNonNegInt(obj, "payload", 0xFFFFu, payload, error)) return false;
        bool enabled = true;
        if (!optBool(obj, "enabled", true, enabled, error)) return false;
        ms::PayloadTask task{};
        task.payload = static_cast<std::uint16_t>(payload);
        task.kind = ms::TaskKind::Relay;
        task.rounds = enabled ? 1 : 0;
        std::uint64_t hops = 0;
        if (!optNonNegInt(obj, "max_hops", 4u, 0u, hops, error)) return false;
        task.salvos = static_cast<int>(hops);
        if (!optFiniteDouble(obj, "frequency_hz", std::numeric_limits<double>::quiet_NaN(), task.frequencyHz, error)) return false;
        if (!optFiniteDouble(obj, "bandwidth_hz", std::numeric_limits<double>::quiet_NaN(), task.bandwidthHz, error)) return false;
        if (!optFiniteDouble(obj, "max_range_m", std::numeric_limits<double>::quiet_NaN(), task.rangeScaleM, error)) return false;

        Json canon(Json::Object{});
        canon.set("payload", static_cast<int>(task.payload));
        canon.set("enabled", enabled);
        canon.set("max_hops", task.salvos);
        canon.set("frequency_hz", numOrNull(task.frequencyHz));
        canon.set("bandwidth_hz", numOrNull(task.bandwidthHz));
        canon.set("max_range_m", numOrNull(task.rangeScaleM));
        out.canonicalBody = canon.dump();
        out.payload = task;
        return true;
    }

    if (type == MessageType::CargoDeliveryCommandMT) {
        static const std::unordered_set<std::string_view> kKeys = {
            "command_id", "payload", "quantity", "store_type", "interval_s",
        };
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        std::uint64_t payload = 0, qty = 1;
        if (!reqNonNegInt(obj, "payload", 0xFFFFu, payload, error)) return false;
        if (!reqNonNegInt(obj, "quantity", 64u, qty, error)) return false;
        ms::PayloadTask task{};
        task.payload = static_cast<std::uint16_t>(payload);
        task.kind = ms::TaskKind::CargoDrop;
        task.rounds = static_cast<int>(qty);
        task.chaff = 0;
        if (const Json* st = obj.find("store_type"); st && !st->isNull()) {
            if (!st->isString()) { if (error) *error = "non-string store_type"; return false; }
            const std::string& s = st->asString();
            if (s == "any" || s == "ANY") task.chaff = 0;
            else if (s == "cds-a22" || s == "cdsa22") task.chaff = 1;
            else if (s == "463l-pallet" || s == "463lpallet") task.chaff = 2;
            else { if (error) *error = "invalid cargo store_type '" + s + "'"; return false; }
        }
        if (!optFiniteDouble(obj, "interval_s", 0.5, task.intervalS, error)) return false;

        Json canon(Json::Object{});
        canon.set("payload", static_cast<int>(task.payload));
        canon.set("quantity", task.rounds);
        canon.set("store_type", task.chaff);
        canon.set("interval_s", numOrNull(task.intervalS));
        out.canonicalBody = canon.dump();
        out.payload = task;
        return true;
    }

    if (type == MessageType::TacticalOrderMT) {
        static const std::unordered_set<std::string_view> kKeys = {
            "command_id", "order_type", "heading_rad", "speed_ms", "altitude_m",
            "target_designation", "latitude_rad", "longitude_rad", "radius_m",
            "duration_s", "target_system", "task_type",
        };
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        std::string ot;
        if (!reqString(obj, "order_type", ot, error)) return false;
        TacticalOrderPayload cmd{};
        double hdg = std::numeric_limits<double>::quiet_NaN();
        double spd = std::numeric_limits<double>::quiet_NaN();
        double alt = std::numeric_limits<double>::quiet_NaN();
        double lat = std::numeric_limits<double>::quiet_NaN();
        double lon = std::numeric_limits<double>::quiet_NaN();
        double rad = 10000.0;
        double dur = 600.0;
        if (!optFiniteDouble(obj, "heading_rad", hdg, hdg, error)) return false;
        if (!optFiniteDouble(obj, "speed_ms", spd, spd, error)) return false;
        if (!optFiniteDouble(obj, "altitude_m", alt, alt, error)) return false;
        if (!optFiniteDouble(obj, "latitude_rad", lat, lat, error)) return false;
        if (!optFiniteDouble(obj, "longitude_rad", lon, lon, error)) return false;
        if (!optFiniteDouble(obj, "radius_m", rad, rad, error)) return false;
        if (!optFiniteDouble(obj, "duration_s", dur, dur, error)) return false;
        std::uint64_t desig = 0;
        if (!optNonNegInt(obj, "target_designation", 0xFFFFFFFFu, 0u, desig, error)) return false;
        if (!optSystemIdStr(obj, "target_system", comm::kNoSystem, cmd.targetSystem, error)) return false;

        if (ot == "hsa" || ot == "HSA") {
            cmd.kind = TacticalOrderPayload::Kind::Hsa;
            cmd.hsa.headingRad = hdg;
            cmd.hsa.speed = spd;
            cmd.hsa.altitudeM = alt;
        } else if (ot == "intercept" || ot == "INTERCEPT") {
            cmd.kind = TacticalOrderPayload::Kind::Intercept;
            if (desig > 0) cmd.intercept.plan = static_cast<double>(desig);
        } else if (ot == "route" || ot == "ROUTE") {
            if (!std::isfinite(lat) || !std::isfinite(lon) || !std::isfinite(alt)) {
                if (error) *error = "route tactical order requires finite latitude_rad, longitude_rad, altitude_m";
                return false;
            }
            cmd.kind = TacticalOrderPayload::Kind::Route;
            control::Waypoint wp{};
            wp.latitudeRad = lat;
            wp.longitudeRad = lon;
            wp.altitudeM = alt;
            if (std::isfinite(spd)) wp.speed = spd;
            cmd.routePoints.push_back(wp);
        } else if (ot == "task" || ot == "TASK" || ot == "cap" || ot == "CAP") {
            if (cmd.targetSystem == comm::kNoSystem) {
                if (error) *error = "task tactical order requires target_system";
                return false;
            }
            cmd.kind = TacticalOrderPayload::Kind::Task;
            cmd.taskOrder.type = comm::TaskOrder::Patrol;
            if (const Json* tt = obj.find("task_type"); tt && !tt->isNull()) {
                if (!tt->isString() || !parseTaskOrderTypeStr(tt->asString(), cmd.taskOrder.type)) {
                    if (error) *error = "invalid task_type in TacticalOrderMT";
                    return false;
                }
            }
            cmd.taskOrder.latitudeRad = std::isfinite(lat) ? lat : 0.0;
            cmd.taskOrder.longitudeRad = std::isfinite(lon) ? lon : 0.0;
            cmd.taskOrder.altitudeM = std::isfinite(alt) ? alt : 6000.0;
            cmd.taskOrder.radiusM = rad;
            cmd.taskOrder.endS = dur;
        } else {
            if (error) *error = "invalid order_type '" + ot + "'";
            return false;
        }
        Json canon(Json::Object{});
        canon.set("order_type", ot);
        canon.set("heading_rad", numOrNull(hdg));
        canon.set("speed_ms", numOrNull(spd));
        canon.set("altitude_m", numOrNull(alt));
        canon.set("target_designation", static_cast<double>(desig));
        canon.set("latitude_rad", numOrNull(lat));
        canon.set("longitude_rad", numOrNull(lon));
        canon.set("target_system", formatUint64(cmd.targetSystem));
        out.canonicalBody = canon.dump();
        out.payload = std::move(cmd);
        return true;
    }

    if (type == MessageType::TaskOrderMT) {
        static const std::unordered_set<std::string_view> kKeys = {
            "command_id", "action", "peer_system", "task_id", "task_type",
            "latitude_rad", "longitude_rad", "altitude_m", "radius_m", "duration_s",
            "target_source_system", "target_payload", "target_track_id",
            "reject_code", "percent",
        };
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        TaskOrderCommandPayload cmd{};
        std::string actionStr = "send";
        if (const Json* a = obj.find("action"); a && !a->isNull()) {
            if (!a->isString()) { if (error) *error = "non-string action"; return false; }
            actionStr = a->asString();
        }
        if (actionStr == "send" || actionStr == "SEND") cmd.action = TaskOrderCommandPayload::Action::Send;
        else if (actionStr == "accept" || actionStr == "ACCEPT") cmd.action = TaskOrderCommandPayload::Action::Accept;
        else if (actionStr == "reject" || actionStr == "REJECT") cmd.action = TaskOrderCommandPayload::Action::Reject;
        else if (actionStr == "progress" || actionStr == "PROGRESS") cmd.action = TaskOrderCommandPayload::Action::Progress;
        else if (actionStr == "complete" || actionStr == "COMPLETE") cmd.action = TaskOrderCommandPayload::Action::Complete;
        else if (actionStr == "fail" || actionStr == "FAIL") cmd.action = TaskOrderCommandPayload::Action::Fail;
        else { if (error) *error = "invalid TaskOrderMT action '" + actionStr + "'"; return false; }

        if (!parseSystemIdStr(obj, "peer_system", cmd.peerSystem, error)) return false;
        if (!optUint64Str(obj, "task_id", 0, cmd.taskId, error)) return false;
        std::uint64_t rejectCode = 0;
        if (!optNonNegInt(obj, "reject_code", 0xFFFFFFFFu, 0u, rejectCode, error)) return false;
        cmd.rejectCode = static_cast<std::uint32_t>(rejectCode);
        if (!optFiniteDouble(obj, "percent", 0.0, cmd.percent, error)) return false;

        if (cmd.action == TaskOrderCommandPayload::Action::Send) {
            std::string ttStr = "patrol";
            if (const Json* tt = obj.find("task_type"); tt && !tt->isNull()) {
                if (!tt->isString()) { if (error) *error = "non-string task_type"; return false; }
                ttStr = tt->asString();
            }
            if (!parseTaskOrderTypeStr(ttStr, cmd.order.type)) {
                if (error) *error = "invalid task_type '" + ttStr + "'";
                return false;
            }
            if (!optFiniteDouble(obj, "latitude_rad", 0.0, cmd.order.latitudeRad, error)) return false;
            if (!optFiniteDouble(obj, "longitude_rad", 0.0, cmd.order.longitudeRad, error)) return false;
            if (!optFiniteDouble(obj, "altitude_m", 6000.0, cmd.order.altitudeM, error)) return false;
            if (!optFiniteDouble(obj, "radius_m", 10000.0, cmd.order.radiusM, error)) return false;
            if (!optFiniteDouble(obj, "duration_s", std::numeric_limits<double>::quiet_NaN(), cmd.order.endS, error)) return false;
            if (!optSystemIdStr(obj, "target_source_system", comm::kNoSystem, cmd.order.targetSource, error)) return false;
            std::uint64_t tp = 0;
            if (!optNonNegInt(obj, "target_payload", 0xFFFFu, 0u, tp, error)) return false;
            cmd.order.targetPayload = static_cast<std::uint32_t>(tp);
            if (!optUint64Str(obj, "target_track_id", 0, cmd.order.targetTrack, error)) return false;
        } else if (cmd.taskId == 0) {
            if (error) *error = "task response requires non-zero task_id";
            return false;
        }

        Json canon(Json::Object{});
        canon.set("action", static_cast<int>(cmd.action));
        canon.set("peer_system", formatUint64(cmd.peerSystem));
        canon.set("task_id", formatUint64(cmd.taskId));
        canon.set("task_type", taskOrderTypeName(cmd.order.type));
        canon.set("reject_code", static_cast<double>(cmd.rejectCode));
        canon.set("percent", cmd.percent);
        out.canonicalBody = canon.dump();
        out.payload = cmd;
        return true;
    }

    if (type == MessageType::StrikeConsentAnswerMT) {
        static const std::unordered_set<std::string_view> kKeys = {
            "command_id", "target_system", "request_id", "granted",
        };
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        StrikeConsentAnswerPayload cmd{};
        if (!parseSystemIdStr(obj, "target_system", cmd.targetSystem, error)) return false;
        if (!reqUint64Str(obj, "request_id", cmd.requestId, error)) return false;
        const Json* g = obj.find("granted");
        if (!g || !g->isBool()) { if (error) *error = "missing or non-boolean field 'granted'"; return false; }
        cmd.granted = g->asBool();

        Json canon(Json::Object{});
        canon.set("target_system", formatUint64(cmd.targetSystem));
        canon.set("request_id", formatUint64(cmd.requestId));
        canon.set("granted", cmd.granted);
        out.canonicalBody = canon.dump();
        out.payload = cmd;
        return true;
    }

    if (type == MessageType::PeerStateShareMT) {
        static const std::unordered_set<std::string_view> kKeys = {
            "command_id", "destinations", "emcon_state", "tactical_intent",
            "radar_active", "jammer_active", "aam_remaining", "ag_remaining",
            "fuel_kg", "playtime_s", "time_s", "sequence",
        };
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        comm::PeerStateShareV1 msg{};
        PeerTransmitPayload tx{};
        tx.topic = comm::topic::kPeerStateShareV1;
        if (!optSystemIdArray(obj, "destinations", tx.destinations, error)) return false;
        if (const Json* es = obj.find("emcon_state"); es && !es->isNull()) {
            comm::PeerEmconStateV1 e{};
            if (!es->isString() || !parsePeerEmconStr(es->asString(), e)) { if (error) *error = "invalid emcon_state"; return false; }
            msg.emconState = static_cast<std::uint8_t>(e);
        }
        if (const Json* ti = obj.find("tactical_intent"); ti && !ti->isNull()) {
            comm::PeerTacticalIntentV1 intent{};
            if (!ti->isString() || !parsePeerIntentStr(ti->asString(), intent)) { if (error) *error = "invalid tactical_intent"; return false; }
            msg.tacticalIntent = static_cast<std::uint8_t>(intent);
        }
        bool radarOn = false, jammerOn = false;
        if (!optBool(obj, "radar_active", false, radarOn, error)) return false;
        if (!optBool(obj, "jammer_active", false, jammerOn, error)) return false;
        msg.radarActive = radarOn ? 1u : 0u;
        msg.jammerActive = jammerOn ? 1u : 0u;
        std::uint64_t aam = 0, ag = 0;
        if (!optNonNegInt(obj, "aam_remaining", 0xFFFFu, 0u, aam, error)) return false;
        if (!optNonNegInt(obj, "ag_remaining", 0xFFFFu, 0u, ag, error)) return false;
        msg.aamRemaining = static_cast<std::uint16_t>(aam);
        msg.agRemaining = static_cast<std::uint16_t>(ag);
        if (!optFiniteDouble(obj, "fuel_kg", std::numeric_limits<double>::quiet_NaN(), msg.fuelKg, error)) return false;
        if (!optFiniteDouble(obj, "playtime_s", std::numeric_limits<double>::quiet_NaN(), msg.playtimeS, error)) return false;
        if (!optFiniteDouble(obj, "time_s", 0.0, msg.timeS, error)) return false;
        if (!optUint64Str(obj, "sequence", cmdId, msg.sequence, error)) return false;
        tx.bytes = comm::encode(msg);
        out.canonicalBody = obj.dump();
        out.payload = std::move(tx);
        return true;
    }

    if (type == MessageType::PeerTargetAssignMT) {
        static const std::unordered_set<std::string_view> kKeys = {
            "command_id", "destinations", "action", "nack_reason", "priority",
            "shooter_system", "track_source_system", "track_payload", "assignment_id", "track_id", "time_s",
        };
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        comm::PeerTargetAssignV1 msg{};
        PeerTransmitPayload tx{};
        tx.topic = comm::topic::kPeerTargetAssignV1;
        if (!optSystemIdArray(obj, "destinations", tx.destinations, error)) return false;
        if (const Json* a = obj.find("action"); a && !a->isNull()) {
            comm::PeerAssignActionV1 act{};
            if (!a->isString() || !parsePeerAssignActionStr(a->asString(), act)) { if (error) *error = "invalid assign action"; return false; }
            msg.action = static_cast<std::uint8_t>(act);
        }
        if (const Json* nr = obj.find("nack_reason"); nr && !nr->isNull()) {
            comm::PeerAssignNackReasonV1 r{};
            if (!nr->isString() || !parsePeerNackReasonStr(nr->asString(), r)) { if (error) *error = "invalid nack_reason"; return false; }
            msg.nackReason = static_cast<std::uint8_t>(r);
        }
        std::uint64_t prio = 0, tp = 0;
        if (!optNonNegInt(obj, "priority", 0xFFFFu, 0u, prio, error)) return false;
        if (!optNonNegInt(obj, "track_payload", 0xFFFFu, 0u, tp, error)) return false;
        msg.priority = static_cast<std::uint16_t>(prio);
        msg.trackPayload = static_cast<std::uint32_t>(tp);
        if (!optSystemIdStr(obj, "shooter_system", comm::kNoSystem, msg.shooterSystem, error)) return false;
        if (!optSystemIdStr(obj, "track_source_system", comm::kNoSystem, msg.trackSourceSystem, error)) return false;
        if (!optUint64Str(obj, "assignment_id", cmdId, msg.assignmentId, error)) return false;
        if (!optUint64Str(obj, "track_id", 0, msg.trackId, error)) return false;
        if (!optFiniteDouble(obj, "time_s", 0.0, msg.timeS, error)) return false;
        tx.bytes = comm::encode(msg);
        out.canonicalBody = obj.dump();
        out.payload = std::move(tx);
        return true;
    }

    if (type == MessageType::PeerSensorCueMT) {
        static const std::unordered_set<std::string_view> kKeys = {
            "command_id", "destinations", "cue_kind", "source_system", "cue_id", "target_track_id",
            "bearing_rad", "elevation_rad", "range_est_m", "origin_lat_rad", "origin_lon_rad",
            "origin_alt_m", "frequency_hz", "time_s",
        };
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        comm::PeerSensorCueV1 msg{};
        PeerTransmitPayload tx{};
        tx.topic = comm::topic::kPeerSensorCueV1;
        if (!optSystemIdArray(obj, "destinations", tx.destinations, error)) return false;
        if (const Json* ck = obj.find("cue_kind"); ck && !ck->isNull()) {
            comm::PeerCueKindV1 kind{};
            if (!ck->isString() || !parsePeerCueKindStr(ck->asString(), kind)) { if (error) *error = "invalid cue_kind"; return false; }
            msg.cueKind = static_cast<std::uint8_t>(kind);
        }
        if (!optSystemIdStr(obj, "source_system", comm::kNoSystem, msg.sourceSystem, error)) return false;
        if (!optUint64Str(obj, "cue_id", cmdId, msg.cueId, error)) return false;
        if (!optUint64Str(obj, "target_track_id", 0, msg.targetTrackId, error)) return false;
        if (!reqFiniteDouble(obj, "bearing_rad", msg.bearingRad, error)) return false;
        if (!optFiniteDouble(obj, "elevation_rad", 0.0, msg.elevationRad, error)) return false;
        if (!optFiniteDouble(obj, "range_est_m", std::numeric_limits<double>::quiet_NaN(), msg.rangeEstM, error)) return false;
        msg.hasRange = std::isfinite(msg.rangeEstM) ? 1u : 0u;
        if (!optFiniteDouble(obj, "origin_lat_rad", std::numeric_limits<double>::quiet_NaN(), msg.originLatRad, error)) return false;
        if (!optFiniteDouble(obj, "origin_lon_rad", std::numeric_limits<double>::quiet_NaN(), msg.originLonRad, error)) return false;
        if (!optFiniteDouble(obj, "origin_alt_m", std::numeric_limits<double>::quiet_NaN(), msg.originAltM, error)) return false;
        if (!optFiniteDouble(obj, "frequency_hz", std::numeric_limits<double>::quiet_NaN(), msg.frequencyHz, error)) return false;
        if (!optFiniteDouble(obj, "time_s", 0.0, msg.timeS, error)) return false;
        tx.bytes = comm::encode(msg);
        out.canonicalBody = obj.dump();
        out.payload = std::move(tx);
        return true;
    }

    if (type == MessageType::PeerLeaderHandoverMT) {
        static const std::unordered_set<std::string_view> kKeys = {
            "command_id", "destinations", "reason", "accepted", "package_id",
            "handover_epoch", "previous_leader", "new_leader", "time_s",
        };
        if (!checkAllowedKeys(obj, kKeys, error)) return false;
        comm::PeerLeaderHandoverV1 msg{};
        PeerTransmitPayload tx{};
        tx.topic = comm::topic::kPeerLeaderHandoverV1;
        if (!optSystemIdArray(obj, "destinations", tx.destinations, error)) return false;
        if (const Json* r = obj.find("reason"); r && !r->isNull()) {
            comm::PeerHandoverReasonV1 hr{};
            if (!r->isString() || !parsePeerHandoverReasonStr(r->asString(), hr)) { if (error) *error = "invalid handover reason"; return false; }
            msg.reason = static_cast<std::uint8_t>(hr);
        }
        bool accepted = true;
        if (!optBool(obj, "accepted", true, accepted, error)) return false;
        msg.accepted = accepted ? 1u : 0u;
        std::uint64_t pkgId = 0, epoch = 1;
        if (!reqNonNegInt(obj, "package_id", 0xFFFFFFFFu, pkgId, error)) return false;
        if (!optNonNegInt(obj, "handover_epoch", 0xFFFFFFFFu, 1u, epoch, error)) return false;
        msg.packageId = static_cast<std::uint32_t>(pkgId);
        msg.handoverEpoch = static_cast<std::uint32_t>(epoch);
        if (!optSystemIdStr(obj, "previous_leader", comm::kNoSystem, msg.previousLeader, error)) return false;
        if (!parseSystemIdStr(obj, "new_leader", msg.newLeader, error)) return false;
        if (!optFiniteDouble(obj, "time_s", 0.0, msg.timeS, error)) return false;
        tx.bytes = comm::encode(msg);
        out.canonicalBody = obj.dump();
        out.payload = std::move(tx);
        return true;
    }

    if (error) *error = "message_type is not an executable command";
    return false;
}

std::string makeServiceRegistrationBody(std::uint64_t serviceId,
                                        std::string_view serviceName,
                                        std::uint32_t vehicleId,
                                        std::string_view platformType,
                                        double heartbeatPeriodS,
                                        double peerHeartbeatTimeoutS) {
    Json obj(Json::Object{});
    obj.set("service_id", formatUint64(serviceId));
    obj.set("service_name", std::string(serviceName));
    obj.set("vehicle_id", static_cast<double>(vehicleId));
    obj.set("platform_type", std::string(platformType));
    obj.set("heartbeat_period_s", numOrNull(heartbeatPeriodS));
    obj.set("peer_heartbeat_timeout_s", numOrNull(peerHeartbeatTimeoutS));
    return obj.dump();
}

std::string makeServiceHeartbeatBody(std::uint64_t serviceId,
                                     std::uint64_t sequence,
                                     ServiceHealth health) {
    Json obj(Json::Object{});
    obj.set("service_id", formatUint64(serviceId));
    obj.set("sequence", formatUint64(sequence));
    obj.set("health", serviceHealthName(health));
    return obj.dump();
}

std::string makeServiceStatusBody(std::uint64_t serviceId,
                                  ServiceHealth ownHealth,
                                  ServiceHealth peerHealth,
                                  std::uint64_t peerServiceId,
                                  double lastPeerHeartbeatS,
                                  std::uint64_t commandsProcessed,
                                  std::uint64_t duplicateCommands,
                                  std::uint64_t protocolErrors) {
    Json obj(Json::Object{});
    obj.set("service_id", formatUint64(serviceId));
    obj.set("own_health", serviceHealthName(ownHealth));
    obj.set("peer_health", serviceHealthName(peerHealth));
    obj.set("peer_service_id", formatUint64(peerServiceId));
    obj.set("last_peer_heartbeat_s", numOrNull(lastPeerHeartbeatS));
    obj.set("commands_processed", formatUint64(commandsProcessed));
    obj.set("duplicate_commands", formatUint64(duplicateCommands));
    obj.set("protocol_errors", formatUint64(protocolErrors));
    return obj.dump();
}

std::string makeSubsystemStatusBody(const std::vector<ms::PayloadInfo>& payloads) {
    Json arr(Json::Array{});
    for (const auto& p : payloads) {
        Json item(Json::Object{});
        item.set("payload", static_cast<int>(p.index));
        item.set("name", p.name ? p.name : "");
        item.set("card", p.card ? p.card : "");
        item.set("designation", p.designation ? p.designation : "");
        item.set("family", ms::familyName(p.family));
        item.set("state", ms::payloadStateName(p.state));
        item.set("count", static_cast<int>(p.count));
        arr.push(std::move(item));
    }
    Json obj(Json::Object{});
    obj.set("subsystems", std::move(arr));
    return obj.dump();
}

std::string makeCapabilityStatusBody(const Agent& agent) {
    const auto caps = agent.missionCapabilities();
    Json arr(Json::Array{});
    for (const auto& c : caps) {
        const auto st = agent.missionCapabilityStatus(c.id ? c.id : "");
        Json item(Json::Object{});
        item.set("index", static_cast<int>(c.index));
        item.set("payload", static_cast<int>(c.payload));
        item.set("type", ms::capabilityTypeId(c.type));
        item.set("id", c.id ? c.id : "");
        item.set("support", control::supportName(c.support));
        item.set("availability", control::availabilityName(st.availability));
        item.set("reason", ms::reasonName(st.reason));
        item.set("next_available_s", numOrNull(st.nextAvailableS));
        arr.push(std::move(item));
    }
    Json obj(Json::Object{});
    obj.set("capabilities", std::move(arr));
    return obj.dump();
}

std::string makeActivityStatusBody(const std::vector<ms::ActivityRecord>& activities) {
    Json arr(Json::Array{});
    for (const auto& a : activities) {
        Json item(Json::Object{});
        item.set("activity_id", formatUint64(a.id));
        item.set("command_id", formatUint64(a.commandId));
        item.set("payload", static_cast<int>(a.payload));
        item.set("capability_index", static_cast<int>(a.capability));
        item.set("state", control::activityStateName(a.state));
        item.set("reason", ms::reasonName(a.reason));
        item.set("start_time_s", numOrNull(a.startTime));
        item.set("end_time_s", numOrNull(a.endTime));
        item.set("percent", numOrNull(a.percent));
        arr.push(std::move(item));
    }
    Json obj(Json::Object{});
    obj.set("activities", std::move(arr));
    return obj.dump();
}

std::string makeCommandResponseBody(std::uint64_t commandId,
                                    control::CommandStatus status,
                                    std::string_view reason,
                                    std::string_view reasonDescription,
                                    std::uint64_t activityId,
                                    bool duplicate) {
    Json obj(Json::Object{});
    obj.set("command_id", formatUint64(commandId));
    obj.set("status", commandStatusUpper(status));
    obj.set("reason", std::string(reason));
    obj.set("reason_description", std::string(reasonDescription));
    obj.set("activity_id", formatUint64(activityId));
    obj.set("duplicate", duplicate);
    return obj.dump();
}

std::string makeOwnShipBody(const OwnShip& ownShip) {
    Json obj(Json::Object{});
    obj.set("time_s", numOrNull(ownShip.timeS));
    obj.set("latitude_rad", numOrNull(ownShip.latitudeRad));
    obj.set("longitude_rad", numOrNull(ownShip.longitudeRad));
    obj.set("altitude_msl_m", numOrNull(ownShip.altitudeMslM));
    obj.set("altitude_agl_m", numOrNull(ownShip.altitudeAglM));
    obj.set("velocity_ned_ms", vec3Json(ownShip.velocityNedMs));
    obj.set("euler_rad", vec3Json(ownShip.eulerRad));
    obj.set("angular_rate_body_rad_s", vec3Json(ownShip.angularRateBodyRadS));
    obj.set("acceleration_body_ms2", vec3Json(ownShip.accelerationBodyMs2));
    obj.set("airspeed_true_ms", numOrNull(ownShip.airspeedTrueMs));
    obj.set("airspeed_calibrated_ms", numOrNull(ownShip.airspeedCalibratedMs));
    obj.set("mach", numOrNull(ownShip.mach));
    obj.set("alpha_rad", numOrNull(ownShip.alphaRad));
    obj.set("beta_rad", numOrNull(ownShip.betaRad));
    obj.set("load_factor", numOrNull(ownShip.loadFactor));
    obj.set("fuel_kg", numOrNull(ownShip.fuelKg));
    obj.set("on_ground", ownShip.onGround);
    obj.set("gnss_valid", ownShip.gnssValid);
    obj.set("air_data_valid", ownShip.airDataValid);
    obj.set("throttle", numOrNull(ownShip.throttle));
    return obj.dump();
}

std::string makeAmtiTracksBody(std::uint16_t payload, const std::vector<ms::AmtiTrack>& tracks) {
    Json arr(Json::Array{});
    for (const auto& t : tracks) {
        // Referee truth is intentionally omitted from external OMS actor reports.
        Json item(Json::Object{});
        item.set("track_id", formatUint64(t.id));
        item.set("payload", static_cast<int>(t.payload));
        item.set("time_s", numOrNull(t.timeS));
        item.set("last_update_s", numOrNull(t.lastUpdateS));
        item.set("updates", static_cast<double>(t.updates));
        item.set("latitude_rad", numOrNull(t.latitudeRad));
        item.set("longitude_rad", numOrNull(t.longitudeRad));
        item.set("height_m", numOrNull(t.heightM));
        item.set("velocity_ned_ms", vec3Json(t.velocityNedMs));
        item.set("position_sigma_m", numOrNull(t.positionSigmaM));
        item.set("velocity_sigma_ms", numOrNull(t.velocitySigmaMs));
        item.set("range_m", numOrNull(t.rangeM));
        item.set("azimuth_rad", numOrNull(t.azimuthRad));
        item.set("elevation_rad", numOrNull(t.elevationRad));
        item.set("range_rate_ms", numOrNull(t.rangeRateMs));
        arr.push(std::move(item));
    }
    Json obj(Json::Object{});
    obj.set("payload", static_cast<int>(payload));
    obj.set("tracks", std::move(arr));
    return obj.dump();
}

std::string makeContactsBody(std::uint16_t payload, const std::vector<ms::Contact>& contacts) {
    Json arr(Json::Array{});
    for (const auto& c : contacts) {
        // Referee truth is intentionally omitted from external OMS actor reports.
        Json item(Json::Object{});
        item.set("contact_id", formatUint64(c.id));
        item.set("payload", static_cast<int>(c.payload));
        item.set("kind", ms::contactKindName(c.kind));
        item.set("mode", ms::emitterModeName(c.mode));
        item.set("warning", c.warning);
        item.set("first_time_s", numOrNull(c.firstTimeS));
        item.set("time_s", numOrNull(c.timeS));
        item.set("azimuth_rad", numOrNull(c.azimuthRad));
        item.set("elevation_rad", numOrNull(c.elevationRad));
        item.set("bearing_sigma_rad", numOrNull(c.bearingSigmaRad));
        item.set("range_m", numOrNull(c.rangeM));
        item.set("range_rate_ms", numOrNull(c.rangeRateMs));
        item.set("latitude_rad", numOrNull(c.latitudeRad));
        item.set("longitude_rad", numOrNull(c.longitudeRad));
        item.set("height_m", numOrNull(c.heightM));
        item.set("strength_db", numOrNull(c.strengthDb));
        item.set("frequency_hz", numOrNull(c.frequencyHz));
        item.set("size_m", numOrNull(c.sizeM));
        arr.push(std::move(item));
    }
    Json obj(Json::Object{});
    obj.set("payload", static_cast<int>(payload));
    obj.set("contacts", std::move(arr));
    return obj.dump();
}

std::string makePayloadReportBody(std::uint16_t payload, const std::vector<ms::PayloadValue>& values) {
    Json arr(Json::Array{});
    for (const auto& v : values) {
        Json item(Json::Object{});
        item.set("name", v.name ? v.name : "");
        item.set("value", numOrNull(v.value));
        item.set("unit", v.unit ? v.unit : "");
        arr.push(std::move(item));
    }
    Json obj(Json::Object{});
    obj.set("payload", static_cast<int>(payload));
    obj.set("values", std::move(arr));
    return obj.dump();
}

std::string makeStoreInventoryBody(const std::vector<ms::StoreInfo>& stores) {
    Json arr(Json::Array{});
    for (const auto& s : stores) {
        Json item(Json::Object{});
        item.set("index", static_cast<int>(s.index));
        item.set("payload", static_cast<int>(s.payload));
        item.set("station", s.station);
        item.set("station_name", s.stationName ? s.stationName : "");
        item.set("store", s.store ? s.store : "");
        item.set("mnemonic", s.mnemonic ? s.mnemonic : "");
        item.set("store_class", s.storeClass ? s.storeClass : "");
        item.set("carriage", s.carriage ? s.carriage : "");
        item.set("powerable", s.powerable);
        item.set("jettisonable", s.jettisonable);
        item.set("flyable", s.flyable);
        item.set("status", ms::storeStatusName(s.status));
        item.set("mass_kg", numOrNull(s.massKg));
        item.set("fuel_kg", numOrNull(s.fuelKg));
        item.set("weapon_id", static_cast<double>(s.weapon));
        item.set("bay_doors", numOrNull(s.bayDoors));
        arr.push(std::move(item));
    }
    Json obj(Json::Object{});
    obj.set("stores", std::move(arr));
    return obj.dump();
}

std::string makeProtocolErrorBody(std::string_view code, std::string_view detail) {
    Json obj(Json::Object{});
    obj.set("code", std::string(code));
    obj.set("detail", std::string(detail));
    return obj.dump();
}

std::string makeRefuelStatusBody(std::uint16_t payload, const std::vector<ms::PayloadValue>& values) {
    // Strictly Agent-safe tanker refueling telemetry (zero referee entity truth).
    const int stInt = static_cast<int>(std::lround(findPayloadVal(values, "state", 0.0)));
    const int mInt = static_cast<int>(std::lround(findPayloadVal(values, "method", 0.0)));
    const int brInt = static_cast<int>(std::lround(findPayloadVal(values, "last_breakaway", 0.0)));
    const auto st = (stInt >= 0 && stInt < static_cast<int>(ms::RefuelStateV1::Count))
                        ? static_cast<ms::RefuelStateV1>(stInt)
                        : ms::RefuelStateV1::Stowed;
    const auto method = (mInt >= 0 && mInt < static_cast<int>(ms::RefuelMethodV1::Count))
                            ? static_cast<ms::RefuelMethodV1>(mInt)
                            : ms::RefuelMethodV1::FlyingBoom;
    const auto br = (brInt >= 0 && brInt <= static_cast<int>(ms::RefuelBreakawayReasonV1::PayloadStopped))
                        ? static_cast<ms::RefuelBreakawayReasonV1>(brInt)
                        : ms::RefuelBreakawayReasonV1::None;
    Json obj(Json::Object{});
    obj.set("payload", static_cast<int>(payload));
    obj.set("state", ms::refuelStateNameV1(st));
    obj.set("method", ms::refuelMethodNameV1(method));
    obj.set("receiver_in_box", findPayloadVal(values, "receiver_in_box", 0.0) > 0.5);
    obj.set("commanded_rate_kg_s", numOrNull(findPayloadVal(values, "commanded_rate_kg_s", 0.0)));
    obj.set("actual_transfer_rate_kg_s", numOrNull(findPayloadVal(values, "actual_transfer_rate_kg_s", 0.0)));
    obj.set("total_transferred_kg", numOrNull(findPayloadVal(values, "total_transferred_kg", 0.0)));
    obj.set("boom_length_m", numOrNull(findPayloadVal(values, "boom_length_m")));
    obj.set("boom_az_rad", numOrNull(findPayloadVal(values, "boom_az_rad")));
    obj.set("boom_el_rad", numOrNull(findPayloadVal(values, "boom_el_rad")));
    obj.set("relative_speed_ms", numOrNull(findPayloadVal(values, "relative_speed_ms")));
    obj.set("reserve_fuel_kg", numOrNull(findPayloadVal(values, "reserve_fuel_kg")));
    obj.set("tanker_fuel_kg", numOrNull(findPayloadVal(values, "tanker_fuel_kg")));
    obj.set("last_breakaway", ms::refuelBreakawayReasonNameV1(br));
    return obj.dump();
}

std::string makeCommRelayStatusBody(std::uint16_t payload, const std::vector<ms::PayloadValue>& values) {
    Json obj(Json::Object{});
    obj.set("payload", static_cast<int>(payload));
    obj.set("active", findPayloadVal(values, "active", 0.0) > 0.5);
    obj.set("enabled", findPayloadVal(values, "enabled", 0.0) > 0.5);
    obj.set("relay_available", findPayloadVal(values, "relay_available", 0.0) > 0.5);
    obj.set("jammed", findPayloadVal(values, "jammed", 0.0) > 0.5);
    obj.set("jam_power_dbm", numOrNull(findPayloadVal(values, "jam_power")));
    obj.set("j_to_n_db", numOrNull(findPayloadVal(values, "j_to_n")));
    obj.set("band_min_hz", numOrNull(findPayloadVal(values, "band_min")));
    obj.set("band_max_hz", numOrNull(findPayloadVal(values, "band_max")));
    obj.set("hop_latency_s", numOrNull(findPayloadVal(values, "hop_latency_s")));
    obj.set("max_range_m", numOrNull(findPayloadVal(values, "max_range_m")));
    obj.set("max_hops", static_cast<int>(std::lround(findPayloadVal(values, "max_hops", 2.0))));
    obj.set("relayed_packets", formatUint64(static_cast<std::uint64_t>(std::max(0.0, findPayloadVal(values, "relayed_packets", 0.0)))));
    obj.set("last_relay_time_s", numOrNull(findPayloadVal(values, "last_relay_time_s")));
    return obj.dump();
}

std::string makeComintContactsBody(std::uint16_t payload, const std::vector<ms::Contact>& contacts) {
    // Strictly RF metadata & DF bearings only: ZERO plaintext DMS bytes, ZERO referee entity truth.
    Json arr(Json::Array{});
    for (const auto& c : contacts) {
        if (c.mode != ms::EmitterMode::Datalink) continue;
        Json item(Json::Object{});
        item.set("contact_id", formatUint64(c.id));
        item.set("payload", static_cast<int>(c.payload));
        item.set("band", comintBandForFreq(c.frequencyHz));
        item.set("network_class", comintNetForFreq(c.frequencyHz));
        item.set("frequency_hz", numOrNull(c.frequencyHz));
        item.set("azimuth_rad", numOrNull(c.azimuthRad));
        item.set("elevation_rad", numOrNull(c.elevationRad));
        item.set("bearing_sigma_rad", numOrNull(c.bearingSigmaRad));
        item.set("strength_db", numOrNull(c.strengthDb));
        item.set("range_m", numOrNull(c.rangeM));
        item.set("latitude_rad", numOrNull(c.latitudeRad));
        item.set("longitude_rad", numOrNull(c.longitudeRad));
        item.set("height_m", numOrNull(c.heightM));
        item.set("cep50_m", numOrNull(c.sizeM));
        item.set("first_time_s", numOrNull(c.firstTimeS));
        item.set("time_s", numOrNull(c.timeS));
        arr.push(std::move(item));
    }
    Json obj(Json::Object{});
    obj.set("payload", static_cast<int>(payload));
    obj.set("contacts", std::move(arr));
    return obj.dump();
}

std::string makeTaskOrdersBody(const std::vector<comm::ReceivedTask>& tasks) {
    Json arr(Json::Array{});
    for (const auto& t : tasks) {
        Json item(Json::Object{});
        item.set("source_system", formatUint64(t.from));
        item.set("task_id", formatUint64(t.order.taskId));
        item.set("task_type", taskOrderTypeName(t.order.type));
        item.set("state", receivedTaskStateName(t.state));
        item.set("received_s", numOrNull(t.receivedS));
        item.set("percent", numOrNull(t.percent));
        item.set("latitude_rad", numOrNull(t.order.latitudeRad));
        item.set("longitude_rad", numOrNull(t.order.longitudeRad));
        item.set("altitude_m", numOrNull(t.order.altitudeM));
        item.set("radius_m", numOrNull(t.order.radiusM));
        item.set("start_s", numOrNull(t.order.startS));
        item.set("end_s", numOrNull(t.order.endS));
        item.set("target_source_system", formatUint64(t.order.targetSource));
        item.set("target_payload", static_cast<int>(t.order.targetPayload));
        item.set("target_track_id", formatUint64(t.order.targetTrack));
        arr.push(std::move(item));
    }
    Json obj(Json::Object{});
    obj.set("tasks", std::move(arr));
    return obj.dump();
}

std::string makeStrikeConsentRequestsBody(const std::vector<comm::PendingConsent>& consents) {
    Json arr(Json::Array{});
    for (const auto& c : consents) {
        Json item(Json::Object{});
        item.set("source_system", formatUint64(c.from));
        item.set("request_id", formatUint64(c.request.requestId));
        item.set("strike_activity_id", formatUint64(c.request.strike));
        item.set("received_s", numOrNull(c.receivedS));
        item.set("answered", c.answered);
        item.set("store", std::string(c.request.store, strnlen(c.request.store, sizeof(c.request.store))));
        item.set("quantity", static_cast<int>(c.request.quantity));
        item.set("target_source_system", formatUint64(c.request.targetSource));
        item.set("target_payload", static_cast<int>(c.request.targetPayload));
        item.set("target_track_id", formatUint64(c.request.targetTrack));
        item.set("latitude_rad", numOrNull(c.request.latitudeRad));
        item.set("longitude_rad", numOrNull(c.request.longitudeRad));
        item.set("altitude_m", numOrNull(c.request.altitudeM));
        arr.push(std::move(item));
    }
    Json obj(Json::Object{});
    obj.set("requests", std::move(arr));
    return obj.dump();
}

std::string makePeerStateShareBody(const comm::DmsReceived& rx, const comm::PeerStateShareV1& msg) {
    Json obj(Json::Object{});
    obj.set("source_system", formatUint64(rx.source));
    obj.set("net_id", static_cast<int>(rx.net));
    obj.set("time_sent_s", numOrNull(rx.timeSent));
    obj.set("time_delivered_s", numOrNull(rx.timeDelivered));
    obj.set("emcon_state", comm::peerEmconStateNameV1(static_cast<comm::PeerEmconStateV1>(msg.emconState)));
    obj.set("tactical_intent", comm::peerTacticalIntentNameV1(static_cast<comm::PeerTacticalIntentV1>(msg.tacticalIntent)));
    obj.set("radar_active", msg.radarActive != 0);
    obj.set("jammer_active", msg.jammerActive != 0);
    obj.set("aam_remaining", static_cast<int>(msg.aamRemaining));
    obj.set("ag_remaining", static_cast<int>(msg.agRemaining));
    obj.set("fuel_kg", numOrNull(msg.fuelKg));
    obj.set("playtime_s", numOrNull(msg.playtimeS));
    obj.set("time_s", numOrNull(msg.timeS));
    obj.set("sequence", formatUint64(msg.sequence));
    return obj.dump();
}

std::string makePeerTargetAssignBody(const comm::DmsReceived& rx, const comm::PeerTargetAssignV1& msg) {
    Json obj(Json::Object{});
    obj.set("source_system", formatUint64(rx.source));
    obj.set("net_id", static_cast<int>(rx.net));
    obj.set("time_sent_s", numOrNull(rx.timeSent));
    obj.set("time_delivered_s", numOrNull(rx.timeDelivered));
    obj.set("action", comm::peerAssignActionNameV1(static_cast<comm::PeerAssignActionV1>(msg.action)));
    obj.set("nack_reason", comm::peerAssignNackReasonNameV1(static_cast<comm::PeerAssignNackReasonV1>(msg.nackReason)));
    obj.set("priority", static_cast<int>(msg.priority));
    obj.set("shooter_system", formatUint64(msg.shooterSystem));
    obj.set("track_source_system", formatUint64(msg.trackSourceSystem));
    obj.set("track_payload", static_cast<int>(msg.trackPayload));
    obj.set("assignment_id", formatUint64(msg.assignmentId));
    obj.set("track_id", formatUint64(msg.trackId));
    obj.set("time_s", numOrNull(msg.timeS));
    return obj.dump();
}

std::string makePeerSensorCueBody(const comm::DmsReceived& rx, const comm::PeerSensorCueV1& msg) {
    Json obj(Json::Object{});
    obj.set("source_system", formatUint64(rx.source));
    obj.set("net_id", static_cast<int>(rx.net));
    obj.set("time_sent_s", numOrNull(rx.timeSent));
    obj.set("time_delivered_s", numOrNull(rx.timeDelivered));
    obj.set("cue_kind", comm::peerCueKindNameV1(static_cast<comm::PeerCueKindV1>(msg.cueKind)));
    obj.set("cue_source_system", formatUint64(msg.sourceSystem));
    obj.set("cue_id", formatUint64(msg.cueId));
    obj.set("target_track_id", formatUint64(msg.targetTrackId));
    obj.set("bearing_rad", numOrNull(msg.bearingRad));
    obj.set("elevation_rad", numOrNull(msg.elevationRad));
    obj.set("range_est_m", msg.hasRange ? numOrNull(msg.rangeEstM) : Json(nullptr));
    obj.set("origin_lat_rad", numOrNull(msg.originLatRad));
    obj.set("origin_lon_rad", numOrNull(msg.originLonRad));
    obj.set("origin_alt_m", numOrNull(msg.originAltM));
    obj.set("frequency_hz", numOrNull(msg.frequencyHz));
    obj.set("time_s", numOrNull(msg.timeS));
    return obj.dump();
}

std::string makePeerLeaderHandoverBody(const comm::DmsReceived& rx, const comm::PeerLeaderHandoverV1& msg) {
    Json obj(Json::Object{});
    obj.set("source_system", formatUint64(rx.source));
    obj.set("net_id", static_cast<int>(rx.net));
    obj.set("time_sent_s", numOrNull(rx.timeSent));
    obj.set("time_delivered_s", numOrNull(rx.timeDelivered));
    obj.set("reason", comm::peerHandoverReasonNameV1(static_cast<comm::PeerHandoverReasonV1>(msg.reason)));
    obj.set("accepted", msg.accepted != 0);
    obj.set("package_id", static_cast<int>(msg.packageId));
    obj.set("handover_epoch", static_cast<int>(msg.handoverEpoch));
    obj.set("previous_leader", formatUint64(msg.previousLeader));
    obj.set("new_leader", formatUint64(msg.newLeader));
    obj.set("time_s", numOrNull(msg.timeS));
    return obj.dump();
}

} // namespace fsim::oms
