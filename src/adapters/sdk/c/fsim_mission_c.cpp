// C ABI for Mission Systems over session::World.

#include "fsim/fsim_c.h"
#include "fsim/fsim_fusion.h"
#include "fsim/fsim_weapon_link.h"

#include "CAbiSupport.h"
#include "Handles.h"
#include "simulation/runtime/services/MaReports.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

// --- Mission Systems (ABI 1.49; ADR-30) --------------------------------------------

FSIM_API void fsim_weapon_link_capability_v1_init(fsim_weapon_link_capability_v1* p){if(p)*p={},p->struct_size=sizeof(*p);}
FSIM_API void fsim_weapon_assessment_request_v1_init(fsim_weapon_assessment_request_v1* p){if(p){*p={};p->struct_size=sizeof(*p);p->period_s=.2;p->duration_s=30;}}
FSIM_API void fsim_weapon_assessment_receipt_v1_init(fsim_weapon_assessment_receipt_v1* p){if(p)*p={},p->struct_size=sizeof(*p);}
FSIM_API void fsim_weapon_assessment_status_v1_init(fsim_weapon_assessment_status_v1* p){if(p)*p={},p->struct_size=sizeof(*p);}
FSIM_API void fsim_weapon_feedback_v1_init(fsim_weapon_feedback_v1* p){if(p)*p={},p->struct_size=sizeof(*p);}
FSIM_API void fsim_weapon_fused_designation_v1_init(fsim_weapon_fused_designation_v1* p){if(p)*p={},p->struct_size=sizeof(*p);}

FSIM_API int fsim_weapon_link_instance_v1(fsim_world* world,uint32_t platform,uint64_t* instance) {
    FSIM_AGENT_VEHICLE(world,platform,FSIM_NOT_ALLOWED);
    if(!world||!instance||(!world->world.missionSystems(platform)&&!world->world.c2Node(platform)))
        return fail(FSIM_INVALID_ARGUMENT,"fsim_weapon_link_instance_v1: world, valid endpoint and instance output required");
    return guard("fsim_weapon_link_instance_v1",[&]() -> int {
        world->world.weaponLinkAccessV1();*instance=world->world.weaponLinkInstanceV1();return FSIM_OK;
    });
}
FSIM_API int fsim_weapon_link_capability_get_v1(const fsim_world* world,uint32_t platform,uint32_t weapon,fsim_weapon_link_capability_v1* out) {
    FSIM_AGENT_VEHICLE(world,platform,FSIM_NOT_ALLOWED);
    if(!world||!out||out->struct_size<sizeof(*out))
        return fail(FSIM_INVALID_ARGUMENT,"fsim_weapon_link_capability_get_v1: world and full-sized output required");
    return guard("fsim_weapon_link_capability_get_v1",[&]() -> int {
        const auto c=world->world.weaponLinkCapabilityV1(platform,world->agent?world->agent->controller:0,weapon);
        fsim_weapon_link_capability_v1 v;fsim_weapon_link_capability_v1_init(&v);
        v.weapon=c.weapon;v.instance=c.instance;v.activity=c.activity;v.direction=static_cast<uint32_t>(c.profile.direction);v.reason=static_cast<uint32_t>(c.reason);
        const auto& p=c.profile;v.update_period_s=p.updatePeriodS;v.feedback_period_s=p.feedbackPeriodS;v.latency_s=p.latencyS;
        v.data_rate_bps=p.dataRateBps;v.range_m=p.rangeM;v.frequency_hz=p.frequencyHz;v.maximum_age_s=p.maximumAgeS;
        v.assessment_timeout_s=p.assessmentTimeoutS;v.retention_s=p.retentionS;
        v.loss_probability=p.lossProbability;v.maximum_queue_s=p.maximumQueueS;
        v.queue_capacity=p.queueCapacity;v.report_capacity=p.reportCapacity;v.assessment_capacity=p.assessmentCapacity;v.jitter_s=p.jitterS;
        std::memcpy(v.direction_source,p.directionSource.data(),std::min(p.directionSource.size(),sizeof(v.direction_source)-1));
        return copyOut(v,out)?FSIM_OK:fail(FSIM_INVALID_ARGUMENT,"fsim_weapon_link_capability_get_v1: output struct_size cannot receive a value");
    });
}
FSIM_API int fsim_weapon_fused_designate_v1(fsim_world* world,uint32_t platform,uint64_t instance,uint64_t entity,uint32_t* target) {
    FSIM_AGENT_VEHICLE(world,platform,FSIM_NOT_ALLOWED);
    if(!world||!target)return fail(FSIM_INVALID_ARGUMENT,"fsim_weapon_fused_designate_v1: world and target output required");
    return guard("fsim_weapon_fused_designate_v1",[&]() -> int {*target=world->world.designateFusedV1(platform,instance,entity);return FSIM_OK;});
}
FSIM_API int fsim_weapon_fused_designations_v1(const fsim_world* world,uint32_t platform,fsim_weapon_fused_designation_v1* out,uint32_t max,uint32_t* count) {
    FSIM_AGENT_VEHICLE(world,platform,FSIM_NOT_ALLOWED);
    if(count)*count=0;
    if(!world||!count||(max&&(!out||out[0].struct_size<sizeof(*out))))
        return fail(FSIM_INVALID_ARGUMENT,"fsim_weapon_fused_designations_v1: world, count and full-sized rows for nonzero capacity required");
    return guard("fsim_weapon_fused_designations_v1",[&]() -> int {
        const auto rows=world->world.fusedDesignationsV1(platform);const auto stride=max?out[0].struct_size:0;
        for(std::size_t i=0;i<std::min<std::size_t>(max,rows.size());++i){fsim_weapon_fused_designation_v1 v;fsim_weapon_fused_designation_v1_init(&v);
            v.target=rows[i].target;v.entity=rows[i].entity;v.valid=rows[i].valid;
            auto* slot=reinterpret_cast<fsim_weapon_fused_designation_v1*>(reinterpret_cast<char*>(out)+i*stride);slot->struct_size=stride;copyOut(v,slot);}
        *count=static_cast<uint32_t>(rows.size());return FSIM_OK;
    });
}
FSIM_API int fsim_weapon_assess_v1(fsim_world* world,uint32_t platform,const fsim_weapon_assessment_request_v1* request,fsim_weapon_assessment_receipt_v1* out) {
    FSIM_AGENT_VEHICLE(world,platform,FSIM_NOT_ALLOWED);
    if(!world||!request||request->struct_size<sizeof(*request)||!out||out->struct_size<sizeof(*out))
        return fail(FSIM_INVALID_ARGUMENT,"fsim_weapon_assess_v1: world, full-sized request and full-sized receipt required");
    return guard("fsim_weapon_assess_v1",[&]() -> int {
        fsim::ms::WeaponAssessmentRequestV1 q;q.instance=request->instance;q.weapon=request->weapon;q.requestId=request->request_id;q.periodS=request->period_s;q.durationS=request->duration_s;
        const auto r=world->world.assessWeaponV1(platform,world->agent?world->agent->controller:0,q);
        fsim_weapon_assessment_receipt_v1 v;fsim_weapon_assessment_receipt_v1_init(&v);v.accepted=r.accepted;v.assessment=r.assessment;v.request_id=r.requestId;v.reason=static_cast<uint32_t>(r.reason);
        return copyOut(v,out)?FSIM_OK:fail(FSIM_INVALID_ARGUMENT,"fsim_weapon_assess_v1: output struct_size cannot receive a value");
    });
}
FSIM_API int fsim_weapon_assessment_cancel_v1(fsim_world* world,uint32_t platform,uint64_t instance,uint32_t weapon,uint64_t assessment,uint32_t* canceled) {
    FSIM_AGENT_VEHICLE(world,platform,FSIM_NOT_ALLOWED);
    if(!world||!canceled)return fail(FSIM_INVALID_ARGUMENT,"fsim_weapon_assessment_cancel_v1: world and canceled output required");
    return guard("fsim_weapon_assessment_cancel_v1",[&]() -> int {
        *canceled=world->world.cancelWeaponAssessmentV1(platform,world->agent?world->agent->controller:0,instance,weapon,assessment);return FSIM_OK;
    });
}
FSIM_API int fsim_weapon_assessment_status_get_v1(const fsim_world* world,uint32_t platform,uint32_t weapon,uint64_t assessment,fsim_weapon_assessment_status_v1* out) {
    FSIM_AGENT_VEHICLE(world,platform,FSIM_NOT_ALLOWED);
    if(!world||!out||out->struct_size<sizeof(*out))
        return fail(FSIM_INVALID_ARGUMENT,"fsim_weapon_assessment_status_get_v1: world and full-sized output required");
    return guard("fsim_weapon_assessment_status_get_v1",[&]() -> int {
        const auto r=world->world.weaponAssessmentStatusV1(platform,world->agent?world->agent->controller:0,weapon,assessment);
        fsim_weapon_assessment_status_v1 v;fsim_weapon_assessment_status_v1_init(&v);v.assessment=r.assessment;v.request_id=r.requestId;
        v.state=static_cast<uint32_t>(r.state);v.reason=static_cast<uint32_t>(r.reason);v.requested_time_s=r.requestedTimeS;v.expires_time_s=r.expiresTimeS;
        v.last_received_known=r.lastReceivedTimeS.has_value();v.last_received_time_s=r.lastReceivedTimeS.value_or(0);
        return copyOut(v,out)?FSIM_OK:fail(FSIM_INVALID_ARGUMENT,"fsim_weapon_assessment_status_get_v1: output struct_size cannot receive a value");
    });
}
FSIM_API int fsim_weapon_feedback_get_v1(const fsim_world* world,uint32_t platform,uint32_t weapon,uint64_t assessment,uint64_t since,fsim_weapon_feedback_v1* out,uint32_t max,uint32_t* count) {
    FSIM_AGENT_VEHICLE(world,platform,FSIM_NOT_ALLOWED);
    if(count)*count=0;
    if(!world||!count||(max&&(!out||out[0].struct_size<sizeof(*out))))
        return fail(FSIM_INVALID_ARGUMENT,"fsim_weapon_feedback_get_v1: world, count and full-sized rows for nonzero capacity required");
    return guard("fsim_weapon_feedback_get_v1",[&]() -> int {
        const auto status=world->world.weaponAssessmentStatusV1(platform,world->agent?world->agent->controller:0,weapon,assessment);
        if(status.reason!=fsim::ms::WeaponLinkReasonV1::None&&status.reason!=fsim::ms::WeaponLinkReasonV1::Expired)
            return fail(status.reason==fsim::ms::WeaponLinkReasonV1::NotOwner?FSIM_NOT_ALLOWED:FSIM_INVALID_ARGUMENT,
                "Weapon feedback unavailable, native reason "+std::to_string(static_cast<std::uint32_t>(status.reason)));
        const auto rows=world->world.weaponFeedbackV1(platform,world->agent?world->agent->controller:0,weapon,assessment,since);
        const auto stride=max?out[0].struct_size:0;
        for(std::size_t i=0;i<std::min<std::size_t>(max,rows.size());++i){const auto& r=rows[i];fsim_weapon_feedback_v1 v;fsim_weapon_feedback_v1_init(&v);
            v.weapon=r.weapon;v.assessment=r.assessment;v.sequence=r.sequence;v.sample_time_s=r.sampleTimeS;v.sent_time_s=r.sentTimeS;v.received_time_s=r.receivedTimeS;v.valid_until_s=r.validUntilS;
            v.navigation_valid=r.navigationValid;v.tracking=r.tracking;v.active=r.active;v.supported=r.supported;v.end_of_flight=r.endOfFlight;
            v.time_to_active_known=r.timeToActiveS.has_value();v.time_to_intercept_known=r.timeToInterceptS.has_value();
            v.time_to_active_s=r.timeToActiveS.value_or(0);v.time_to_intercept_s=r.timeToInterceptS.value_or(0);std::copy_n(r.stateEcef,6,v.state_ecef);
            v.navigation_time_s=r.navigationTimeS;v.navigation_gnss_aided=r.navigationGnssAided;
            std::copy_n(r.navigationCovariance,36,v.navigation_covariance);
            auto* slot=reinterpret_cast<fsim_weapon_feedback_v1*>(reinterpret_cast<char*>(out)+i*stride);slot->struct_size=stride;copyOut(v,slot);}
        *count=static_cast<uint32_t>(rows.size());return FSIM_OK;
    });
}

namespace {

const fsim::ms::Host* msHost(const fsim_world* world, uint32_t id) noexcept { return world ? world->world.missionSystems(id) : nullptr; }

/// Mission Systems options; from an agent's handle, the agent's source and controller (ADR-31).
fsim::ms::CommandOptions msOptions(const fsim_world* world, const fsim_ms_options* o) noexcept {
    fsim::ms::CommandOptions out;
    if (o && o->struct_size >= sizeof(uint32_t) * 2) out.source = static_cast<fsim::control::Source>(std::clamp(o->source, 0, 2));
    if (o && o->struct_size >= sizeof(uint32_t) * 3) out.controller = o->controller;
    if (o && o->struct_size >= sizeof(fsim_ms_options)) out.commandId = o->command_id;
    if (world && world->agent) out.source = fsim::control::Source::Policy, out.controller = world->agent->controller;
    return out;
}

int msResult(const fsim::ms::CommandResult& r, fsim_ms_result* out) {
    if (!out) return FSIM_OK;
    fsim_ms_result c;
    fsim_ms_result_init(&c);
    c.status = static_cast<int32_t>(r.status);
    c.reason = static_cast<int32_t>(r.reason);
    c.activity = r.activity;
    c.command_id = r.commandId;
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

int msActivity(const fsim::ms::ActivityRecord& a, fsim_ms_activity_info* out) {
    fsim_ms_activity_info c;
    fsim_ms_activity_info_init(&c);
    c.id = a.id;
    c.capability = a.capability;
    c.payload = a.payload;
    c.source = static_cast<int32_t>(a.source);
    c.controller = a.controller;
    c.command_id = a.commandId;
    c.state = static_cast<int32_t>(a.state);
    c.reason = static_cast<int32_t>(a.reason);
    c.start_time = a.startTime, c.end_time = a.endTime, c.percent = a.percent;
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

} // namespace

FSIM_API void fsim_payload_info_init(fsim_payload_info* info) {
    if (info) *info = fsim_payload_info{}, info->struct_size = sizeof *info;
}
FSIM_API void fsim_ms_capability_info_init(fsim_ms_capability_info* info) {
    if (info) *info = fsim_ms_capability_info{}, info->struct_size = sizeof *info;
}
FSIM_API void fsim_ms_options_init(fsim_ms_options* options) {
    if (options) *options = fsim_ms_options{}, options->struct_size = sizeof *options;
}
FSIM_API void fsim_ms_result_init(fsim_ms_result* result) {
    if (result) *result = fsim_ms_result{}, result->struct_size = sizeof *result;
}
FSIM_API void fsim_ms_activity_info_init(fsim_ms_activity_info* info) {
    if (info) *info = fsim_ms_activity_info{}, info->struct_size = sizeof *info, info->end_time = info->percent = std::nan("");
}

FSIM_API uint32_t fsim_vehicle_payload_count(const fsim_world* world, uint32_t id) {
    FSIM_AGENT_VEHICLE(world, id, 0);
    const auto* h = msHost(world, id);
    return h ? static_cast<uint32_t>(h->payloads().size()) : 0;
}

FSIM_API int fsim_vehicle_payload(const fsim_world* world, uint32_t id, uint32_t index, fsim_payload_info* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    const auto* h = msHost(world, id);
    if (!h || index >= h->payloads().size() || !out) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_payload: bad arguments");
    const fsim::ms::PayloadInfo& p = h->payloads()[index];
    fsim_payload_info c;
    fsim_payload_info_init(&c);
    c.index = p.index, c.name = p.name, c.card = p.card, c.designation = p.designation, c.summary = p.summary;
    c.family = static_cast<int32_t>(p.family), c.state = static_cast<int32_t>(p.state), c.count = p.count, c.source = p.source;
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

FSIM_API uint32_t fsim_vehicle_ms_capability_count(const fsim_world* world, uint32_t id) {
    FSIM_AGENT_VEHICLE(world, id, 0);
    const auto* h = msHost(world, id);
    return h ? static_cast<uint32_t>(h->capabilities().size()) : 0;
}

FSIM_API int fsim_vehicle_ms_capability(const fsim_world* world, uint32_t id, uint32_t index, fsim_ms_capability_info* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    const auto* h = msHost(world, id);
    if (!h || index >= h->capabilities().size() || !out) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_ms_capability: bad arguments");
    const fsim::ms::CapabilityInfo& m = h->capabilities()[index];
    fsim_ms_capability_info c;
    fsim_ms_capability_info_init(&c);
    c.index = m.index, c.payload = m.payload, c.type = static_cast<int32_t>(m.type), c.id = m.id;
    c.support = static_cast<int32_t>(m.support), c.stage = m.stage;
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

FSIM_API int fsim_vehicle_ms_capability_status(const fsim_world* world, uint32_t id, const char* capability, int32_t* availability,
                                               int32_t* reason, double* next_available_s) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !capability) return FSIM_INVALID_ARGUMENT;
    const auto s = world->world.missionCapabilityStatus(id, capability);
    if (availability) *availability = static_cast<int32_t>(s.availability);
    if (reason) *reason = static_cast<int32_t>(s.reason);
    if (next_available_s) *next_available_s = s.nextAvailableS;
    return FSIM_OK;
}

FSIM_API int fsim_vehicle_payload_state(fsim_world* world, uint32_t id, uint32_t payload, int32_t state, const fsim_ms_options* options,
                                        fsim_ms_result* result) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    FSIM_AGENT_AS(world, options, FSIM_NOT_ALLOWED);
    if (!world || state < 0 || state >= static_cast<int32_t>(fsim::ms::PayloadState::Count) || payload > 0xFFFFu)
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_payload_state: bad arguments");
    const fsim::ms::StateCommand c{static_cast<std::uint16_t>(payload), static_cast<fsim::ms::PayloadState>(state)};
    return msResult(world->world.submit(id, c, msOptions(world, options)), result);
}

FSIM_API int fsim_vehicle_payload_bit(fsim_world* world, uint32_t id, uint32_t payload, const fsim_ms_options* options, fsim_ms_result* result) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    FSIM_AGENT_AS(world, options, FSIM_NOT_ALLOWED);
    if (!world || payload > 0xFFFFu) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_payload_bit: bad arguments");
    return msResult(world->world.submit(id, fsim::ms::BitCommand{static_cast<std::uint16_t>(payload)}, msOptions(world, options)), result);
}

FSIM_API int fsim_ms_activity_cancel(fsim_world* world, fsim_activity_id activity, const fsim_ms_options* options, fsim_ms_result* result) {
    FSIM_AGENT_ACTIVITY(world, activity, FSIM_NOT_ALLOWED);
    FSIM_AGENT_AS(world, options, FSIM_NOT_ALLOWED);
    if (!world) return FSIM_INVALID_ARGUMENT;
    const fsim::ms::CommandOptions o = msOptions(world, options);
    return msResult(world->world.cancelMission(static_cast<uint32_t>(activity >> 32), fsim::control::Caller{o.source, o.controller}, activity), result);
}

FSIM_API int fsim_ms_activity_get(const fsim_world* world, fsim_activity_id activity, fsim_ms_activity_info* out) {
    FSIM_AGENT_ACTIVITY(world, activity, FSIM_NOT_ALLOWED);
    const auto* h = msHost(world, static_cast<uint32_t>(activity >> 32));
    const fsim::ms::ActivityRecord* a = h ? h->activity(activity) : nullptr;
    if (!a || !out) return fail(FSIM_INVALID_ARGUMENT, "fsim_ms_activity_get: no such activity");
    return msActivity(*a, out);
}

FSIM_API uint32_t fsim_vehicle_ms_activity_count(const fsim_world* world, uint32_t id) {
    FSIM_AGENT_VEHICLE(world, id, 0);
    const auto* h = msHost(world, id);
    return h ? static_cast<uint32_t>(h->activities().size()) : 0;
}

FSIM_API int fsim_vehicle_ms_activity(const fsim_world* world, uint32_t id, uint32_t index, fsim_ms_activity_info* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    const auto* h = msHost(world, id);
    if (!h || !out) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_ms_activity: bad arguments");
    const auto all = h->activities();
    if (index >= all.size()) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_ms_activity: no activity at that index");
    return msActivity(all[index], out);
}

FSIM_API int fsim_vehicle_payload_fail(fsim_world* world, uint32_t id, uint32_t payload, int failed) {
    FSIM_NOT_AGENT(world, FSIM_NOT_ALLOWED);
    if (!world || payload > 0xFFFFu) return FSIM_INVALID_ARGUMENT;
    const auto r = world->world.failPayload(id, static_cast<std::uint16_t>(payload), failed != 0);
    return r == fsim::ms::Reason::None ? FSIM_OK : fail(FSIM_INVALID_ARGUMENT, std::string("fsim_vehicle_payload_fail: ") + fsim::ms::reasonName(r));
}

FSIM_API const char* fsim_payload_family_name(int family) {
    return family >= 0 && family < static_cast<int>(fsim::ms::Family::Count) ? fsim::ms::familyName(static_cast<fsim::ms::Family>(family)) : "";
}
FSIM_API const char* fsim_payload_state_name(int state) {
    return state >= 0 && state < static_cast<int>(fsim::ms::PayloadState::Count) ? fsim::ms::payloadStateName(static_cast<fsim::ms::PayloadState>(state)) : "";
}
FSIM_API const char* fsim_ms_capability_type_id(int type) {
    return type >= 0 && type < static_cast<int>(fsim::ms::CapabilityType::Count) ? fsim::ms::capabilityTypeId(static_cast<fsim::ms::CapabilityType>(type)) : "";
}
FSIM_API const char* fsim_ms_reason_name(int reason) {
    return reason >= 0 && reason < static_cast<int>(fsim::ms::Reason::Count) ? fsim::ms::reasonName(static_cast<fsim::ms::Reason>(reason)) : "";
}
FSIM_API const char* fsim_ms_reason_description(int reason) {
    return reason >= 0 && reason < static_cast<int>(fsim::ms::Reason::Count) ? fsim::ms::reasonDescription(static_cast<fsim::ms::Reason>(reason)) : "";
}

// --- Weapons in flight and the radio path (ABI 1.50; ADR-30 MS-2) ----------------------

FSIM_API void fsim_weapon_launch_init(fsim_weapon_launch* launch) {
    if (launch) *launch = fsim_weapon_launch{}, launch->struct_size = sizeof *launch, launch->type = "jsbsim:mk82";
}
FSIM_API void fsim_weapon_info_init(fsim_weapon_info* info) {
    if (!info) return;
    *info = fsim_weapon_info{}, info->struct_size = sizeof *info;
    info->end_time_s = info->end_latitude_rad = info->end_longitude_rad = info->end_height_m = info->end_speed_ms = std::nan("");
    info->miss_m = std::nan("");
    info->time_to_go_s = info->time_to_active_s = std::nan("");
    info->seeker = "";
}
FSIM_API void fsim_radio_path_options_init(fsim_radio_path_options* options) {
    if (!options) return;
    const fsim::ms::RadioPathOptions d;
    *options = fsim_radio_path_options{}, options->struct_size = sizeof *options;
    options->frequency_hz = d.frequencyHz, options->polarization = d.polarization, options->time_percent = d.timePercent;
    options->rain_rate_mmh = d.rainRateMmH, options->rain_height_m = d.rainHeightM, options->itm = d.itm ? 1 : 0;
}
FSIM_API void fsim_radio_path_init(fsim_radio_path* path) {
    if (path) *path = fsim_radio_path{}, path->struct_size = sizeof *path;
}

FSIM_API int fsim_world_launch_weapon(fsim_world* world, uint32_t launcher, const fsim_weapon_launch* launch, uint32_t* id) {
    FSIM_NOT_AGENT(world, FSIM_NOT_ALLOWED);
    if (id) *id = 0;
    if (!world || !launch || launch->struct_size < sizeof(fsim_weapon_launch)) return fail(FSIM_INVALID_ARGUMENT, "fsim_world_launch_weapon: bad arguments");
    fsim::ms::WeaponLaunch l;
    if (launch->type && *launch->type) l.type = launch->type;
    if (launch->name) l.name = launch->name;
    for (int i = 0; i < 3; ++i) l.offsetBodyM[i] = launch->offset_body_m[i], l.ejectionBodyMs[i] = launch->ejection_body_ms[i];
    const uint32_t made = world->world.launchWeapon(launcher, l);
    if (!made) return fail(FSIM_INVALID_ARGUMENT, "fsim_world_launch_weapon: no weapon released (an unknown launcher, or its model did not load: see the log)");
    if (id) *id = made;
    return FSIM_OK;
}

FSIM_API uint32_t fsim_world_weapon_count(fsim_world* world) {
    FSIM_NOT_AGENT(world, 0);
    if (!world) return 0;
    world->weapons = world->world.weapons();
    return static_cast<uint32_t>(world->weapons.size());
}

FSIM_API void fsim_weapon_fin_v1_init(fsim_weapon_fin_v1* fin) {
    if(!fin) return;
    *fin={}; fin->struct_size=sizeof(*fin);
    fin->actual_rad=fin->demand_rad=fin->minimum_rad=fin->maximum_rad=fin->rate_rad_s=std::nan("");
}
FSIM_API void fsim_weapon_controls_v1_init(fsim_weapon_controls_v1* controls) {
    if(!controls) return;
    *controls={}; controls->struct_size=sizeof(*controls); controls->controller_time_s=std::nan("");
}
FSIM_API int fsim_world_weapon_controls_v1(const fsim_world* world,uint32_t weapon,
    fsim_weapon_controls_v1* controls,fsim_weapon_fin_v1* fins,uint32_t capacity,uint32_t* required) {
    FSIM_NOT_AGENT(world,FSIM_NOT_ALLOWED);
    if(required) *required=0;
    if(!world || !controls || controls->struct_size<sizeof(uint32_t) || !required ||
       (capacity && (!fins || fins[0].struct_size<sizeof(uint32_t))))
        return fail(FSIM_INVALID_ARGUMENT,"fsim_world_weapon_controls_v1: invalid buffer");
    return guard("fsim_world_weapon_controls_v1",[&]() -> int {
        const auto value=world->world.weaponControlsV1(weapon);
        if(!value) return fail(FSIM_INVALID_ARGUMENT,"unknown live weapon");
        fsim_weapon_controls_v1 head; fsim_weapon_controls_v1_init(&head);
        head.entity=value->entity; head.slot=value->slot; head.generation=value->generation;
        head.available=value->available; head.controller_available=value->controllerAvailable;
        head.sample_time_s=value->sampleTimeS; head.controller_time_s=value->controllerTimeS;
        for(std::size_t i=0;i<3;++i) head.commands[i]=value->commands[i];
        head.fin_count=static_cast<uint32_t>(value->fins.size()); *required=head.fin_count;
        const auto stride=capacity?fins[0].struct_size:0;
        for(uint32_t i=0;i<std::min(capacity,head.fin_count);++i) {
            const auto& f=value->fins[i]; fsim_weapon_fin_v1 row; fsim_weapon_fin_v1_init(&row);
            row.id=f.id; row.native_index=f.nativeIndex; row.valid=f.valid;
            row.failed_stuck=f.failedStuck; row.failed_zero=f.failedZero; row.failed_hardover=f.failedHardover;
            row.actual_rad=f.actualRad; row.demand_rad=f.demandRad; row.minimum_rad=f.minimumRad;
            row.maximum_rad=f.maximumRad; row.rate_rad_s=f.rateRadS;
            auto* destination=reinterpret_cast<fsim_weapon_fin_v1*>(reinterpret_cast<char*>(fins)+static_cast<std::size_t>(i)*stride);
            if(destination->struct_size!=stride || !copyOut(row,destination))
                return fail(FSIM_INVALID_ARGUMENT,"fin rows require one initialized stride");
        }
        return copyOut(head,controls)?FSIM_OK:FSIM_INVALID_ARGUMENT;
    });
}

FSIM_API int fsim_world_weapon(const fsim_world* world, uint32_t index, fsim_weapon_info* out) {
    FSIM_NOT_AGENT(world, FSIM_NOT_ALLOWED);
    if (!world || !out || index >= world->weapons.size()) return fail(FSIM_INVALID_ARGUMENT, "fsim_world_weapon: bad arguments");
    const fsim::ms::WeaponRecord& w = world->weapons[index];
    fsim_weapon_info c;
    fsim_weapon_info_init(&c);
    c.id = w.id, c.launcher = w.launcher;
    auto& strings = const_cast<fsim_world*>(world)->strings;
    c.name = strings.insert(w.name).first->c_str();
    c.type = strings.insert(w.type).first->c_str();
    c.launch_time_s = w.launchTimeS, c.end_time_s = w.endTimeS, c.end = static_cast<int32_t>(w.end);
    c.end_latitude_rad = w.endLatitudeRad, c.end_longitude_rad = w.endLongitudeRad, c.end_height_m = w.endHeightM, c.end_speed_ms = w.endSpeedMs;
    c.store = strings.insert(w.store).first->c_str(); // (ABI 1.56: copied where the caller's struct_size reaches)
    c.station = w.station, c.jettisoned = w.jettisoned ? 1 : 0, c.activity = w.activity, c.target = w.target;
    c.phase = static_cast<int32_t>(w.phase);
    c.seeker = strings.insert(w.seeker).first->c_str();
    c.holding = w.holding, c.miss_m = w.missM;
    c.burning = w.burning, c.tracking = w.tracking, c.supported = w.supported;
    c.time_to_go_s=w.timeToGoS, c.time_to_active_s=w.timeToActiveS;
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

FSIM_API int fsim_vehicle_role(const fsim_world* world, uint32_t id, int32_t* role, uint32_t* launcher) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    const auto* i = world ? world->world.info(id) : nullptr;
    if (!i) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_role: unknown vehicle");
    if (role) *role = static_cast<int32_t>(i->role);
    if (launcher) *launcher = i->launcher;
    return FSIM_OK;
}

FSIM_API int fsim_world_radio_path(const fsim_world* world, uint32_t from, uint32_t to, const fsim_radio_path_options* options,
                                   fsim_radio_path* out) {
    FSIM_NOT_AGENT(world, FSIM_NOT_ALLOWED);
    if (!world || !out) return fail(FSIM_INVALID_ARGUMENT, "fsim_world_radio_path: bad arguments");
    fsim::ms::RadioPathOptions o;
    if (options) {
        if (options->struct_size < sizeof(fsim_radio_path_options)) return fail(FSIM_INVALID_ARGUMENT, "fsim_world_radio_path: options too small");
        o.frequencyHz = options->frequency_hz, o.polarization = options->polarization, o.timePercent = options->time_percent;
        o.rainRateMmH = options->rain_rate_mmh, o.rainHeightM = options->rain_height_m, o.itm = options->itm != 0;
    }
    if (!(o.frequencyHz > 0.0)) return fail(FSIM_INVALID_ARGUMENT, "fsim_world_radio_path: frequency_hz must be above 0");
    const auto p = world->world.radioPath(from, to, o);
    if (!p) return fail(FSIM_INVALID_ARGUMENT, "fsim_world_radio_path: unknown vehicle");
    fsim_radio_path c;
    fsim_radio_path_init(&c);
    c.code = p->code, c.via_itm = p->viaItm ? 1 : 0, c.mode = p->mode, c.terrain_masked = p->terrainMasked ? 1 : 0;
    c.ground_range_m = p->groundRangeM, c.slant_range_m = p->slantRangeM;
    for (int i = 0; i < 2; ++i) c.elevation_rad[i] = p->elevationRad[i], c.azimuth_rad[i] = p->azimuthRad[i];
    c.clearance_m = p->clearanceM;
    c.free_space_db = p->freeSpaceDb, c.basic_db = p->basicDb, c.gas_db = p->gasDb, c.terrain_db = p->terrainDb, c.rain_db = p->rainDb;
    c.total_db = p->totalDb;
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

FSIM_API const char* fsim_role_name(int role) { return fsim::ms::roleName(static_cast<fsim::ms::Role>(role == 1 ? 1 : 0)); }
FSIM_API const char* fsim_weapon_end_name(int end) {
    return end >= 0 && end <= static_cast<int>(fsim::ms::WeaponEnd::Expired) ? fsim::ms::weaponEndName(static_cast<fsim::ms::WeaponEnd>(end)) : "";
}
FSIM_API const char* fsim_weapon_phase_name(int phase) {
    return fsim::ms::weaponPhaseName(static_cast<fsim::ms::WeaponPhase>(phase));
}

FSIM_API void fsim_engagement_event_init(fsim_engagement_event* out) {
    if (!out) return;
    std::memset(out,0,sizeof *out); out->struct_size=sizeof *out; out->kind=out->reason="";
}
FSIM_API void fsim_decoy_state_init(fsim_decoy_state* out) {
    if (!out) return;
    std::memset(out,0,sizeof *out); out->struct_size=sizeof *out;
}
FSIM_API void fsim_launch_zone_init(fsim_launch_zone* out) {
    if (!out) return;
    std::memset(out,0,sizeof *out); out->struct_size=sizeof *out;
}
FSIM_API void fsim_launch_zone_v2_init(fsim_launch_zone_v2* out) {
    if (!out) return;
    std::memset(out,0,sizeof *out); out->struct_size=sizeof *out; out->version=2;
    const double qnan=std::numeric_limits<double>::quiet_NaN();
    out->time_of_flight_s=qnan; out->f_pole_m=qnan; out->a_pole_m=qnan; out->time_of_flight_uncertainty_s=qnan;
}
FSIM_API void fsim_launch_zone_wez_v1_init(fsim_launch_zone_wez_v1* out) {
    if (!out) return;
    std::memset(out,0,sizeof *out); out->struct_size=sizeof *out; out->version=1;
}
FSIM_API uint32_t fsim_world_engagement_count(fsim_world* world,uint64_t since) {
    FSIM_NOT_AGENT(world,0);
    if (!world) return 0;
    world->combatEvents=world->world.engagementEvents(since);
    return static_cast<uint32_t>(world->combatEvents.size());
}
FSIM_API int fsim_world_engagement(const fsim_world* world,uint32_t index,fsim_engagement_event* out) {
    FSIM_NOT_AGENT(world,FSIM_NOT_ALLOWED);
    if (!world || !out || index>=world->combatEvents.size()) return fail(FSIM_INVALID_ARGUMENT,"engagement: bad index");
    const auto& event=world->combatEvents[index];
    fsim_engagement_event c; fsim_engagement_event_init(&c);
    c.serial=event.serial; c.time_s=event.timeS;
    c.kind=const_cast<fsim_world*>(world)->intern(event.kind); c.reason=const_cast<fsim_world*>(world)->intern(event.reason);
    c.entity=event.entity; c.launcher=event.launcher; c.target=event.target; c.destroyed=event.destroyed;
    std::copy_n(event.positionEcef,3,c.position_ecef); std::copy_n(event.velocityEcef,3,c.velocity_ecef);
    return copyOut(c,out)?FSIM_OK:FSIM_INVALID_ARGUMENT;
}
FSIM_API uint32_t fsim_world_decoy_count(fsim_world* world) {
    FSIM_NOT_AGENT(world,0);
    if (!world) return 0;
    world->decoys=world->world.decoys(); return static_cast<uint32_t>(world->decoys.size());
}
FSIM_API int fsim_world_decoy(const fsim_world* world,uint32_t index,fsim_decoy_state* out) {
    FSIM_NOT_AGENT(world,FSIM_NOT_ALLOWED);
    if (!world || !out || index>=world->decoys.size()) return fail(FSIM_INVALID_ARGUMENT,"decoy: bad index");
    const auto& decoy=world->decoys[index]; fsim_decoy_state c; fsim_decoy_state_init(&c);
    c.id=decoy.id; c.owner=decoy.owner; c.flare=decoy.flare; c.age_s=decoy.ageS;
    std::copy_n(decoy.positionEcef,3,c.position_ecef);
    return copyOut(c,out)?FSIM_OK:FSIM_INVALID_ARGUMENT;
}
FSIM_API int fsim_world_dispense(fsim_world* world,uint32_t vehicle,int32_t flare) {
    FSIM_AGENT_VEHICLE(world,vehicle,FSIM_NOT_ALLOWED);
    if (!world || (flare!=0 && flare!=1)) return fail(FSIM_INVALID_ARGUMENT,"dispense: invalid kind");
    const auto reason=world->world.dispense(vehicle,flare!=0);
    return reason==fsim::ms::Reason::None?FSIM_OK:fail(FSIM_INVALID_ARGUMENT,fsim::ms::reasonName(reason));
}
FSIM_API int fsim_world_countermeasures(const fsim_world* world,uint32_t vehicle,uint32_t* chaff,uint32_t* flare) {
    FSIM_AGENT_VEHICLE(world,vehicle,FSIM_NOT_ALLOWED);
    if (!world || !chaff || !flare || !world->world.alive(vehicle)) return fail(FSIM_INVALID_ARGUMENT,"countermeasures: unknown vehicle");
    const auto inventory=world->world.countermeasures(vehicle); *chaff=inventory.chaff; *flare=inventory.flare; return FSIM_OK;
}
FSIM_API int fsim_world_seeker_target(const fsim_world* world,uint32_t vehicle,const char* store,uint32_t* target) {
    FSIM_NOT_AGENT(world,FSIM_NOT_ALLOWED);
    if (!world || !store || !target || !world->world.alive(vehicle)) return fail(FSIM_INVALID_ARGUMENT,"seeker: unknown vehicle");
    *target=world->world.seekerTarget(vehicle,store); return FSIM_OK;
}
FSIM_API int fsim_world_launch_zone(const fsim_world* world,uint32_t vehicle,const char* store,uint32_t target,fsim_launch_zone* out) {
    FSIM_AGENT_VEHICLE(world,vehicle,FSIM_NOT_ALLOWED);
    if (!world || !store || !out || !world->world.alive(vehicle)) return fail(FSIM_INVALID_ARGUMENT,"launch zone: invalid launcher");
    // An agent may use only its own designation, never another aircraft's true state.
    if (world->agent) {
        const auto* designation=world->world.designation(target);
        if (!designation || designation->owner!=vehicle) return fail(FSIM_NOT_ALLOWED,"launch zone: own designation required");
    }
    if (!world->world.vehicleState(target)) return fail(FSIM_INVALID_ARGUMENT,"launch zone: unknown target");
    const auto zone=world->world.launchZone(vehicle,store,target); fsim_launch_zone c; fsim_launch_zone_init(&c);
    c.maximum_m=zone.maximumM; c.no_escape_m=zone.noEscapeM; c.minimum_m=zone.minimumM;
    return copyOut(c,out)?FSIM_OK:FSIM_INVALID_ARGUMENT;
}
FSIM_API int fsim_world_launch_zone_v2(const fsim_world* world,uint32_t vehicle,const char* store,uint32_t target,fsim_launch_zone_v2* out) {
    FSIM_AGENT_VEHICLE(world,vehicle,FSIM_NOT_ALLOWED);
    if (!world || !store || !out || !world->world.alive(vehicle)) return fail(FSIM_INVALID_ARGUMENT,"launch zone v2: invalid launcher");
    if (world->agent) {
        const auto* designation=world->world.designation(target);
        if (!designation || designation->owner!=vehicle) return fail(FSIM_NOT_ALLOWED,"launch zone v2: own designation required");
    }
    if (!world->world.vehicleState(target)) return fail(FSIM_INVALID_ARGUMENT,"launch zone v2: unknown target");
    const auto z=world->world.launchZoneV2(vehicle,store,target);
    fsim_launch_zone_v2 c; fsim_launch_zone_v2_init(&c);
    c.version=z.version;
    c.maximum_m=z.maximumM; c.no_escape_m=z.noEscapeM; c.minimum_m=z.minimumM;
    c.probability_intercept_m=z.probabilityInterceptM;
    c.slant_range_m=z.slantRangeM; c.closing_speed_ms=z.closingSpeedMs;
    c.aspect_rad=z.aspectRad; c.off_boresight_rad=z.offBoresightRad;
    c.time_of_flight_s=z.timeOfFlightS; c.f_pole_m=z.fPoleM; c.a_pole_m=z.aPoleM;
    c.maximum_uncertainty_m=z.maximumUncertaintyM; c.no_escape_uncertainty_m=z.noEscapeUncertaintyM;
    c.minimum_uncertainty_m=z.minimumUncertaintyM; c.time_of_flight_uncertainty_s=z.timeOfFlightUncertaintyS;
    c.valid=z.valid?1:0; c.flyout_derived=z.flyoutDerived?1:0; c.in_envelope=z.inEnvelope?1:0;
    c.in_range=z.inRange?1:0; c.in_no_escape=z.inNoEscape?1:0;
    std::snprintf(c.basis,sizeof c.basis,"%s",z.basis.c_str());
    std::snprintf(c.table_sha256,sizeof c.table_sha256,"%s",z.tableSha256.c_str());
    return copyOut(c,out)?FSIM_OK:FSIM_INVALID_ARGUMENT;
}
FSIM_API int fsim_world_launch_zone_wez_v1(const fsim_world* world,uint32_t vehicle,const char* store,uint32_t target,fsim_launch_zone_wez_v1* out) {
    FSIM_AGENT_VEHICLE(world,vehicle,FSIM_NOT_ALLOWED);
    if (!world || !store || !out || !world->world.alive(vehicle)) return fail(FSIM_INVALID_ARGUMENT,"launch zone wez: invalid launcher");
    if (world->agent) {
        const auto* designation=world->world.designation(target);
        if (!designation || designation->owner!=vehicle) return fail(FSIM_NOT_ALLOWED,"launch zone wez: own designation required");
    }
    if (!world->world.vehicleState(target)) return fail(FSIM_INVALID_ARGUMENT,"launch zone wez: unknown target");
    const auto w=world->world.launchZoneWezV1(vehicle,store,target);
    fsim_launch_zone_wez_v1 c; fsim_launch_zone_wez_v1_init(&c);
    c.version=w.version;
    c.valid=w.valid?1:0; c.flyout_derived=w.flyoutDerived?1:0; c.in_envelope=w.inEnvelope?1:0;
    c.launch_altitude_m=w.launchAltitudeM; c.launch_mach=w.launchMach;
    c.target_altitude_m=w.targetAltitudeM; c.target_mach=w.targetMach;
    c.max_off_boresight_rad=w.maxOffBoresightRad;
    std::snprintf(c.basis,sizeof c.basis,"%s",w.basis.c_str());
    std::snprintf(c.table_sha256,sizeof c.table_sha256,"%s",w.tableSha256.c_str());
    const std::size_t n=std::min<std::size_t>(w.aspectContour.size(),16);
    c.sample_count=static_cast<uint32_t>(n);
    for (std::size_t i=0;i<n;++i) {
        c.samples[i].aspect_rad=w.aspectContour[i].aspectRad;
        c.samples[i].maximum_m=w.aspectContour[i].maximumM;
        c.samples[i].no_escape_m=w.aspectContour[i].noEscapeM;
        c.samples[i].minimum_m=w.aspectContour[i].minimumM;
        c.samples[i].maximum_uncertainty_m=w.aspectContour[i].maximumUncertaintyM;
        c.samples[i].no_escape_uncertainty_m=w.aspectContour[i].noEscapeUncertaintyM;
    }
    return copyOut(c,out)?FSIM_OK:FSIM_INVALID_ARGUMENT;
}

// --- AMTI (ABI 1.52; ADR-30 MS-4) -------------------------------------------------------

FSIM_API void fsim_amti_command_init(fsim_amti_command* command) {
    if (!command) return;
    const fsim::ms::AmtiCommand d;
    *command = fsim_amti_command{}, command->struct_size = sizeof *command;
    command->mode = static_cast<int32_t>(d.mode), command->bars = d.bars;
    command->azimuth_centre_rad = d.azimuthCentreRad, command->azimuth_half_width_rad = d.azimuthHalfWidthRad;
    command->elevation_centre_rad = d.elevationCentreRad, command->range_scale_m = d.rangeScaleM;
    command->task = static_cast<int32_t>(d.task), command->elevation_half_width_rad = d.elevationHalfWidthRad;
}

FSIM_API int fsim_amti_command_acm(fsim_amti_command* command, int pattern) {
    if (!command || command->struct_size < sizeof(fsim_amti_command) || pattern < 0 ||
        pattern > static_cast<int>(fsim::ms::AcmPattern::VerticalScan))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_amti_command_acm: bad arguments");
    const fsim::ms::AmtiCommand d = fsim::ms::acmCommand(0, static_cast<fsim::ms::AcmPattern>(pattern));
    command->mode = static_cast<int32_t>(d.mode), command->bars = d.bars, command->task = static_cast<int32_t>(d.task);
    command->azimuth_centre_rad = d.azimuthCentreRad, command->azimuth_half_width_rad = d.azimuthHalfWidthRad;
    command->elevation_centre_rad = d.elevationCentreRad, command->elevation_half_width_rad = d.elevationHalfWidthRad;
    command->range_scale_m = d.rangeScaleM, command->signal_level = 0, command->track = 0;
    return FSIM_OK;
}
FSIM_API void fsim_amti_detection_init(fsim_amti_detection* detection) {
    if (detection) *detection = fsim_amti_detection{}, detection->struct_size = sizeof *detection;
}
FSIM_API void fsim_radar_status_init(fsim_radar_status* status) {
    if (status) *status = fsim_radar_status{}, status->struct_size = sizeof *status;
}

FSIM_API int fsim_vehicle_amti_search(fsim_world* world, uint32_t id, const fsim_amti_command* command, const fsim_ms_options* options,
                                      fsim_ms_result* result) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    FSIM_AGENT_AS(world, options, FSIM_NOT_ALLOWED);
    // (a caller from before ABI 1.55 has no signal_level: its struct ends before it)
    if (!world || !command || command->struct_size < offsetof(fsim_amti_command, signal_level) || command->payload > 0xFFFFu)
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_amti_search: bad arguments");
    fsim::ms::AmtiCommand c;
    c.payload = static_cast<std::uint16_t>(command->payload);
    if (command->mode < 0 || command->mode > static_cast<int32_t>(fsim::ms::AmtiMode::SingleTargetTrack))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_amti_search: unknown mode");
    c.mode = static_cast<fsim::ms::AmtiMode>(command->mode);
    c.bars = command->bars;
    c.azimuthCentreRad = command->azimuth_centre_rad, c.azimuthHalfWidthRad = command->azimuth_half_width_rad;
    c.elevationCentreRad = command->elevation_centre_rad, c.rangeScaleM = command->range_scale_m;
    if (command->struct_size >= offsetof(fsim_amti_command, signal_level) + sizeof command->signal_level) c.signalLevel = command->signal_level != 0;
    // (a caller from before ABI 1.70 has none of MS-4b's: a volume's search)
    if (command->struct_size >= offsetof(fsim_amti_command, elevation_half_width_rad) + sizeof command->elevation_half_width_rad) {
        if (command->task < 0 || command->task > static_cast<int32_t>(fsim::ms::AmtiTask::Track))
            return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_amti_search: unknown task");
        c.task = static_cast<fsim::ms::AmtiTask>(command->task);
        c.track = command->track, c.illuminate = command->illuminate != 0, c.elevationHalfWidthRad = command->elevation_half_width_rad;
    }
    return msResult(world->world.submit(id, c, msOptions(world, options)), result);
}

FSIM_API int fsim_vehicle_radar_status(const fsim_world* world, uint32_t id, uint32_t payload, fsim_radar_status* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    const auto* h = msHost(world, id);
    if (!h || !out || payload > 0xFFFFu || !h->radar(static_cast<std::uint16_t>(payload)))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_radar_status: no such radar");
    const fsim::ms::RadarStatus s = h->radarStatus(static_cast<std::uint16_t>(payload));
    fsim_radar_status c;
    fsim_radar_status_init(&c);
    c.searching = s.searching ? 1 : 0, c.activity = s.activity, c.mode = static_cast<int32_t>(s.mode), c.bars = s.bars;
    c.rotodome = s.rotodome ? 1 : 0, c.electronic = s.electronic ? 1 : 0;
    c.beam_azimuth_rad = s.beamAzimuthRad, c.beam_elevation_rad = s.beamElevationRad, c.frame_period_s = s.framePeriodS;
    c.azimuth_centre_rad = s.azimuthCentreRad, c.azimuth_half_width_rad = s.azimuthHalfWidthRad;
    c.elevation_centre_rad = s.elevationCentreRad, c.range_scale_m = s.rangeScaleM;
    c.azimuth_limit_rad = s.azimuthLimitRad, c.elevation_limit_rad = s.elevationLimitRad;
    c.instrumented_range_m = s.instrumentedRangeM, c.frequency_hz = s.frequencyHz;
    c.beamwidth_azimuth_rad = s.beamwidthAzimuthRad, c.beamwidth_elevation_rad = s.beamwidthElevationRad;
    c.dwells = s.dwells, c.detections = s.detections;
    c.false_alarms = s.falseAlarms, c.tracks = s.tracks, c.tentative_tracks = s.tentativeTracks;
    c.signal_level = s.signalLevel ? 1 : 0;
    c.task = static_cast<int32_t>(s.task), c.designated_track = s.designatedTrack;
    c.acquiring = s.acquiring ? 1 : 0, c.illuminating = s.illuminating ? 1 : 0, c.track_memory_s = s.trackMemoryS;
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

FSIM_API void fsim_amti_track_init(fsim_amti_track* track) {
    if (track) *track = fsim_amti_track{}, track->struct_size = sizeof *track;
}

FSIM_API int fsim_vehicle_amti_tracks(const fsim_world* world, uint32_t id, uint32_t payload, fsim_amti_track* out, uint32_t max,
                                      uint32_t* count) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !count || payload > 0xFFFFu || (max && (!out || out[0].struct_size < sizeof(uint32_t)))) return FSIM_INVALID_ARGUMENT;
    return guard("fsim_vehicle_amti_tracks", [&]() -> int {
        const auto list = world->world.amtiTracks(id, static_cast<std::uint16_t>(payload));
        const uint32_t stride = max ? out[0].struct_size : 0;
        for (std::size_t i = 0; i < list.size() && i < max; ++i) {
            const fsim::ms::AmtiTrack& t = list[i];
            fsim_amti_track c;
            fsim_amti_track_init(&c);
            c.payload = t.payload, c.id = t.id, c.time_s = t.timeS, c.last_update_s = t.lastUpdateS, c.updates = t.updates;
            c.truth = world->agent ? 0 : t.truth; // (ADR-31: the referee's)
            c.latitude_rad = t.latitudeRad, c.longitude_rad = t.longitudeRad, c.height_m = t.heightM;
            for (int k = 0; k < 3; ++k) c.velocity_ned_ms[k] = t.velocityNedMs[k];
            c.position_sigma_m = t.positionSigmaM, c.velocity_sigma_ms = t.velocitySigmaMs;
            c.range_m = t.rangeM, c.azimuth_rad = t.azimuthRad, c.elevation_rad = t.elevationRad, c.range_rate_ms = t.rangeRateMs;
            for (int k = 0; k < 6; ++k) c.state_ecef[k] = t.stateEcef[k];
            for (int k = 0; k < 36; ++k) c.covariance_ecef[k] = t.covarianceEcef[k];
            auto* slot = reinterpret_cast<fsim_amti_track*>(reinterpret_cast<char*>(out) + i * stride);
            slot->struct_size = stride;
            copyOut(c, slot);
        }
        *count = static_cast<uint32_t>(list.size());
        return FSIM_OK;
    });
}

// --- Contacts (ABI 1.71; ADR-30 MS-9a) --------------------------------------------------

FSIM_API void fsim_fused_entity_v1_init(fsim_fused_entity_v1* v){if(v)*v={},v->struct_size=sizeof(*v);}
FSIM_API void fsim_fusion_source_v1_init(fsim_fusion_source_v1* v){if(v)*v={},v->struct_size=sizeof(*v);}
FSIM_API void fsim_fusion_status_v1_init(fsim_fusion_status_v1* v){if(v)*v={},v->struct_size=sizeof(*v);}

FSIM_API int fsim_vehicle_fused_tracks_v1(const fsim_world* world,uint32_t entity,fsim_fused_entity_v1* out,uint32_t max,uint32_t* count) {
    FSIM_AGENT_VEHICLE(world,entity,FSIM_NOT_ALLOWED);
    if(!world||!count||(max&&(!out||out[0].struct_size<sizeof(fsim_fused_entity_v1))))return FSIM_INVALID_ARGUMENT;
    return guard("fsim_vehicle_fused_tracks_v1",[&]() -> int {
        const auto list=world->world.fusedTracksV1(entity);const auto stride=max?out[0].struct_size:0;
        for(std::size_t i=0;i<std::min<std::size_t>(max,list.size());++i) {
            fsim_fused_entity_v1 v;fsim_fused_entity_v1_init(&v);const auto& t=list[i];
            v.id=t.id;v.state=static_cast<uint32_t>(t.state);v.time_s=t.timeS;v.last_update_s=t.lastUpdateS;v.valid_until_s=t.validUntilS;
            v.identity_known=t.identityKnown;v.standard_identity=t.standardIdentity;v.source_count=static_cast<uint32_t>(t.sources.size());
            std::copy(std::begin(t.stateEcef),std::end(t.stateEcef),v.state_ecef);
            std::copy(std::begin(t.covarianceEcef),std::end(t.covarianceEcef),v.covariance_ecef);
            auto* slot=reinterpret_cast<fsim_fused_entity_v1*>(reinterpret_cast<char*>(out)+i*stride);slot->struct_size=stride;copyOut(v,slot);
        }
        *count=static_cast<uint32_t>(list.size());return FSIM_OK;
    });
}
FSIM_API int fsim_vehicle_fused_sources_v1(const fsim_world* world,uint32_t entity,uint64_t fused_id,fsim_fusion_source_v1* out,uint32_t max,uint32_t* count) {
    FSIM_AGENT_VEHICLE(world,entity,FSIM_NOT_ALLOWED);
    if(!world||!count||!fused_id||(max&&(!out||out[0].struct_size<sizeof(fsim_fusion_source_v1))))return FSIM_INVALID_ARGUMENT;
    return guard("fsim_vehicle_fused_sources_v1",[&]() -> int {
        for(const auto& t:world->world.fusedTracksV1(entity))if(t.id==fused_id) {
            const auto stride=max?out[0].struct_size:0;
            for(std::size_t i=0;i<std::min<std::size_t>(max,t.sources.size());++i) {
                fsim_fusion_source_v1 v;fsim_fusion_source_v1_init(&v);const auto& s=t.sources[i];
                v.kind=static_cast<uint32_t>(s.kind);v.system=s.system;v.payload=s.payload;v.track=s.track;
                v.sample_time_s=s.sampleTimeS;v.received_time_s=s.receivedTimeS;v.diagonal_link_covariance=s.diagonalLinkCovariance;
                auto* slot=reinterpret_cast<fsim_fusion_source_v1*>(reinterpret_cast<char*>(out)+i*stride);slot->struct_size=stride;copyOut(v,slot);
            }
            *count=static_cast<uint32_t>(t.sources.size());return FSIM_OK;
        }
        *count=0;return FSIM_INVALID_ARGUMENT;
    });
}
FSIM_API int fsim_vehicle_fusion_status_v1(const fsim_world* world,uint32_t entity,fsim_fusion_status_v1* out) {
    FSIM_AGENT_VEHICLE(world,entity,FSIM_NOT_ALLOWED);
    if(!world||!out||out->struct_size<sizeof(*out))return FSIM_INVALID_ARGUMENT;
    return guard("fsim_vehicle_fusion_status_v1",[&]() -> int {
        const auto s=world->world.fusionStatusV1(entity);fsim_fusion_status_v1 v;fsim_fusion_status_v1_init(&v);
        v.time_s=s.timeS;v.entity_capacity=s.entityCapacity;v.source_capacity=s.sourceCapacity;
        v.rejected_inputs=s.rejectedInputs;v.capacity_refusals=s.capacityRefusals;
        return copyOut(v,out)?FSIM_OK:FSIM_INVALID_ARGUMENT;
    });
}

FSIM_API void fsim_contact_init(fsim_contact* contact) {
    if (contact) *contact = fsim_contact{}, contact->struct_size = sizeof *contact;
}

FSIM_API int fsim_vehicle_contacts(const fsim_world* world, uint32_t id, uint32_t payload, fsim_contact* out, uint32_t max, uint32_t* count) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !count || payload > 0xFFFFu || (max && (!out || out[0].struct_size < sizeof(uint32_t)))) return FSIM_INVALID_ARGUMENT;
    return guard("fsim_vehicle_contacts", [&]() -> int {
        const auto list = world->world.contacts(id, static_cast<std::uint16_t>(payload));
        const uint32_t stride = max ? out[0].struct_size : 0;
        for (std::size_t i = 0; i < list.size() && i < max; ++i) {
            const fsim::ms::Contact& t = list[i];
            fsim_contact c;
            fsim_contact_init(&c);
            c.payload = t.payload, c.id = t.id, c.kind = static_cast<int32_t>(t.kind), c.mode = static_cast<int32_t>(t.mode);
            c.warning = t.warning ? 1 : 0;
            c.truth = world->agent ? 0 : t.truth; // (ADR-31: the referee's)
            c.first_time_s = t.firstTimeS, c.time_s = t.timeS;
            c.azimuth_rad = t.azimuthRad, c.elevation_rad = t.elevationRad, c.bearing_sigma_rad = t.bearingSigmaRad;
            c.range_m = t.rangeM, c.range_rate_ms = t.rangeRateMs;
            c.latitude_rad = t.latitudeRad, c.longitude_rad = t.longitudeRad, c.height_m = t.heightM;
            c.strength_db = t.strengthDb, c.frequency_hz = t.frequencyHz, c.size_m = t.sizeM;
            auto* slot = reinterpret_cast<fsim_contact*>(reinterpret_cast<char*>(out) + i * stride);
            slot->struct_size = stride;
            copyOut(c, slot);
        }
        *count = static_cast<uint32_t>(list.size());
        return FSIM_OK;
    });
}

FSIM_API const char* fsim_contact_kind_name(int kind) {
    return kind >= 0 && kind < static_cast<int>(fsim::ms::ContactKind::Count) ? fsim::ms::contactKindName(static_cast<fsim::ms::ContactKind>(kind)) : "";
}
FSIM_API const char* fsim_emitter_mode_name(int mode) {
    return mode >= 0 && mode < static_cast<int>(fsim::ms::EmitterMode::Count) ? fsim::ms::emitterModeName(static_cast<fsim::ms::EmitterMode>(mode)) : "";
}

FSIM_API void fsim_payload_task_init(fsim_payload_task* task) {
    if (!task) return;
    *task = fsim_payload_task{};
    task->struct_size = sizeof *task;
    task->kind = FSIM_TASK_SEARCH;
    task->salvos = 1;
    task->interval_s = 0.5;
    const double qnan = std::numeric_limits<double>::quiet_NaN();
    task->azimuth_half_width_rad = qnan;
    task->elevation_half_width_rad = qnan;
    task->range_scale_m = qnan;
    task->frequency_hz = qnan;
    task->bandwidth_hz = qnan;
    task->latitude_rad = qnan;
    task->longitude_rad = qnan;
    task->resolution_m = qnan;
    task->duration_s = qnan;
}

FSIM_API void fsim_payload_value_init(fsim_payload_value* value) {
    if (value) *value = fsim_payload_value{}, value->struct_size = sizeof *value, value->name = "", value->unit = "";
}

FSIM_API const char* fsim_task_kind_name(int kind) {
    return kind >= 0 && kind < static_cast<int>(fsim::ms::TaskKind::Count)
               ? fsim::ms::taskKindName(static_cast<fsim::ms::TaskKind>(kind))
               : "";
}

FSIM_API int fsim_vehicle_payload_task(fsim_world* world, uint32_t id, const fsim_payload_task* task,
                                       const fsim_ms_options* options, fsim_ms_result* result) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    FSIM_AGENT_AS(world, options, FSIM_NOT_ALLOWED);
    if (!world || !task || task->struct_size < sizeof(fsim_payload_task) || task->payload > 0xFFFFu)
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_payload_task: bad arguments");
    if (task->kind < 0 || task->kind >= static_cast<int32_t>(fsim::ms::TaskKind::Count))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_payload_task: unknown task kind");
    fsim::ms::PayloadTask t;
    t.payload = static_cast<std::uint16_t>(task->payload);
    t.kind = static_cast<fsim::ms::TaskKind>(task->kind);
    t.contact = task->contact;
    t.chaff = task->chaff;
    t.flares = task->flares;
    t.salvos = task->salvos;
    t.intervalS = task->interval_s;
    t.rounds = task->rounds;
    t.azimuthCentreRad = task->azimuth_centre_rad;
    t.elevationCentreRad = task->elevation_centre_rad;
    t.azimuthHalfWidthRad = task->azimuth_half_width_rad;
    t.elevationHalfWidthRad = task->elevation_half_width_rad;
    t.rangeScaleM = task->range_scale_m;
    t.frequencyHz = task->frequency_hz;
    t.bandwidthHz = task->bandwidth_hz;
    t.latitudeRad = task->latitude_rad;
    t.longitudeRad = task->longitude_rad;
    t.resolutionM = task->resolution_m;
    t.durationS = task->duration_s;
    return msResult(world->world.submit(id, t, msOptions(world, options)), result);
}

FSIM_API void fsim_ea_deception_command_init(fsim_ea_deception_command* command) {
    if (!command) return;
    *command = fsim_ea_deception_command{};
    command->struct_size = sizeof *command;
    command->version = 1u;
    command->mode = FSIM_EA_DECEPTION_FALSE_TARGETS;
    command->false_target_count = 3;
    const double qnan = std::numeric_limits<double>::quiet_NaN();
    command->azimuth_half_width_rad = qnan;
    command->elevation_half_width_rad = qnan;
    command->frequency_hz = qnan;
    command->bandwidth_hz = qnan;
    command->duration_s = qnan;
    command->range_pull_rate_ms = 180.0;
    command->range_pull_max_m = 4500.0;
    command->velocity_pull_rate_ms2 = 35.0;
    command->velocity_pull_max_ms = 260.0;
    command->false_target_rcs_m2 = qnan;
}

FSIM_API const char* fsim_ea_deception_mode_name(int mode) {
    return mode >= 0 && mode < static_cast<int>(fsim::ms::EaDeceptionModeV1::Count)
               ? fsim::ms::eaDeceptionModeName(static_cast<fsim::ms::EaDeceptionModeV1>(mode))
               : "";
}

FSIM_API int fsim_vehicle_ea_deception(fsim_world* world, uint32_t id, const fsim_ea_deception_command* command,
                                       const fsim_ms_options* options, fsim_ms_result* result) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    FSIM_AGENT_AS(world, options, FSIM_NOT_ALLOWED);
    if (!world || !command || command->struct_size < sizeof(fsim_ea_deception_command) || command->version != 1u ||
        command->reserved != 0 || command->payload > 0xFFFFu)
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_ea_deception: bad arguments");
    if (command->mode < 0 || command->mode >= static_cast<int32_t>(fsim::ms::EaDeceptionModeV1::Count))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_ea_deception: unknown deception mode");
    fsim::ms::EaDeceptionCommandV1 c;
    c.version = command->version;
    c.payload = static_cast<std::uint16_t>(command->payload);
    c.mode = static_cast<fsim::ms::EaDeceptionModeV1>(command->mode);
    c.contact = command->contact;
    c.azimuthCentreRad = command->azimuth_centre_rad;
    c.elevationCentreRad = command->elevation_centre_rad;
    c.azimuthHalfWidthRad = command->azimuth_half_width_rad;
    c.elevationHalfWidthRad = command->elevation_half_width_rad;
    c.frequencyHz = command->frequency_hz;
    c.bandwidthHz = command->bandwidth_hz;
    c.durationS = command->duration_s;
    c.falseTargetCount = command->false_target_count;
    c.rangeOffsetM = command->range_offset_m;
    c.rangePullRateMs = command->range_pull_rate_ms;
    c.rangePullMaxM = command->range_pull_max_m;
    c.velocityOffsetMs = command->velocity_offset_ms;
    c.velocityPullRateMs2 = command->velocity_pull_rate_ms2;
    c.velocityPullMaxMs = command->velocity_pull_max_ms;
    c.falseTargetRcsM2 = command->false_target_rcs_m2;
    return msResult(world->world.submit(id, c, msOptions(world, options)), result);
}

FSIM_API int fsim_vehicle_payload_report(const fsim_world* world, uint32_t id, uint32_t payload,
                                         fsim_payload_value* out, uint32_t max, uint32_t* count) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !count || payload > 0xFFFFu || (max && (!out || out[0].struct_size < sizeof(uint32_t))))
        return FSIM_INVALID_ARGUMENT;
    return guard("fsim_vehicle_payload_report", [&]() -> int {
        const auto list = world->world.payloadReport(id, static_cast<std::uint16_t>(payload));
        const uint32_t stride = max ? out[0].struct_size : 0;
        for (std::size_t i = 0; i < list.size() && i < max; ++i) {
            const fsim::ms::PayloadValue& v = list[i];
            fsim_payload_value c;
            fsim_payload_value_init(&c);
            c.name = v.name ? v.name : "";
            c.value = v.value;
            c.unit = v.unit ? v.unit : "";
            auto* slot = reinterpret_cast<fsim_payload_value*>(reinterpret_cast<char*>(out) + i * stride);
            slot->struct_size = stride;
            copyOut(c, slot);
        }
        *count = static_cast<uint32_t>(list.size());
        return FSIM_OK;
    });
}

FSIM_API int fsim_vehicle_amti_detections(const fsim_world* world, uint32_t id, uint32_t payload, uint64_t since, fsim_amti_detection* out,
                                          uint32_t max, uint32_t* count) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !count || payload > 0xFFFFu || (max && (!out || out[0].struct_size < sizeof(uint32_t)))) return FSIM_INVALID_ARGUMENT;
    return guard("fsim_vehicle_amti_detections", [&]() -> int {
        const auto list = world->world.amtiDetections(id, static_cast<std::uint16_t>(payload), since);
        const uint32_t stride = max ? out[0].struct_size : 0;
        for (std::size_t i = 0; i < list.size() && i < max; ++i) {
            const fsim::ms::AmtiDetection& d = list[i];
            fsim_amti_detection c;
            fsim_amti_detection_init(&c);
            c.payload = d.payload, c.serial = d.serial, c.time_s = d.timeS, c.truth = world->agent ? 0 : d.truth; // (ADR-31: the referee's)
            c.range_m = d.rangeM, c.azimuth_rad = d.azimuthRad, c.elevation_rad = d.elevationRad, c.range_rate_ms = d.rangeRateMs;
            c.snr_db = d.snrDb, c.latitude_rad = d.latitudeRad, c.longitude_rad = d.longitudeRad, c.height_m = d.heightM;
            auto* slot = reinterpret_cast<fsim_amti_detection*>(reinterpret_cast<char*>(out) + i * stride);
            slot->struct_size = stride; // (the caller's header's size: only the first is read)
            copyOut(c, slot);
        }
        *count = static_cast<uint32_t>(list.size());
        return FSIM_OK;
    });
}

FSIM_API const char* fsim_amti_mode_name(int mode) {
    if (mode < 0 || mode > static_cast<int>(fsim::ms::AmtiMode::SingleTargetTrack)) return "";
    return fsim::ms::amtiModeName(static_cast<fsim::ms::AmtiMode>(mode));
}

FSIM_API const char* fsim_amti_task_name(int task) {
    if (task < 0 || task > static_cast<int>(fsim::ms::AmtiTask::Track)) return "";
    return fsim::ms::amtiTaskName(static_cast<fsim::ms::AmtiTask>(task));
}

// --- Radar cross section (ABI 1.51; ADR-30 MS-3) ---------------------------------------

FSIM_API void fsim_rcs_query_init(fsim_rcs_query* query) {
    if (!query) return;
    *query = fsim_rcs_query{}, query->struct_size = sizeof *query;
    query->frequency_hz = 9.5e9, query->transmit_polarization_rad = 0.0, query->receive_polarization_rad = std::nan("");
}
FSIM_API void fsim_radar_cross_section_init(fsim_radar_cross_section* out) {
    if (!out) return;
    *out = fsim_radar_cross_section{}, out->struct_size = sizeof *out, out->sigma_m2 = out->fluctuation = std::nan("");
}

FSIM_API int fsim_world_radar_cross_section(const fsim_world* world, uint32_t observer, uint32_t target, const fsim_rcs_query* query,
                                            fsim_radar_cross_section* out) {
    FSIM_NOT_AGENT(world, FSIM_NOT_ALLOWED);
    if (!world || !out) return fail(FSIM_INVALID_ARGUMENT, "fsim_world_radar_cross_section: bad arguments");
    fsim::ms::RcsQuery q;
    if (query) {
        if (query->struct_size < sizeof(fsim_rcs_query)) return fail(FSIM_INVALID_ARGUMENT, "fsim_world_radar_cross_section: query too small");
        q.frequencyHz = query->frequency_hz, q.transmitPolarizationRad = query->transmit_polarization_rad, q.receivePolarizationRad = query->receive_polarization_rad;
    }
    if (!(q.frequencyHz > 0.0)) return fail(FSIM_INVALID_ARGUMENT, "fsim_world_radar_cross_section: frequency_hz must be above 0");
    const auto r = world->world.radarCrossSection(observer, target, q);
    if (!r) return fail(FSIM_INVALID_ARGUMENT, "fsim_world_radar_cross_section: unknown vehicle (or the two in one place)");
    fsim_radar_cross_section c;
    fsim_radar_cross_section_init(&c);
    c.modelled = r->modelled ? 1 : 0, c.sigma_m2 = r->sigmaM2, c.fluctuation = r->fluctuation;
    c.aspect_azimuth_rad = r->aspectAzimuthRad, c.aspect_elevation_rad = r->aspectElevationRad;
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

// --- Stores and weapon employment (ABI 1.56; ADR-30 MS-7a) ------------------------

namespace {

std::vector<std::uint16_t> storeList(const uint32_t* stores, uint32_t count, bool& ok) {
    std::vector<std::uint16_t> out;
    ok = true;
    for (uint32_t i = 0; stores && i < count; ++i) {
        if (stores[i] > 0xFFFFu) ok = false;
        out.push_back(static_cast<std::uint16_t>(stores[i]));
    }
    return out;
}

} // namespace

FSIM_API void fsim_store_info_init(fsim_store_info* info) {
    if (info) *info = fsim_store_info{}, info->struct_size = sizeof *info;
}
FSIM_API void fsim_strike_command_init(fsim_strike_command* command) {
    if (!command) return;
    const fsim::ms::StrikeCommand d;
    *command = fsim_strike_command{}, command->struct_size = sizeof *command;
    command->quantity = d.quantity, command->ripple_s = d.rippleS;
}
FSIM_API void fsim_jettison_command_init(fsim_jettison_command* command) {
    if (command) *command = fsim_jettison_command{}, command->struct_size = sizeof *command;
}
FSIM_API void fsim_strike_status_init(fsim_strike_status* status) {
    if (status) *status = fsim_strike_status{}, status->struct_size = sizeof *status;
}

FSIM_API uint32_t fsim_vehicle_store_count(fsim_world* world, uint32_t id) {
    FSIM_AGENT_VEHICLE(world, id, 0);
    const auto* h = msHost(world, id);
    return h ? static_cast<uint32_t>(h->stores().size()) : 0u;
}

FSIM_API int fsim_vehicle_store(const fsim_world* world, uint32_t id, uint32_t index, fsim_store_info* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    const auto* h = msHost(world, id);
    if (!h || !out || index >= h->stores().size()) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_store: no such store");
    const fsim::ms::StoreInfo& s = h->stores()[index];
    fsim_store_info c;
    fsim_store_info_init(&c);
    c.index = s.index, c.payload = s.payload, c.station = s.station;
    c.station_name = s.stationName, c.store = s.store, c.mnemonic = s.mnemonic, c.store_class = s.storeClass, c.carriage = s.carriage;
    c.powerable = s.powerable ? 1 : 0, c.jettisonable = s.jettisonable ? 1 : 0, c.flyable = s.flyable ? 1 : 0;
    c.status = static_cast<int32_t>(s.status), c.mass_kg = s.massKg, c.weapon = s.weapon;
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

FSIM_API int fsim_vehicle_load_store(fsim_world* world, uint32_t id, uint32_t payload, int32_t station, const char* store, int32_t count,
                                     int32_t* reason) {
    FSIM_NOT_AGENT(world, FSIM_NOT_ALLOWED);
    if (!world || payload > 0xFFFFu) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_load_store: bad arguments");
    return guard("fsim_vehicle_load_store", [&]() -> int {
        const auto r = world->world.loadStore(id, static_cast<std::uint16_t>(payload), station, store ? store : "", count);
        if (reason) *reason = static_cast<int32_t>(r);
        return FSIM_OK;
    });
}

FSIM_API int fsim_vehicle_load_store_mass(fsim_world* world, uint32_t id, uint32_t payload, int32_t station, const char* store, int32_t count,
                                          double mass_kg, int32_t* reason) {
    FSIM_NOT_AGENT(world, FSIM_NOT_ALLOWED);
    if (!world || payload > 0xFFFFu) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_load_store_mass: bad arguments");
    return guard("fsim_vehicle_load_store_mass", [&]() -> int {
        const auto r = world->world.loadStore(id, static_cast<std::uint16_t>(payload), station, store ? store : "", count, mass_kg);
        if (reason) *reason = static_cast<int32_t>(r);
        return FSIM_OK;
    });
}

FSIM_API int fsim_vehicle_load_loadout(fsim_world* world, uint32_t id, const char* loadout, int32_t* reason) {
    FSIM_NOT_AGENT(world, FSIM_NOT_ALLOWED);
    if (!world || !loadout) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_load_loadout: bad arguments");
    return guard("fsim_vehicle_load_loadout", [&]() -> int {
        const auto r = world->world.loadLoadout(id, loadout);
        if (reason) *reason = static_cast<int32_t>(r);
        return FSIM_OK;
    });
}

FSIM_API int fsim_vehicle_strike(fsim_world* world, uint32_t id, const fsim_strike_command* command, const fsim_ms_options* options,
                                 fsim_ms_result* result) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    FSIM_AGENT_AS(world, options, FSIM_NOT_ALLOWED);
    if (!world || !command || command->struct_size < sizeof(fsim_strike_command) || command->payload > 0xFFFFu)
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_strike: bad arguments");
    return guard("fsim_vehicle_strike", [&]() -> int {
        fsim::ms::StrikeCommand c;
        c.payload = static_cast<std::uint16_t>(command->payload);
        c.store = command->store ? command->store : "";
        c.quantity = command->quantity;
        bool ok = true;
        c.stores = storeList(command->stores, command->store_count, ok);
        if (!ok) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_strike: a store index out of range");
        c.target = command->target;
        c.consent = command->consent != 0;
        c.rippleS = command->ripple_s;
        return msResult(world->world.submit(id, c, msOptions(world, options)), result);
    });
}

FSIM_API int fsim_vehicle_jettison(fsim_world* world, uint32_t id, const fsim_jettison_command* command, const fsim_ms_options* options,
                                   fsim_ms_result* result) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    FSIM_AGENT_AS(world, options, FSIM_NOT_ALLOWED);
    if (!world || !command || command->struct_size < sizeof(fsim_jettison_command) || command->payload > 0xFFFFu)
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_jettison: bad arguments");
    return guard("fsim_vehicle_jettison", [&]() -> int {
        fsim::ms::JettisonCommand c;
        c.payload = static_cast<std::uint16_t>(command->payload);
        bool ok = true;
        c.stores = storeList(command->stores, command->store_count, ok);
        if (!ok) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_jettison: a store index out of range");
        c.emergency = command->emergency != 0;
        return msResult(world->world.submit(id, c, msOptions(world, options)), result);
    });
}

FSIM_API int fsim_strike_consent(fsim_world* world, uint64_t activity, int32_t granted, int32_t* reason) {
    FSIM_NOT_AGENT(world, FSIM_NOT_ALLOWED);
    if (!world) return fail(FSIM_INVALID_ARGUMENT, "fsim_strike_consent: bad arguments");
    return guard("fsim_strike_consent", [&]() -> int {
        const auto r = world->world.strikeConsent(activity, granted != 0);
        if (reason) *reason = static_cast<int32_t>(r);
        return FSIM_OK;
    });
}

FSIM_API int fsim_strike_status_get(const fsim_world* world, uint64_t activity, fsim_strike_status* out, uint32_t* stores, uint32_t max_stores,
                                    uint32_t* weapons, uint32_t max_weapons) {
    FSIM_AGENT_ACTIVITY(world, activity, FSIM_NOT_ALLOWED);
    const auto s = world ? world->world.strikeStatus(activity) : std::nullopt;
    if (!s || !out) return fail(FSIM_INVALID_ARGUMENT, "fsim_strike_status_get: not a strike or jettison");
    fsim_strike_status c;
    fsim_strike_status_init(&c);
    c.phase = static_cast<int32_t>(s->phase), c.jettison = s->jettison ? 1 : 0, c.target = s->target;
    if (world->agent) {
        const auto* designation = world->world.designation(c.target);
        if (!designation || designation->owner != world->agent->vehicle) c.target = 0;
    }
    c.store_count = static_cast<uint32_t>(s->stores.size()), c.weapon_count = static_cast<uint32_t>(s->weapons.size());
    for (uint32_t i = 0; stores && i < max_stores && i < s->stores.size(); ++i) stores[i] = s->stores[i];
    for (uint32_t i = 0; weapons && i < max_weapons && i < s->weapons.size(); ++i) weapons[i] = s->weapons[i];
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

FSIM_API int fsim_agent_strike_report_get(const fsim_world* world, uint32_t entity, uint32_t index, uint64_t* activity,
                                          fsim_strike_status* out, uint32_t* stores, uint32_t max_stores,
                                          uint32_t* weapons, uint32_t max_weapons) {
    FSIM_AGENT_VEHICLE(world, entity, FSIM_NOT_ALLOWED);
    if (!world || !activity || !out || out->struct_size < sizeof(uint32_t))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_agent_strike_report_get: bad arguments");
    return guard("fsim_agent_strike_report_get", [&]() -> int {
        const fsim::session::AgentIdentity identity = world->agent ? *world->agent : fsim::session::AgentIdentity{entity, 0, {}};
        const auto reports = fsim::session::equipmentStrikes(world->world, identity);
        if (index >= reports.size()) return fail(FSIM_INVALID_ARGUMENT, "fsim_agent_strike_report_get: no such report");
        const auto& status = reports[index];
        fsim_strike_status converted;
        fsim_strike_status_init(&converted);
        converted.phase = static_cast<int32_t>(status.phase);
        converted.jettison = status.jettison ? 1 : 0;
        converted.target = status.target;
        converted.store_count = static_cast<uint32_t>(status.stores.size());
        converted.weapon_count = static_cast<uint32_t>(status.weapons.size());
        for (uint32_t i = 0; stores && i < max_stores && i < status.stores.size(); ++i) stores[i] = status.stores[i];
        for (uint32_t i = 0; weapons && i < max_weapons && i < status.weapons.size(); ++i) weapons[i] = status.weapons[i];
        *activity = status.activity;
        return copyOut(converted, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
    });
}

FSIM_API int fsim_agent_consent_report_get(const fsim_world* world, uint32_t entity, uint32_t index, fsim_consent_request* out) {
    FSIM_AGENT_VEHICLE(world, entity, FSIM_NOT_ALLOWED);
    FSIM_MA_INGRESS(world, FSIM_NOT_ALLOWED);
    if (!world || !out || out->struct_size < sizeof(uint32_t))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_agent_consent_report_get: bad arguments");
    return guard("fsim_agent_consent_report_get", [&]() -> int {
        const fsim::session::AgentIdentity identity = world->agent ? *world->agent : fsim::session::AgentIdentity{entity, 0, {}};
        const auto reports = fsim::session::equipmentConsents(world->world, identity);
        if (index >= reports.size()) return fail(FSIM_INVALID_ARGUMENT, "fsim_agent_consent_report_get: no such report");
        fsim_consent_request converted;
        fsim_consent_request_init(&converted);
        if (fsim_c2_consent_get(world, entity, index, &converted) != FSIM_OK) return FSIM_INVALID_ARGUMENT;
        return copyOut(converted, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
    });
}

FSIM_API double fsim_vehicle_mass_kg(const fsim_world* world, uint32_t id) {
    FSIM_AGENT_VEHICLE(world, id, std::numeric_limits<double>::quiet_NaN());
    return world ? world->world.massKg(id) : std::nan("");
}

FSIM_API const char* fsim_store_status_name(int status) {
    return status < 0 || status > static_cast<int>(fsim::ms::StoreStatus::Lost) ? "" : fsim::ms::storeStatusName(static_cast<fsim::ms::StoreStatus>(status));
}
FSIM_API const char* fsim_strike_phase_name(int phase) {
    return phase < 0 || phase > static_cast<int>(fsim::ms::StrikePhase::Done) ? "" : fsim::ms::strikePhaseName(static_cast<fsim::ms::StrikePhase>(phase));
}

// --- Legal reports with their provenance (ABI 1.73; docs/sdk/mission-training.md, section 10) -------------------------

FSIM_API void fsim_report_meta_init(fsim_report_meta* meta) {
    if (!meta) return;
    *meta = fsim_report_meta{};
    meta->struct_size = sizeof *meta;
    meta->validity = FSIM_REPORT_UNKNOWN, meta->payload = 0xFFFFu;
    meta->sample_time_s = meta->receive_time_s = meta->age_s = std::numeric_limits<double>::quiet_NaN();
}

FSIM_API int fsim_agent_report(const fsim_world* world, uint32_t entity, int kind, double stale_after_s, int32_t* availability,
                               fsim_report_meta* metas, uint32_t max, uint32_t* count) {
    FSIM_AGENT_VEHICLE(world, entity, FSIM_NOT_ALLOWED);
    if (!world || !count || kind < 0 || kind >= static_cast<int>(fsim::session::MaReportKind::Count) ||
        (max && (!metas || metas[0].struct_size < sizeof(uint32_t))))
        return FSIM_INVALID_ARGUMENT;
    return guard("fsim_agent_report", [&]() -> int {
        fsim::ma::ReportOptions options;
        options.staleAfterS = stale_after_s;
        // (an agent's handle: its own identity; the range's: the entity it names, as any agent of it would read)
        const fsim::session::AgentIdentity who = world->agent ? *world->agent : fsim::session::AgentIdentity{entity, 0, {}};
        const fsim::session::MaReportMetas found =
            fsim::session::reportMetas(world->world, who, static_cast<fsim::session::MaReportKind>(kind), options);
        const uint32_t stride = max ? metas[0].struct_size : 0;
        for (std::size_t i = 0; i < found.metas.size() && i < max; ++i) {
            const fsim::ma::ReportMeta& m = found.metas[i];
            fsim_report_meta c;
            fsim_report_meta_init(&c);
            c.source = static_cast<int32_t>(m.source), c.validity = static_cast<int32_t>(m.validity);
            c.system = m.system, c.net = m.net, c.payload = m.payload;
            c.sample_time_s = m.sampleTimeS, c.receive_time_s = m.receiveTimeS, c.age_s = m.ageS;
            auto* slot = reinterpret_cast<fsim_report_meta*>(reinterpret_cast<char*>(metas) + i * stride);
            slot->struct_size = stride;
            copyOut(c, slot);
        }
        *count = static_cast<uint32_t>(found.metas.size());
        if (availability) *availability = static_cast<int32_t>(found.availability);
        return FSIM_OK;
    });
}

FSIM_API const char* fsim_report_availability_name(int availability) {
    return availability >= 0 && availability <= FSIM_REPORT_NOT_OWNER ? fsim::ma::availabilityName(static_cast<fsim::ma::Availability>(availability)) : "";
}
FSIM_API const char* fsim_report_validity_name(int validity) {
    return validity >= 0 && validity <= FSIM_REPORT_UNKNOWN ? fsim::ma::validityName(static_cast<fsim::ma::Validity>(validity)) : "";
}
FSIM_API const char* fsim_report_source_name(int source) {
    return source >= 0 && source <= FSIM_REPORT_LINK ? fsim::ma::sourceName(static_cast<fsim::ma::Source>(source)) : "";
}
