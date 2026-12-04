// C ABI route plans, airfields, navigation/performance reports, frames, op-geometry & support adapters.

#include "fsim/fsim_c.h"
#include "fsim/Magnetic.h"
#include "simulation/flight_control/Catalog.h"
#include "foundation/core/Log.h"
#include "CAbiSupport.h"
#include "ControlCAbiInternal.h"
#include "Handles.h"
#include "LastError.h"
#include "simulation/runtime/world/World.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>
#include <optional>
#include <string>
#include <vector>

using namespace fsim::sdk::control_c;

extern "C" {

// --- Route plans (ABI 1.36; docs/architecture/modules/simulation/flight-autonomy.md, 4.39) ---

FSIM_API void fsim_point_metadata_init(fsim_point_metadata* metadata) {
    if (!metadata) return;
    std::memset(metadata, 0, sizeof *metadata);
    metadata->struct_size = sizeof *metadata;
}

FSIM_API void fsim_path_metadata_init(fsim_path_metadata* metadata) {
    if (!metadata) return;
    std::memset(metadata, 0, sizeof *metadata);
    metadata->struct_size = sizeof *metadata;
    fsim_route_state_init(&metadata->initial);
    metadata->endurance_s = metadata->fuel_kg = metadata->gross_weight_kg = std::numeric_limits<double>::quiet_NaN();
}

FSIM_API void fsim_route_plan_init(fsim_route_plan* plan) {
    if (!plan) return;
    std::memset(plan, 0, sizeof *plan);
    plan->struct_size = sizeof *plan;
    plan->route.struct_size = sizeof plan->route;
    plan->route.kind = FSIM_BATCH_ROUTE, plan->route.code = FSIM_MODE_ROUTE;
}

FSIM_API void fsim_intercept_status_init(fsim_intercept_status* status) {
    if (!status) return;
    std::memset(status, 0, sizeof *status);
    status->struct_size = sizeof *status;
    const double none = std::numeric_limits<double>::quiet_NaN();
    status->joined = status->laid = -1;
    status->join_latitude_rad = status->join_longitude_rad = none;
    for (fsim_segment_status* g : {&status->previous, &status->current, &status->next}) {
        g->point = -1;
        g->capture_time_s = g->capture_distance_m = g->loiter_end_s = g->heading_rad = g->along_ms = g->across_ms = none;
    }
}

FSIM_API int fsim_activity_intercept_status(fsim_world* world, fsim_activity_id activity, fsim_intercept_status* out) {
    FSIM_AGENT_ACTIVITY(world, activity, FSIM_NOT_ALLOWED);
    if (!world || !out) return FSIM_INVALID_ARGUMENT;
    fsim::control::InterceptStatus s;
    if (!world->world.interceptStatus(activity, s))
        return absent(FSIM_INVALID_ARGUMENT, "fsim_activity_intercept_status: no route intercept " + std::to_string(activity));
    fsim_intercept_status c;
    fsim_intercept_status_init(&c);
    c.execution = static_cast<int32_t>(s.execution), c.plan_id = s.plan, c.joined = s.joined, c.laid = s.laid;
    c.join_latitude_rad = s.joinLatitudeRad, c.join_longitude_rad = s.joinLongitudeRad;
    c.has_previous = s.hasPrevious ? 1 : 0, c.has_current = s.hasCurrent ? 1 : 0, c.has_next = s.hasNext ? 1 : 0;
    auto segment = [](const fsim::control::SegmentStatus& g, fsim_segment_status& o) {
        o.path_id = g.path, o.point_id = g.pointId, o.point = g.point, o.loiter = g.loiter ? 1 : 0, o.orbits = g.orbits;
        o.capture_time_s = g.captureTimeS, o.capture_distance_m = g.captureDistanceM, o.loiter_end_s = g.loiterEndS;
        o.heading_rad = g.headingRad, o.along_ms = g.alongMs, o.across_ms = g.acrossMs;
    };
    if (s.hasPrevious) segment(s.previous, c.previous);
    if (s.hasCurrent) segment(s.current, c.current);
    if (s.hasNext) segment(s.next, c.next);
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

FSIM_API void fsim_plan_status_init(fsim_plan_status* status) {
    if (!status) return;
    std::memset(status, 0, sizeof *status);
    status->struct_size = sizeof *status;
    status->percent = status->start_time = status->end_time = std::numeric_limits<double>::quiet_NaN();
}

FSIM_API void fsim_plan_command_result_init(fsim_plan_command_result* result) {
    if (!result) return;
    std::memset(result, 0, sizeof *result);
    result->struct_size = sizeof *result;
}

FSIM_API const char* fsim_plan_command_name(int command) {
    return command >= 0 && command < static_cast<int>(fsim::control::PlanCommand::Count)
               ? fsim::control::planCommandName(static_cast<fsim::control::PlanCommand>(command))
               : "?";
}

FSIM_API const char* fsim_plan_state_name(int state) {
    return state >= 0 && state < static_cast<int>(fsim::control::PlanState::Count) ? fsim::control::planStateName(static_cast<fsim::control::PlanState>(state))
                                                                                    : "?";
}

FSIM_API const char* fsim_plan_execution_name(int execution) {
    return execution >= 0 && execution < static_cast<int>(fsim::control::PlanExecution::Count)
               ? fsim::control::planExecutionName(static_cast<fsim::control::PlanExecution>(execution))
               : "?";
}

FSIM_API const char* fsim_point_source_name(int source) {
    return source >= 0 && source < static_cast<int>(fsim::control::PointSource::Count)
               ? fsim::control::pointSourceName(static_cast<fsim::control::PointSource>(source))
               : "?";
}

namespace {

std::string text(const char* s) { return s ? std::string(s) : std::string(); }

/// A plan's points' metadata as the caller's header laid it out (`[0].struct_size` apart); false if it cannot be read.
bool toPointMetadata(const fsim_point_metadata* m, uint32_t count, std::vector<fsim::control::PointMetadata>& out) {
    using fsim::control::PointSource;
    out.clear();
    if (count == 0) return true;
    if (!m || m[0].struct_size < sizeof(fsim_point_metadata)) return false; // (its first layout)
    const uint32_t stride = m[0].struct_size;
    const auto* bytes = reinterpret_cast<const unsigned char*>(m);
    out.resize(count);
    for (uint32_t i = 0; i < count; ++i) {
        fsim_point_metadata c;
        std::memcpy(&c, bytes + static_cast<std::size_t>(i) * stride, sizeof c);
        fsim::control::PointMetadata& p = out[i];
        p.point = c.point;
        p.source = c.source >= 0 && c.source < static_cast<int32_t>(PointSource::Count) ? static_cast<PointSource>(c.source) : PointSource::Count;
        p.locked = c.locked != 0, p.modified = c.modified != 0;
        p.remarksName = text(c.remarks_name), p.remarks = text(c.remarks), p.fixKey = text(c.fix_key), p.fixSystem = text(c.fix_system);
    }
    return true;
}

/// A plan's paths' metadata likewise.
bool toPathMetadata(const fsim_path_metadata* m, uint32_t count, std::vector<fsim::control::PathMetadata>& out) {
    using fsim::control::RouteState;
    out.clear();
    if (count == 0) return true;
    constexpr std::size_t kFirst = offsetof(fsim_path_metadata, airfield); // (ABI 1.36's layout; 1.37 adds its airfield and runway)
    if (!m || m[0].struct_size < kFirst) return false;
    const uint32_t stride = m[0].struct_size;
    const auto* bytes = reinterpret_cast<const unsigned char*>(m);
    out.resize(count);
    for (uint32_t i = 0; i < count; ++i) {
        fsim_path_metadata c;
        fsim_path_metadata_init(&c);
        std::memcpy(&c, bytes + static_cast<std::size_t>(i) * stride, std::min<std::size_t>(stride, sizeof c));
        fsim::control::PathMetadata& p = out[i];
        p.path = c.path;
        p.initial.point = c.initial.point;
        double* f[RouteState::kFields];
        p.initial.fields(f);
        for (std::size_t k = 0; k < RouteState::kFields; ++k) *f[k] = c.initial.fields[k];
        p.enduranceS = c.endurance_s, p.fuelKg = c.fuel_kg, p.grossWeightKg = c.gross_weight_kg, p.transitionPlan = c.transition_plan;
        if (stride >= sizeof c) p.airfield = c.airfield, p.runway = c.runway;
    }
    return true;
}

int planStatusOut(const fsim::control::PlanStatus& s, fsim_plan_status* out) {
    fsim_plan_status c;
    fsim_plan_status_init(&c);
    c.state = static_cast<int32_t>(s.state), c.plan_id = s.id, c.version = s.version, c.revision = s.revision;
    c.execution = static_cast<int32_t>(s.execution), c.reason = static_cast<int32_t>(s.reason), c.for_planning_use_only = s.forPlanningUseOnly ? 1 : 0;
    c.fa_owned = s.faOwned ? 1 : 0;
    c.activity = s.activity, c.percent = s.percent, c.start_time = s.startTime, c.end_time = s.endTime, c.command_id = s.commandId;
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

/// Its answer into the caller's struct: a validation's or a NEW's kept as the world's last (fsim_last_command_detail).
int planResultOut(fsim_world* world, uint32_t id, const fsim::control::PlanCommandResult& r, fsim_plan_command_result* out) {
    using fsim::control::PlanCommand;
    fsim_plan_command_result c;
    fsim_plan_command_result_init(&c);
    c.completed = r.completed ? 1 : 0, c.plan_id = r.plan, c.command = static_cast<int32_t>(r.command);
    c.state = static_cast<int32_t>(r.state), c.reason = static_cast<int32_t>(r.reason);
    const bool checked = r.command == PlanCommand::PrepareForActivation || r.command == PlanCommand::Activate;
    toC(checked ? world : nullptr, id, r.check, &c.check);
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

} // namespace

namespace {

/// A plan as the caller laid it out: "" read, else what could not be read.
const char* planFromC(fsim_world* world, const fsim_route_plan& plan, fsim::control::RoutePlan& p) {
    using namespace fsim::control;
    BatchCommand item;
    std::vector<BezierSegment> curve;
    std::vector<NurbsSegment> nurbs;
    PatternShape shape;
    CurveShape curveShape;
    OpZone zone; // (a route's: none)
    OpLine line;
    OpVolume volume;
    MarshallCommand marshall;
    InterceptCommand intercept;
    const Command* c = nullptr;
    if (plan.route.kind != FSIM_BATCH_ROUTE ||
        !fromBatch(world, plan.route, item, p.waypoints, curve, nurbs, shape, curveShape, p.loiters, p.states, p.paths, p.branches, p.terminators, zone,
                   line, volume, marshall, intercept) ||
        !(c = std::get_if<Command>(&item.command)) || !std::holds_alternative<RouteCommand>(*c))
        return "its route cannot be read";
    if (!toPointMetadata(plan.points, plan.point_count, p.pointMetadata) || !toPathMetadata(plan.paths, plan.path_count, p.pathMetadata))
        return "its metadata cannot be read";
    p.id = plan.plan_id, p.version = plan.version, p.forPlanningUseOnly = plan.for_planning_use_only != 0;
    p.route = std::get<RouteCommand>(*c), p.detailed = plan.detailed != 0;
    p.remarksName = text(plan.remarks_name), p.remarks = text(plan.remarks);
    return "";
}

} // namespace

FSIM_API int fsim_vehicle_publish_plan(fsim_world* world, uint32_t id, const fsim_route_plan* plan, int32_t* reason) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !plan || !reason || plan->struct_size < sizeof(fsim_route_plan)) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_publish_plan: bad arguments");
    return guard("fsim_vehicle_publish_plan", [&]() -> int {
        fsim::control::RoutePlan p;
        if (const char* why = planFromC(world, *plan, p); *why) return fail(FSIM_INVALID_ARGUMENT, std::string("fsim_vehicle_publish_plan: ") + why);
        *reason = static_cast<int32_t>(world->world.publishPlan(id, p));
        return FSIM_OK;
    });
}

FSIM_API int fsim_vehicle_load_plan(fsim_world* world, uint32_t id, const fsim_route_plan* plan, int32_t* reason) {
    FSIM_NOT_AGENT(world, FSIM_NOT_ALLOWED);
    if (!world || !plan || !reason || plan->struct_size < sizeof(fsim_route_plan)) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_load_plan: bad arguments");
    return guard("fsim_vehicle_load_plan", [&]() -> int {
        fsim::control::RoutePlan p;
        if (const char* why = planFromC(world, *plan, p); *why) return fail(FSIM_INVALID_ARGUMENT, std::string("fsim_vehicle_load_plan: ") + why);
        *reason = static_cast<int32_t>(world->world.loadPlan(id, p));
        return FSIM_OK;
    });
}

FSIM_API void fsim_plan_validation_init(fsim_plan_validation* validation) {
    if (!validation) return;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    std::memset(validation, 0, sizeof *validation);
    validation->struct_size = sizeof *validation;
    validation->wind_north_ms = validation->wind_east_ms = validation->gust_ms = nan;
    validation->origin_latitude_rad = validation->origin_longitude_rad = validation->origin_altitude_m = nan;
}

FSIM_API void fsim_plan_validation_result_init(fsim_plan_validation_result* result) {
    if (!result) return;
    std::memset(result, 0, sizeof *result);
    result->struct_size = sizeof *result;
}

namespace {

/// A validation's inputs as the caller laid them out; NULL: as the vehicle is now. False if they cannot be read.
bool validationFromC(const fsim_plan_validation* c, fsim::control::PlanValidation& v) {
    if (!c) return true;
    if (c->struct_size < sizeof(fsim_plan_validation)) return false;
    v.parts = c->parts, v.windNorthMs = c->wind_north_ms, v.windEastMs = c->wind_east_ms, v.gustMs = c->gust_ms;
    v.originLatitudeRad = c->origin_latitude_rad, v.originLongitudeRad = c->origin_longitude_rad, v.originAltitudeM = c->origin_altitude_m;
    v.modifyToValidate = c->modify_to_validate != 0;
    return true;
}

/// Its answer into the caller's struct, the check kept as the world's last (fsim_last_command_detail).
int validationOut(fsim_world* world, uint32_t id, const fsim::control::PlanValidationResult& r, fsim_plan_validation_result* out) {
    fsim_plan_validation_result c;
    fsim_plan_validation_result_init(&c);
    c.valid = r.valid ? 1 : 0;
    toC(world, id, r.check, &c.check);
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

} // namespace

FSIM_API int fsim_vehicle_validate_plan(fsim_world* world, uint32_t id, const fsim_route_plan* plan, const fsim_plan_validation* validation,
                                        fsim_plan_validation_result* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !plan || !out || plan->struct_size < sizeof(fsim_route_plan)) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_validate_plan: bad arguments");
    return guard("fsim_vehicle_validate_plan", [&]() -> int {
        fsim::control::RoutePlan p;
        fsim::control::PlanValidation v;
        if (const char* why = planFromC(world, *plan, p); *why) return fail(FSIM_INVALID_ARGUMENT, std::string("fsim_vehicle_validate_plan: ") + why);
        if (!validationFromC(validation, v)) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_validate_plan: its validation cannot be read");
        return validationOut(world, id, world->world.validatePlan(id, p, v), out);
    });
}

FSIM_API int fsim_vehicle_validate_stored_plan(fsim_world* world, uint32_t id, uint64_t plan_id, const fsim_plan_validation* validation,
                                               fsim_plan_validation_result* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !out) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_validate_stored_plan: bad arguments");
    return guard("fsim_vehicle_validate_stored_plan", [&]() -> int {
        fsim::control::PlanValidation v;
        if (!validationFromC(validation, v)) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_validate_stored_plan: its validation cannot be read");
        return validationOut(world, id, world->world.validatePlan(id, fsim::control::PlanId{plan_id}, v), out);
    });
}

FSIM_API void fsim_runway_init(fsim_runway* runway) {
    if (!runway) return;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    std::memset(runway, 0, sizeof *runway);
    runway->struct_size = sizeof *runway;
    runway->direction_rad = runway->available_length_m = nan;
    for (fsim_runway_coordinates* c : {&runway->takeoff, &runway->landing})
        for (fsim_runway_point* q : {&c->start, &c->threshold, &c->limit})
            q->latitude_rad = q->longitude_rad = q->altitude_m = q->altitude_reference = nan;
}

FSIM_API void fsim_airfield_init(fsim_airfield* airfield) {
    if (!airfield) return;
    std::memset(airfield, 0, sizeof *airfield);
    airfield->struct_size = sizeof *airfield;
    airfield->qnh_pa = std::numeric_limits<double>::quiet_NaN();
}

namespace {

fsim::control::RunwayPoint runwayPointFromC(const fsim_runway_point& q) {
    fsim::control::RunwayPoint p;
    p.latitudeRad = q.latitude_rad, p.longitudeRad = q.longitude_rad, p.altitudeM = q.altitude_m, p.altitudeReference = q.altitude_reference;
    return p;
}

fsim_runway_point runwayPointToC(const fsim::control::RunwayPoint& p) {
    return fsim_runway_point{p.latitudeRad, p.longitudeRad, p.altitudeM, p.altitudeReference};
}

/// An airfield read back into the world's readback (its runways and ICAO code the caller's to read until the next).
int airfieldOut(fsim_world* world, fsim::control::Airfield&& a, fsim_airfield* out) {
    auto& r = world->airfieldReadback;
    r.airfield = std::move(a);
    r.runways.resize(r.airfield.runways.size());
    for (std::size_t i = 0; i < r.runways.size(); ++i) {
        const fsim::control::Runway& x = r.airfield.runways[i];
        fsim_runway& c = r.runways[i];
        fsim_runway_init(&c);
        c.runway_id = x.id, c.direction_rad = x.directionRad, c.available_length_m = x.availableLengthM;
        c.takeoff = fsim_runway_coordinates{runwayPointToC(x.takeoff.start), runwayPointToC(x.takeoff.threshold), runwayPointToC(x.takeoff.limit)};
        c.landing = fsim_runway_coordinates{runwayPointToC(x.landing.start), runwayPointToC(x.landing.threshold), runwayPointToC(x.landing.limit)};
    }
    fsim_airfield c;
    fsim_airfield_init(&c);
    c.airfield_id = r.airfield.id, c.icao = r.airfield.icao.c_str(), c.qnh_pa = r.airfield.qnhPa, c.revision = r.airfield.revision;
    c.runway_count = static_cast<uint32_t>(r.runways.size()), c.runways = r.runways.empty() ? nullptr : r.runways.data();
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

} // namespace

FSIM_API int fsim_vehicle_load_airfield(fsim_world* world, uint32_t id, const fsim_airfield* airfield, int32_t* reason) {
    FSIM_NOT_AGENT(world, FSIM_NOT_ALLOWED);
    if (!world || !airfield || !reason || airfield->struct_size < sizeof(fsim_airfield) ||
        (airfield->runway_count && (!airfield->runways || airfield->runways[0].struct_size < sizeof(fsim_runway))))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_load_airfield: bad arguments");
    return guard("fsim_vehicle_load_airfield", [&]() -> int {
        fsim::control::Airfield a;
        a.id = airfield->airfield_id, a.icao = text(airfield->icao), a.qnhPa = airfield->qnh_pa;
        const uint32_t stride = airfield->runway_count ? airfield->runways[0].struct_size : 0;
        const auto* bytes = reinterpret_cast<const unsigned char*>(airfield->runways);
        for (uint32_t i = 0; i < airfield->runway_count; ++i) {
            fsim_runway c;
            std::memcpy(&c, bytes + static_cast<std::size_t>(i) * stride, sizeof c);
            fsim::control::Runway& r = a.runways.emplace_back();
            r.id = c.runway_id, r.directionRad = c.direction_rad, r.availableLengthM = c.available_length_m;
            r.takeoff = {runwayPointFromC(c.takeoff.start), runwayPointFromC(c.takeoff.threshold), runwayPointFromC(c.takeoff.limit)};
            r.landing = {runwayPointFromC(c.landing.start), runwayPointFromC(c.landing.threshold), runwayPointFromC(c.landing.limit)};
        }
        *reason = static_cast<int32_t>(world->world.loadAirfield(id, a));
        return FSIM_OK;
    });
}

FSIM_API uint32_t fsim_vehicle_airfield_count(fsim_world* world, uint32_t id) {
    FSIM_AGENT_VEHICLE(world, id, 0);
    return world ? static_cast<uint32_t>(world->world.airfields(id).size()) : 0;
}

FSIM_API int fsim_vehicle_get_airfield_at(fsim_world* world, uint32_t id, uint32_t index, fsim_airfield* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !out || out->struct_size < sizeof(uint32_t)) return FSIM_INVALID_ARGUMENT;
    return guard("fsim_vehicle_get_airfield_at", [&]() -> int {
        auto all = world->world.airfields(id);
        if (index >= all.size()) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_get_airfield_at: no airfield " + std::to_string(index));
        return airfieldOut(world, std::move(all[index]), out);
    });
}

FSIM_API int fsim_vehicle_get_airfield(fsim_world* world, uint32_t id, uint64_t airfield_id, fsim_airfield* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !out || out->struct_size < sizeof(uint32_t)) return FSIM_INVALID_ARGUMENT;
    return guard("fsim_vehicle_get_airfield", [&]() -> int {
        auto a = world->world.airfield(id, airfield_id);
        if (!a) return absent(FSIM_INVALID_ARGUMENT, "fsim_vehicle_get_airfield: no airfield " + std::to_string(airfield_id));
        return airfieldOut(world, std::move(*a), out);
    });
}

FSIM_API int fsim_vehicle_plan_command(fsim_world* world, uint32_t id, uint64_t plan_id, int32_t command, const fsim_command_options* options,
                                       fsim_plan_command_result* result) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    FSIM_AGENT_AS(world, options, FSIM_NOT_ALLOWED);
    if (!world || !result || command < 0 || command >= static_cast<int32_t>(fsim::control::PlanCommand::Count))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_plan_command: bad arguments");
    return guard("fsim_vehicle_plan_command", [&]() -> int {
        return planResultOut(world, id, world->world.planCommand(id, plan_id, static_cast<fsim::control::PlanCommand>(command), optionsFor(world, options)), result);
    });
}

FSIM_API int fsim_vehicle_abort_plan(fsim_world* world, uint32_t id, uint64_t plan_id, int32_t reason, fsim_plan_command_result* result) {
    FSIM_NOT_AGENT(world, FSIM_NOT_ALLOWED);
    if (!world || !result || reason < 0 || reason >= static_cast<int32_t>(fsim::control::Reason::Count))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_abort_plan: bad arguments");
    return guard("fsim_vehicle_abort_plan", [&]() -> int {
        const auto why = reason ? static_cast<fsim::control::Reason>(reason) : fsim::control::Reason::Restricted;
        return planResultOut(world, id, world->world.abortPlan(id, plan_id, why), result);
    });
}

FSIM_API int fsim_vehicle_remove_plan(fsim_world* world, uint32_t id, uint64_t plan_id, int32_t* reason) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !reason) return FSIM_INVALID_ARGUMENT;
    *reason = static_cast<int32_t>(world->world.removePlan(id, plan_id));
    return FSIM_OK;
}

FSIM_API int fsim_vehicle_plan_status(fsim_world* world, uint32_t id, uint64_t plan_id, fsim_plan_status* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !out) return FSIM_INVALID_ARGUMENT;
    const auto s = world->world.planStatus(id, plan_id);
    if (!s) return absent(FSIM_INVALID_ARGUMENT, "fsim_vehicle_plan_status: no plan " + std::to_string(plan_id));
    return planStatusOut(*s, out);
}

FSIM_API uint32_t fsim_vehicle_plan_count(fsim_world* world, uint32_t id) {
    FSIM_AGENT_VEHICLE(world, id, 0);
    return world ? static_cast<uint32_t>(world->world.plans(id).size()) : 0;
}

FSIM_API int fsim_vehicle_plan_at(fsim_world* world, uint32_t id, uint32_t index, fsim_plan_status* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !out) return FSIM_INVALID_ARGUMENT;
    const auto all = world->world.plans(id);
    if (index >= all.size()) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_plan_at: no plan " + std::to_string(index));
    return planStatusOut(all[index], out);
}

FSIM_API int fsim_vehicle_get_plan(fsim_world* world, uint32_t id, uint64_t plan_id, fsim_route_plan* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !out || out->struct_size < sizeof(uint32_t)) return FSIM_INVALID_ARGUMENT;
    return guard("fsim_vehicle_get_plan", [&]() -> int {
        using namespace fsim::control;
        auto kept = world->world.plan(id, plan_id);
        if (!kept) return absent(FSIM_INVALID_ARGUMENT, "fsim_vehicle_get_plan: no plan uploaded by id " + std::to_string(plan_id));
        auto& pr = world->planReadback;
        pr.plan = std::move(*kept);
        const RoutePlan& p = pr.plan;
        Setpoint& route = world->readback.setpoint; // (its route, as a setpoint's)
        route = Setpoint{};
        route.command = Command(p.route);
        route.waypoints = p.waypoints, route.loiters = p.loiters, route.states = p.states, route.paths = p.paths;
        route.branches = p.branches, route.terminators = p.terminators;
        fsim_route_plan c;
        fsim_route_plan_init(&c);
        c.plan_id = p.id, c.version = p.version, c.for_planning_use_only = p.forPlanningUseOnly ? 1 : 0, c.detailed = p.detailed ? 1 : 0;
        c.route = setpointOut(world);
        c.remarks_name = p.remarksName.c_str(), c.remarks = p.remarks.c_str();
        pr.points.resize(p.pointMetadata.size());
        for (std::size_t i = 0; i < pr.points.size(); ++i) {
            const PointMetadata& m = p.pointMetadata[i];
            fsim_point_metadata& x = pr.points[i];
            fsim_point_metadata_init(&x);
            x.point = m.point, x.source = static_cast<int32_t>(m.source), x.locked = m.locked ? 1 : 0, x.modified = m.modified ? 1 : 0;
            x.remarks_name = m.remarksName.c_str(), x.remarks = m.remarks.c_str(), x.fix_key = m.fixKey.c_str(), x.fix_system = m.fixSystem.c_str();
        }
        pr.paths.resize(p.pathMetadata.size());
        for (std::size_t i = 0; i < pr.paths.size(); ++i) {
            PathMetadata m = p.pathMetadata[i];
            fsim_path_metadata& x = pr.paths[i];
            fsim_path_metadata_init(&x);
            x.path = m.path, x.initial.point = m.initial.point;
            double* f[RouteState::kFields];
            m.initial.fields(f);
            for (std::size_t k = 0; k < RouteState::kFields; ++k) x.initial.fields[k] = *f[k];
            x.endurance_s = m.enduranceS, x.fuel_kg = m.fuelKg, x.gross_weight_kg = m.grossWeightKg, x.transition_plan = m.transitionPlan;
            x.airfield = m.airfield, x.runway = m.runway;
        }
        c.points = pr.points.empty() ? nullptr : pr.points.data(), c.point_count = static_cast<uint32_t>(pr.points.size());
        c.paths = pr.paths.empty() ? nullptr : pr.paths.data(), c.path_count = static_cast<uint32_t>(pr.paths.size());
        return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
    });
}

FSIM_API void fsim_end_point_init(fsim_end_point* point) {
    if (!point) return;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    std::memset(point, 0, sizeof *point);
    point->struct_size = sizeof *point;
    point->latitude_rad = point->longitude_rad = point->altitude_m = point->altitude_reference = point->turn = nan;
    point->index = -1;
}

FSIM_API const char* fsim_end_point_kind_name(int kind) {
    return kind >= 0 && kind < static_cast<int>(fsim::control::EndPointKind::Count)
               ? fsim::control::endPointKindName(static_cast<fsim::control::EndPointKind>(kind))
               : "?";
}

FSIM_API int fsim_activity_end_points(const fsim_world* world, fsim_activity_id activity, fsim_end_point* out, uint32_t max, uint32_t* count) {
    FSIM_AGENT_ACTIVITY(world, activity, FSIM_NOT_ALLOWED);
    if (!world || !count || (max && (!out || out[0].struct_size < sizeof(uint32_t)))) return FSIM_INVALID_ARGUMENT;
    return guard("fsim_activity_end_points", [&]() -> int {
        const std::vector<fsim::control::EndPoint> points = world->world.endPoints(activity, max);
        const uint32_t stride = max ? out[0].struct_size : 0;
        for (std::size_t i = 0; i < points.size(); ++i) {
            const fsim::control::EndPoint& p = points[i];
            fsim_end_point c;
            fsim_end_point_init(&c);
            c.kind = static_cast<int32_t>(p.kind);
            c.latitude_rad = p.latitudeRad, c.longitude_rad = p.longitudeRad, c.altitude_m = p.altitudeM, c.altitude_reference = p.altitudeReference;
            c.turn = p.turn, c.id = p.id, c.index = p.index;
            auto* slot = reinterpret_cast<fsim_end_point*>(reinterpret_cast<char*>(out) + i * stride);
            slot->struct_size = stride; // (the caller's header's size: only the first is read)
            copyOut(c, slot);
        }
        *count = static_cast<uint32_t>(points.size());
        return FSIM_OK;
    });
}

// --- The navigation report (ABI 1.13; docs/architecture/modules/simulation/flight-autonomy.md, 4.14) ---------------------------------------

FSIM_API void fsim_navigation_report_init(fsim_navigation_report* r) {
    if (!r) return;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    std::memset(r, 0, sizeof *r);
    r->struct_size = sizeof *r;
    r->fuel_kg = r->remaining = r->capacity = r->percent = r->consumption = r->endurance_s = r->reserve = nan;
    r->playtime_s = r->return_distance_m = r->return_tas_ms = r->return_consumption = nan;
}

FSIM_API int fsim_vehicle_navigation_report(const fsim_world* world, uint32_t id, fsim_navigation_report* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !world->world.controls(id)) return FSIM_INVALID_ARGUMENT;
    const fsim::control::NavigationReport n = world->world.navigationReport(id);
    fsim_navigation_report r;
    fsim_navigation_report_init(&r);
    r.energy = static_cast<int32_t>(n.energy);
    r.fuel_kg = n.fuelKg, r.remaining = n.remaining, r.capacity = n.capacity, r.percent = n.percent, r.consumption = n.consumption;
    r.endurance_s = n.enduranceS, r.reserve = n.reserve, r.playtime_s = n.playtimeS;
    r.return_distance_m = n.returnDistanceM, r.return_tas_ms = n.returnTasMs, r.return_consumption = n.returnConsumption;
    r.contingency = static_cast<int32_t>(n.contingency);
    r.starved = n.starved ? 1 : 0;
    return copyOut(r, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

FSIM_API const char* fsim_energy_name(int energy) {
    return energy >= 0 && energy <= static_cast<int>(fsim::control::Energy::Battery) ? fsim::control::energyName(static_cast<fsim::control::Energy>(energy))
                                                                                      : "?";
}

FSIM_API const char* fsim_contingency_name(int contingency) {
    return contingency >= 0 && contingency <= static_cast<int>(fsim::control::Contingency::LostComms)
               ? fsim::control::contingencyName(static_cast<fsim::control::Contingency>(contingency))
               : "?";
}

FSIM_API void fsim_navigation_settings_init(fsim_navigation_settings* s) {
    if (!s) return;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    std::memset(s, 0, sizeof *s);
    s->struct_size = sizeof *s;
    s->latitude_deg = s->longitude_deg = s->altitude_msl_m = nan;
    s->reserve_fraction = fsim::control::NavigationSettings{}.reserveFraction;
}

FSIM_API int fsim_vehicle_set_navigation(fsim_world* world, uint32_t id, const fsim_navigation_settings* settings) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !settings || !FSIM_HAS(settings, fsim_navigation_settings, reserve_fraction))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_set_navigation: bad arguments");
    fsim::control::NavigationSettings s;
    s.recovery = settings->recovery != 0;
    s.latitudeDeg = settings->latitude_deg, s.longitudeDeg = settings->longitude_deg, s.altitudeMslM = settings->altitude_msl_m;
    s.reserveFraction = settings->reserve_fraction;
    const auto reason = world->world.setNavigation(id, s);
    if (reason == fsim::control::Reason::UnknownVehicle) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_set_navigation: unknown vehicle");
    if (reason != fsim::control::Reason::None)
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_set_navigation: a point off the Earth or a reserve outside [0, 1)");
    return FSIM_OK;
}

FSIM_API int fsim_vehicle_set_qnh(fsim_world* world, uint32_t id, double qnh_pa) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world) return FSIM_INVALID_ARGUMENT;
    const auto reason = world->world.setQnh(id, qnh_pa);
    if (reason == fsim::control::Reason::UnknownVehicle) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_set_qnh: unknown vehicle");
    if (reason != fsim::control::Reason::None) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_set_qnh: out_of_range - outside 850 to 1,100 hPa");
    return FSIM_OK;
}

FSIM_API int fsim_vehicle_qnh(const fsim_world* world, uint32_t id, double* qnh_pa) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !qnh_pa || !world->world.controls(id)) return FSIM_INVALID_ARGUMENT;
    *qnh_pa = world->world.qnh(id);
    return FSIM_OK;
}

FSIM_API void fsim_state_data_init(fsim_state_data* d) {
    if (!d) return;
    std::memset(d, 0, sizeof *d);
    d->struct_size = sizeof *d;
    d->indicated_altitude_m = d->indicated_altitude_rate_ms = d->kollsman_hpa = d->static_pressure_pa = d->static_temperature_k =
        std::numeric_limits<double>::quiet_NaN();
    d->yaw_rate_rad_s = d->pitch_rate_rad_s = d->roll_rate_rad_s = std::numeric_limits<double>::quiet_NaN();
    d->yaw_acceleration_rad_s2 = d->pitch_acceleration_rad_s2 = d->roll_acceleration_rad_s2 = std::numeric_limits<double>::quiet_NaN();
    d->wander_angle_rad = d->wind_north_ms = d->wind_east_ms = d->wind_down_ms = std::numeric_limits<double>::quiet_NaN();
    d->magnetic_heading_rad = d->declination_rad = std::numeric_limits<double>::quiet_NaN();
}

FSIM_API int fsim_vehicle_state_data(const fsim_world* world, uint32_t id, fsim_state_data* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !world->world.controls(id)) return FSIM_INVALID_ARGUMENT;
    const fsim::control::StateData s = world->world.stateData(id);
    fsim_state_data d;
    fsim_state_data_init(&d);
    d.indicated_altitude_m = s.indicatedAltitudeM, d.indicated_altitude_rate_ms = s.indicatedAltitudeRateMs, d.kollsman_hpa = s.kollsmanHpa;
    d.static_pressure_pa = s.staticPressurePa, d.static_temperature_k = s.staticTemperatureK;
    d.yaw_rate_rad_s = s.yawRateRadS, d.pitch_rate_rad_s = s.pitchRateRadS, d.roll_rate_rad_s = s.rollRateRadS;
    d.yaw_acceleration_rad_s2 = s.yawAccelerationRadS2, d.pitch_acceleration_rad_s2 = s.pitchAccelerationRadS2, d.roll_acceleration_rad_s2 = s.rollAccelerationRadS2;
    d.wander_angle_rad = s.wanderAngleRad, d.wind_north_ms = s.windNorthMs, d.wind_east_ms = s.windEastMs, d.wind_down_ms = s.windDownMs;
    d.magnetic_heading_rad = s.magneticHeadingRad, d.declination_rad = s.declinationRad;
    return copyOut(d, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}


FSIM_API void fsim_frame_spec_init(fsim_frame_spec* spec) {
    if (!spec) return;
    std::memset(spec, 0, sizeof *spec);
    spec->struct_size = sizeof *spec;
}

FSIM_API int fsim_world_create_frame(fsim_world* world, const fsim_frame_spec* spec, uint64_t* id) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED); // (AB-2c: an agent's handle writes its own mission data)
    if (!world || !spec || !id || !FSIM_HAS(spec, fsim_frame_spec, time_s)) return fail(FSIM_INVALID_ARGUMENT, "fsim_world_create_frame: bad arguments");
    if (spec->origin < 0 || spec->origin >= static_cast<int32_t>(fsim::control::FrameOrigin::Count))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_world_create_frame: an origin not one");
    fsim::control::FrameSpec s;
    s.origin = static_cast<fsim::control::FrameOrigin>(spec->origin);
    s.latitudeRad = spec->latitude_rad, s.longitudeRad = spec->longitude_rad, s.altitudeMslM = spec->altitude_msl_m;
    s.yawRad = spec->yaw_rad, s.pitchRad = spec->pitch_rad, s.rollRad = spec->roll_rad;
    s.northMs = spec->north_ms, s.eastMs = spec->east_ms, s.downMs = spec->down_ms, s.timeS = spec->time_s;
    s.vehicle = spec->vehicle;
    const fsim::control::FrameId made = world->world.createFrame(s, ownerOf(world));
    if (!made) return fail(FSIM_INVALID_ARGUMENT, "fsim_world_create_frame: a value not finite, a latitude off the Earth, or an unknown vehicle");
    *id = made;
    return FSIM_OK;
}

FSIM_API int fsim_world_remove_frame(fsim_world* world, uint64_t id) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED); // (AB-2c: an agent's handle writes its own mission data)
    if (!world) return FSIM_INVALID_ARGUMENT;
    if (!world->world.removeFrame(id, ownerOf(world))) return absent(FSIM_INVALID_ARGUMENT, "fsim_world_remove_frame: no such frame");
    return FSIM_OK;
}

FSIM_API void fsim_frame_offset_init(fsim_frame_offset* offset) {
    if (!offset) return;
    std::memset(offset, 0, sizeof *offset);
    offset->struct_size = sizeof *offset;
}

FSIM_API int fsim_world_frame_point(const fsim_world* world, uint64_t id, const fsim_frame_offset* offset, double time_s, double* latitude_rad,
                                    double* longitude_rad, double* altitude_msl_m) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED);
    if (!world || !offset || !latitude_rad || !longitude_rad || !altitude_msl_m || !FSIM_HAS(offset, fsim_frame_offset, z))
        return FSIM_INVALID_ARGUMENT;
    if (offset->rotation < 0 || offset->rotation >= static_cast<int32_t>(fsim::control::FrameRotation::Count) || offset->offsets < 0 ||
        offset->offsets >= static_cast<int32_t>(fsim::control::FrameOffsets::Count))
        return FSIM_INVALID_ARGUMENT;
    fsim::control::FrameOffset o;
    o.rotation = static_cast<fsim::control::FrameRotation>(offset->rotation);
    o.offsets = static_cast<fsim::control::FrameOffsets>(offset->offsets);
    o.x = offset->x, o.y = offset->y, o.z = offset->z;
    if (world->agent) { // (ADR-31, L4: a frame following another aircraft is that aircraft's true pose - not an agent's)
        const auto spec = world->world.frame(id, ownerOf(world));
        if (spec && spec->vehicle != 0 && spec->vehicle != world->agent->vehicle) {
            fsim::sdk::lastError() = fsim::sdk::notAgents("fsim_world_frame_point");
            return FSIM_NOT_ALLOWED;
        }
    }
    const std::optional<fsim::control::GeoPoint> p = world->world.framePoint(id, o, time_s, ownerOf(world));
    if (!p) return FSIM_INVALID_ARGUMENT;
    *latitude_rad = p->latitudeRad, *longitude_rad = p->longitudeRad, *altitude_msl_m = p->altitudeMslM;
    return FSIM_OK;
}

/// An operational point from the caller's (ABI 1.39), and back.
fsim::control::OpPoint opPointFromC(const fsim_op_point& c) noexcept {
    fsim::control::OpPoint p;
    p.id = c.op_point_id;
    p.latitudeRad = c.latitude_rad, p.longitudeRad = c.longitude_rad, p.altitudeM = c.altitude_m, p.altitudeReference = c.altitude_reference;
    p.frame = c.frame, p.frameRotation = c.frame_rotation, p.frameOffsets = c.frame_offsets;
    p.frameXM = c.frame_x_m, p.frameYM = c.frame_y_m, p.frameZM = c.frame_z_m;
    p.ingressMinRad = c.ingress_min_rad, p.ingressMaxRad = c.ingress_max_rad;
    return p;
}

void opPointToC(const fsim::control::OpPoint& p, fsim_op_point& c) noexcept {
    const uint32_t size = c.struct_size;
    fsim_op_point_init(&c);
    c.struct_size = size;
    c.revision = p.revision, c.op_point_id = p.id;
    c.latitude_rad = p.latitudeRad, c.longitude_rad = p.longitudeRad, c.altitude_m = p.altitudeM, c.altitude_reference = p.altitudeReference;
    c.frame = p.frame, c.frame_rotation = p.frameRotation, c.frame_offsets = p.frameOffsets;
    c.frame_x_m = p.frameXM, c.frame_y_m = p.frameYM, c.frame_z_m = p.frameZM;
    c.ingress_min_rad = p.ingressMinRad, c.ingress_max_rad = p.ingressMaxRad;
}

FSIM_API void fsim_op_point_init(fsim_op_point* point) {
    if (!point) return;
    std::memset(point, 0, sizeof *point);
    point->struct_size = sizeof *point;
    const double hold = fsim::control::kHold;
    point->latitude_rad = point->longitude_rad = point->altitude_m = point->altitude_reference = hold;
    point->frame = point->frame_rotation = point->frame_offsets = point->frame_x_m = point->frame_y_m = point->frame_z_m = hold;
    point->ingress_min_rad = point->ingress_max_rad = hold;
}

FSIM_API int fsim_world_set_op_point(fsim_world* world, const fsim_op_point* point, int32_t* reason) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED); // (AB-2c: an agent's handle writes its own mission data)
    if (!world || !point || !reason || !FSIM_HAS(point, fsim_op_point, ingress_max_rad)) return FSIM_INVALID_ARGUMENT;
    *reason = static_cast<int32_t>(world->world.setOpPoint(opPointFromC(*point), ownerOf(world)));
    return FSIM_OK;
}

FSIM_API int fsim_world_remove_op_point(fsim_world* world, uint64_t id) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED); // (AB-2c: an agent's handle writes its own mission data)
    if (!world) return FSIM_INVALID_ARGUMENT;
    if (!world->world.removeOpPoint(id, ownerOf(world))) return absent(FSIM_INVALID_ARGUMENT, "fsim_world_remove_op_point: no such point");
    return FSIM_OK;
}

FSIM_API uint32_t fsim_world_op_point_count(const fsim_world* world) {
    FSIM_AGENT_CALL(world, 0);
    return world ? static_cast<uint32_t>(world->world.opPoints(ownerOf(world)).size()) : 0u;
}

FSIM_API int fsim_world_get_op_point_at(const fsim_world* world, uint32_t index, fsim_op_point* out) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED);
    if (!world || !out || !FSIM_HAS(out, fsim_op_point, ingress_max_rad)) return FSIM_INVALID_ARGUMENT;
    const std::vector<fsim::control::OpPointId> ids = world->world.opPoints(ownerOf(world));
    if (index >= ids.size()) return absent(FSIM_INVALID_ARGUMENT, "fsim_world_get_op_point_at: no such point");
    return fsim_world_get_op_point(world, ids[index], out);
}

FSIM_API int fsim_world_get_op_point(const fsim_world* world, uint64_t id, fsim_op_point* out) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED);
    if (!world || !out || !FSIM_HAS(out, fsim_op_point, ingress_max_rad)) return FSIM_INVALID_ARGUMENT;
    const std::optional<fsim::control::OpPoint> p = world->world.opPoint(id, ownerOf(world));
    if (!p) return absent(FSIM_INVALID_ARGUMENT, "fsim_world_get_op_point: no such point");
    opPointToC(*p, *out);
    return FSIM_OK;
}

/// A zone kept, into the caller's struct: its arrays the world's readback's.
void zoneToC(fsim_world* w, const fsim::control::OpZone& z, fsim_op_zone& c) {
    auto& r = w->zoneReadback;
    auto vertex = [](const fsim::control::ZoneVertex& v) { return fsim_zone_vertex{v.latitudeRad, v.longitudeRad, v.xM, v.yM}; };
    r.vertices.clear(), r.holes.clear(), r.holePointers.clear(), r.holeSizes.clear();
    for (const auto& v : z.vertices) r.vertices.push_back(vertex(v));
    for (const auto& h : z.holes) {
        auto& hole = r.holes.emplace_back();
        for (const auto& v : h) hole.push_back(vertex(v));
    }
    for (const auto& h : r.holes) r.holePointers.push_back(h.data()), r.holeSizes.push_back(static_cast<uint32_t>(h.size()));
    const uint32_t size = c.struct_size;
    fsim_op_zone_init(&c);
    c.struct_size = size;
    c.revision = z.revision, c.op_zone_id = z.id, c.shape = z.shape;
    c.vertices = r.vertices.empty() ? nullptr : r.vertices.data(), c.vertex_count = static_cast<uint32_t>(r.vertices.size());
    c.hole_count = static_cast<uint32_t>(r.holes.size());
    c.holes = r.holePointers.empty() ? nullptr : r.holePointers.data(), c.hole_sizes = r.holeSizes.empty() ? nullptr : r.holeSizes.data();
    c.latitude_rad = z.latitudeRad, c.longitude_rad = z.longitudeRad, c.x_m = z.xM, c.y_m = z.yM;
    c.semi_major_m = z.semiMajorM, c.semi_minor_m = z.semiMinorM, c.width_m = z.widthM, c.height_m = z.heightM;
    c.range_min_m = z.rangeMinM, c.range_max_m = z.rangeMaxM;
    c.azimuth_min_rad = z.azimuthMinRad, c.azimuth_max_rad = z.azimuthMaxRad, c.orientation_rad = z.orientationRad;
    c.altitude_min_m = z.altitudeMinM, c.altitude_max_m = z.altitudeMaxM, c.altitude_reference = z.altitudeReference;
    c.frame = z.frame, c.frame_rotation = z.frameRotation;
    c.north_ms = z.northMs, c.east_ms = z.eastMs, c.time_s = z.timeS;
}

FSIM_API void fsim_op_zone_init(fsim_op_zone* zone) {
    if (!zone) return;
    std::memset(zone, 0, sizeof *zone);
    zone->struct_size = sizeof *zone;
    const double hold = fsim::control::kHold;
    zone->shape = hold;
    double* fields[] = {&zone->latitude_rad, &zone->longitude_rad, &zone->x_m, &zone->y_m, &zone->semi_major_m, &zone->semi_minor_m,
                        &zone->width_m, &zone->height_m, &zone->range_min_m, &zone->range_max_m, &zone->azimuth_min_rad, &zone->azimuth_max_rad,
                        &zone->orientation_rad, &zone->altitude_min_m, &zone->altitude_max_m, &zone->altitude_reference, &zone->frame,
                        &zone->frame_rotation, &zone->north_ms, &zone->east_ms, &zone->time_s};
    for (double* f : fields) *f = hold;
}

FSIM_API int fsim_world_set_op_zone(fsim_world* world, const fsim_op_zone* zone, int32_t* reason) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED); // (AB-2c: an agent's handle writes its own mission data)
    fsim::control::OpZone z;
    if (!world || !zone || !reason || !zoneFromC(*zone, z)) return FSIM_INVALID_ARGUMENT;
    *reason = static_cast<int32_t>(world->world.setOpZone(z, ownerOf(world)));
    return FSIM_OK;
}

FSIM_API int fsim_world_remove_op_zone(fsim_world* world, uint64_t id) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED); // (AB-2c: an agent's handle writes its own mission data)
    if (!world) return FSIM_INVALID_ARGUMENT;
    if (!world->world.removeOpZone(id, ownerOf(world))) return absent(FSIM_INVALID_ARGUMENT, "fsim_world_remove_op_zone: no such zone");
    return FSIM_OK;
}

FSIM_API uint32_t fsim_world_op_zone_count(const fsim_world* world) {
    FSIM_AGENT_CALL(world, 0);
    return world ? static_cast<uint32_t>(world->world.opZones(ownerOf(world)).size()) : 0u;
}

FSIM_API int fsim_world_get_op_zone(fsim_world* world, uint64_t id, fsim_op_zone* out) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED);
    if (!world || !out || !FSIM_HAS(out, fsim_op_zone, time_s)) return FSIM_INVALID_ARGUMENT;
    const std::optional<fsim::control::OpZone> z = world->world.opZone(id, ownerOf(world));
    if (!z) return absent(FSIM_INVALID_ARGUMENT, "fsim_world_get_op_zone: no such zone");
    zoneToC(world, *z, *out);
    return FSIM_OK;
}

FSIM_API int fsim_world_get_op_zone_at(fsim_world* world, uint32_t index, fsim_op_zone* out) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED);
    if (!world || !out) return FSIM_INVALID_ARGUMENT;
    const std::vector<fsim::control::OpZoneId> ids = world->world.opZones(ownerOf(world));
    if (index >= ids.size()) return absent(FSIM_INVALID_ARGUMENT, "fsim_world_get_op_zone_at: no such zone");
    return fsim_world_get_op_zone(world, ids[index], out);
}

FSIM_API int fsim_vehicle_submit_must_fly(fsim_world* world, uint32_t id, const double* fields, uint32_t count, const fsim_op_zone* zone,
                                          const fsim_command_options* options, fsim_command_result* result) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    FSIM_AGENT_AS(world, options, FSIM_NOT_ALLOWED);
    if (!zone) return fsim_vehicle_submit_mode(world, id, FSIM_MODE_MUST_FLY, fields, count, options, result);
    fsim::control::Command c;
    fsim::control::OpZone z;
    if (!world || !result || !toMode(FSIM_MODE_MUST_FLY, fields, count, c) || !zoneFromC(*zone, z))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_submit_must_fly: a must fly takes 10 fields, and a zone's arrays whole");
    toC(world, id, world->world.submit(id, std::get<fsim::control::MustFlyCommand>(c), z, optionsFor(world, options)), result);
    return FSIM_OK;
}

FSIM_API int fsim_activity_update_must_fly(fsim_world* world, fsim_activity_id activity, const double* fields, uint32_t count,
                                           const fsim_op_zone* zone, fsim_command_result* result) {
    FSIM_AGENT_ACTIVITY(world, activity, FSIM_NOT_ALLOWED);
    return fsim_activity_update_must_fly_by(world, activity, FSIM_SOURCE_POLICY, 0, fields, count, zone, result);
}

FSIM_API int fsim_activity_update_must_fly_by(fsim_world* world, fsim_activity_id activity, int source, uint32_t controller, const double* fields,
                                              uint32_t count, const fsim_op_zone* zone, fsim_command_result* result) {
    FSIM_AGENT_ACTIVITY(world, activity, FSIM_NOT_ALLOWED);
    FSIM_AGENT_AS(world, source, controller, FSIM_NOT_ALLOWED);
    if (!zone) return fsim_activity_update_by(world, activity, source, controller, fields, count, result);
    fsim::control::Source from;
    fsim::control::Command c;
    fsim::control::OpZone z;
    if (!world || !result || !toSource(source, from) || !toMode(FSIM_MODE_MUST_FLY, fields, count, c) || !zoneFromC(*zone, z))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_activity_update_must_fly: a must fly takes 10 fields, and a zone's arrays whole");
    toC(world, fsim::control::activityVehicle(activity),
        world->world.update(fsim::control::Caller{from, controller}, activity, std::get<fsim::control::MustFlyCommand>(c), z), result);
    return FSIM_OK;
}

/// A line kept, into the caller's struct: its vertices the world's readback's.
void lineToC(fsim_world* w, const fsim::control::OpLine& l, fsim_op_line& c) {
    auto& r = w->lineReadback;
    r.clear();
    for (const auto& v : l.vertices)
        r.push_back(fsim_line_vertex{v.latitudeRad, v.longitudeRad, v.xM, v.yM, v.altitudeM, v.altitudeMinM, v.altitudeMaxM, v.altitudeReference,
                                     v.leftWidthM, v.rightWidthM});
    const uint32_t size = c.struct_size;
    fsim_op_line_init(&c);
    c.struct_size = size;
    c.revision = l.revision, c.op_line_id = l.id;
    c.vertices = r.empty() ? nullptr : r.data(), c.vertex_count = static_cast<uint32_t>(r.size());
    c.projection = l.projection, c.left_width_m = l.leftWidthM, c.right_width_m = l.rightWidthM;
    c.altitude_min_m = l.altitudeMinM, c.altitude_max_m = l.altitudeMaxM, c.altitude_reference = l.altitudeReference;
    c.frame = l.frame, c.frame_rotation = l.frameRotation;
    c.north_ms = l.northMs, c.east_ms = l.eastMs, c.time_s = l.timeS;
}

FSIM_API void fsim_line_vertex_init(fsim_line_vertex* vertex) {
    if (!vertex) return;
    const double hold = fsim::control::kHold;
    *vertex = fsim_line_vertex{hold, hold, hold, hold, hold, hold, hold, hold, hold, hold};
}

FSIM_API void fsim_op_line_init(fsim_op_line* line) {
    if (!line) return;
    std::memset(line, 0, sizeof *line);
    line->struct_size = sizeof *line;
    const double hold = fsim::control::kHold;
    double* fields[] = {&line->projection, &line->left_width_m, &line->right_width_m, &line->altitude_min_m, &line->altitude_max_m,
                        &line->altitude_reference, &line->frame, &line->frame_rotation, &line->north_ms, &line->east_ms, &line->time_s};
    for (double* f : fields) *f = hold;
}

FSIM_API int fsim_world_set_op_line(fsim_world* world, const fsim_op_line* line, int32_t* reason) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED); // (AB-2c: an agent's handle writes its own mission data)
    fsim::control::OpLine l;
    if (!world || !line || !reason || !lineFromC(*line, l)) return FSIM_INVALID_ARGUMENT;
    *reason = static_cast<int32_t>(world->world.setOpLine(l, ownerOf(world)));
    return FSIM_OK;
}

FSIM_API int fsim_world_remove_op_line(fsim_world* world, uint64_t id) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED); // (AB-2c: an agent's handle writes its own mission data)
    if (!world) return FSIM_INVALID_ARGUMENT;
    if (!world->world.removeOpLine(id, ownerOf(world))) return absent(FSIM_INVALID_ARGUMENT, "fsim_world_remove_op_line: no such line");
    return FSIM_OK;
}

FSIM_API uint32_t fsim_world_op_line_count(const fsim_world* world) {
    FSIM_AGENT_CALL(world, 0);
    return world ? static_cast<uint32_t>(world->world.opLines(ownerOf(world)).size()) : 0u;
}

FSIM_API int fsim_world_get_op_line(fsim_world* world, uint64_t id, fsim_op_line* out) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED);
    if (!world || !out || !FSIM_HAS(out, fsim_op_line, time_s)) return FSIM_INVALID_ARGUMENT;
    const std::optional<fsim::control::OpLine> l = world->world.opLine(id, ownerOf(world));
    if (!l) return absent(FSIM_INVALID_ARGUMENT, "fsim_world_get_op_line: no such line");
    lineToC(world, *l, *out);
    return FSIM_OK;
}

FSIM_API int fsim_world_get_op_line_at(fsim_world* world, uint32_t index, fsim_op_line* out) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED);
    if (!world || !out) return FSIM_INVALID_ARGUMENT;
    const std::vector<fsim::control::OpLineId> ids = world->world.opLines(ownerOf(world));
    if (index >= ids.size()) return absent(FSIM_INVALID_ARGUMENT, "fsim_world_get_op_line_at: no such line");
    return fsim_world_get_op_line(world, ids[index], out);
}

FSIM_API int fsim_vehicle_submit_must_fly_line(fsim_world* world, uint32_t id, const double* fields, uint32_t count, const fsim_op_line* line,
                                               const fsim_command_options* options, fsim_command_result* result) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    FSIM_AGENT_AS(world, options, FSIM_NOT_ALLOWED);
    if (!line) return fsim_vehicle_submit_mode(world, id, FSIM_MODE_MUST_FLY, fields, count, options, result);
    fsim::control::Command c;
    fsim::control::OpLine l;
    if (!world || !result || !toMode(FSIM_MODE_MUST_FLY, fields, count, c) || !lineFromC(*line, l))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_submit_must_fly_line: a must fly takes 10 fields, and a line's vertices whole");
    toC(world, id, world->world.submit(id, std::get<fsim::control::MustFlyCommand>(c), l, optionsFor(world, options)), result);
    return FSIM_OK;
}

FSIM_API int fsim_activity_update_must_fly_line(fsim_world* world, fsim_activity_id activity, const double* fields, uint32_t count,
                                                const fsim_op_line* line, fsim_command_result* result) {
    FSIM_AGENT_ACTIVITY(world, activity, FSIM_NOT_ALLOWED);
    return fsim_activity_update_must_fly_line_by(world, activity, FSIM_SOURCE_POLICY, 0, fields, count, line, result);
}

FSIM_API int fsim_activity_update_must_fly_line_by(fsim_world* world, fsim_activity_id activity, int source, uint32_t controller,
                                                   const double* fields, uint32_t count, const fsim_op_line* line, fsim_command_result* result) {
    FSIM_AGENT_ACTIVITY(world, activity, FSIM_NOT_ALLOWED);
    FSIM_AGENT_AS(world, source, controller, FSIM_NOT_ALLOWED);
    if (!line) return fsim_activity_update_by(world, activity, source, controller, fields, count, result);
    fsim::control::Source from;
    fsim::control::Command c;
    fsim::control::OpLine l;
    if (!world || !result || !toSource(source, from) || !toMode(FSIM_MODE_MUST_FLY, fields, count, c) || !lineFromC(*line, l))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_activity_update_must_fly_line: a must fly takes 10 fields, and a line's vertices whole");
    toC(world, fsim::control::activityVehicle(activity),
        world->world.update(fsim::control::Caller{from, controller}, activity, std::get<fsim::control::MustFlyCommand>(c), l), result);
    return FSIM_OK;
}

/// A volume kept, into the caller's struct.
void volumeToC(const fsim::control::OpVolume& v, fsim_op_volume& c) {
    const uint32_t size = c.struct_size;
    fsim_op_volume_init(&c);
    c.struct_size = size;
    c.revision = v.revision, c.op_volume_id = v.id, c.shape = v.shape;
    c.latitude_rad = v.latitudeRad, c.longitude_rad = v.longitudeRad, c.x_m = v.xM, c.y_m = v.yM;
    c.altitude_m = v.altitudeM, c.altitude_reference = v.altitudeReference;
    c.radius_m = v.radiusM, c.semi_axis_a_m = v.semiAxisAM, c.semi_axis_b_m = v.semiAxisBM, c.semi_axis_c_m = v.semiAxisCM, c.length_m = v.lengthM;
    c.half_angle_rad = v.halfAngleRad, c.length_half_angle_rad = v.lengthHalfAngleRad, c.width_half_angle_rad = v.widthHalfAngleRad, c.range_m = v.rangeM;
    c.yaw_rad = v.yawRad, c.pitch_rad = v.pitchRad, c.roll_rad = v.rollRad;
    c.latitude_min_rad = v.latitudeMinRad, c.latitude_max_rad = v.latitudeMaxRad, c.longitude_min_rad = v.longitudeMinRad;
    c.longitude_max_rad = v.longitudeMaxRad, c.altitude_min_m = v.altitudeMinM, c.altitude_max_m = v.altitudeMaxM;
    c.frame = v.frame, c.frame_rotation = v.frameRotation;
    c.north_ms = v.northMs, c.east_ms = v.eastMs, c.down_ms = v.downMs, c.time_s = v.timeS;
}

FSIM_API void fsim_op_volume_init(fsim_op_volume* volume) {
    if (!volume) return;
    std::memset(volume, 0, sizeof *volume);
    volume->struct_size = sizeof *volume;
    const double hold = fsim::control::kHold;
    double* fields[] = {&volume->shape, &volume->latitude_rad, &volume->longitude_rad, &volume->x_m, &volume->y_m, &volume->altitude_m,
                        &volume->altitude_reference, &volume->radius_m, &volume->semi_axis_a_m, &volume->semi_axis_b_m, &volume->semi_axis_c_m,
                        &volume->length_m, &volume->half_angle_rad, &volume->length_half_angle_rad, &volume->width_half_angle_rad, &volume->range_m,
                        &volume->yaw_rad, &volume->pitch_rad, &volume->roll_rad, &volume->latitude_min_rad, &volume->latitude_max_rad,
                        &volume->longitude_min_rad, &volume->longitude_max_rad, &volume->altitude_min_m, &volume->altitude_max_m, &volume->frame,
                        &volume->frame_rotation, &volume->north_ms, &volume->east_ms, &volume->down_ms, &volume->time_s};
    for (double* f : fields) *f = hold;
}

FSIM_API int fsim_world_set_op_volume(fsim_world* world, const fsim_op_volume* volume, int32_t* reason) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED); // (AB-2c: an agent's handle writes its own mission data)
    fsim::control::OpVolume v;
    if (!world || !volume || !reason || !volumeFromC(*volume, v)) return FSIM_INVALID_ARGUMENT;
    *reason = static_cast<int32_t>(world->world.setOpVolume(v, ownerOf(world)));
    return FSIM_OK;
}

FSIM_API int fsim_world_remove_op_volume(fsim_world* world, uint64_t id) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED); // (AB-2c: an agent's handle writes its own mission data)
    if (!world) return FSIM_INVALID_ARGUMENT;
    if (!world->world.removeOpVolume(id, ownerOf(world))) return absent(FSIM_INVALID_ARGUMENT, "fsim_world_remove_op_volume: no such volume");
    return FSIM_OK;
}

FSIM_API uint32_t fsim_world_op_volume_count(const fsim_world* world) {
    FSIM_AGENT_CALL(world, 0);
    return world ? static_cast<uint32_t>(world->world.opVolumes(ownerOf(world)).size()) : 0u;
}

FSIM_API int fsim_world_get_op_volume(const fsim_world* world, uint64_t id, fsim_op_volume* out) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED);
    if (!world || !out || !FSIM_HAS(out, fsim_op_volume, time_s)) return FSIM_INVALID_ARGUMENT;
    const std::optional<fsim::control::OpVolume> v = world->world.opVolume(id, ownerOf(world));
    if (!v) return absent(FSIM_INVALID_ARGUMENT, "fsim_world_get_op_volume: no such volume");
    volumeToC(*v, *out);
    return FSIM_OK;
}

FSIM_API int fsim_world_get_op_volume_at(const fsim_world* world, uint32_t index, fsim_op_volume* out) {
    FSIM_AGENT_CALL(world, FSIM_NOT_ALLOWED);
    if (!world || !out) return FSIM_INVALID_ARGUMENT;
    const std::vector<fsim::control::OpVolumeId> ids = world->world.opVolumes(ownerOf(world));
    if (index >= ids.size()) return absent(FSIM_INVALID_ARGUMENT, "fsim_world_get_op_volume_at: no such volume");
    return fsim_world_get_op_volume(world, ids[index], out);
}

FSIM_API int fsim_vehicle_submit_must_fly_volume(fsim_world* world, uint32_t id, const double* fields, uint32_t count, const fsim_op_volume* volume,
                                                 const fsim_command_options* options, fsim_command_result* result) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    FSIM_AGENT_AS(world, options, FSIM_NOT_ALLOWED);
    if (!volume) return fsim_vehicle_submit_mode(world, id, FSIM_MODE_MUST_FLY, fields, count, options, result);
    fsim::control::Command c;
    fsim::control::OpVolume v;
    if (!world || !result || !toMode(FSIM_MODE_MUST_FLY, fields, count, c) || !volumeFromC(*volume, v))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_submit_must_fly_volume: a must fly takes 10 fields, and a volume whole");
    toC(world, id, world->world.submit(id, std::get<fsim::control::MustFlyCommand>(c), v, optionsFor(world, options)), result);
    return FSIM_OK;
}

FSIM_API int fsim_activity_update_must_fly_volume(fsim_world* world, fsim_activity_id activity, const double* fields, uint32_t count,
                                                  const fsim_op_volume* volume, fsim_command_result* result) {
    FSIM_AGENT_ACTIVITY(world, activity, FSIM_NOT_ALLOWED);
    return fsim_activity_update_must_fly_volume_by(world, activity, FSIM_SOURCE_POLICY, 0, fields, count, volume, result);
}

FSIM_API int fsim_activity_update_must_fly_volume_by(fsim_world* world, fsim_activity_id activity, int source, uint32_t controller,
                                                     const double* fields, uint32_t count, const fsim_op_volume* volume, fsim_command_result* result) {
    FSIM_AGENT_ACTIVITY(world, activity, FSIM_NOT_ALLOWED);
    FSIM_AGENT_AS(world, source, controller, FSIM_NOT_ALLOWED);
    if (!volume) return fsim_activity_update_by(world, activity, source, controller, fields, count, result);
    fsim::control::Source from;
    fsim::control::Command c;
    fsim::control::OpVolume v;
    if (!world || !result || !toSource(source, from) || !toMode(FSIM_MODE_MUST_FLY, fields, count, c) || !volumeFromC(*volume, v))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_activity_update_must_fly_volume: a must fly takes 10 fields, and a volume whole");
    toC(world, fsim::control::activityVehicle(activity),
        world->world.update(fsim::control::Caller{from, controller}, activity, std::get<fsim::control::MustFlyCommand>(c), v), result);
    return FSIM_OK;
}

FSIM_API int fsim_vehicle_get_navigation(const fsim_world* world, uint32_t id, fsim_navigation_settings* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !world->world.controls(id)) return FSIM_INVALID_ARGUMENT;
    const fsim::control::NavigationSettings n = world->world.navigation(id);
    fsim_navigation_settings s;
    fsim_navigation_settings_init(&s);
    s.recovery = n.recovery ? 1 : 0;
    s.latitude_deg = n.latitudeDeg, s.longitude_deg = n.longitudeDeg, s.altitude_msl_m = n.altitudeMslM, s.reserve_fraction = n.reserveFraction;
    return copyOut(s, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

// --- The performance profile (ABI 1.14; docs/architecture/modules/simulation/flight-autonomy.md, 4.15) ------------------------------------

// (its points are the C++ ones, field for field: the arrays point into the world's profile)
static_assert(sizeof(fsim_profile_point) == sizeof(fsim::control::ProfilePoint) && offsetof(fsim_profile_point, weight_kg) == offsetof(fsim::control::ProfilePoint, weightKg));
static_assert(sizeof(fsim_profile_acceleration) == sizeof(fsim::control::ProfileAcceleration) &&
              offsetof(fsim_profile_acceleration, mach) == offsetof(fsim::control::ProfileAcceleration, mach) &&
              offsetof(fsim_profile_acceleration, weight_kg) == offsetof(fsim::control::ProfileAcceleration, weightKg));
static_assert(sizeof(fsim_profile_excess_power) == sizeof(fsim::control::ProfileExcessPower) &&
              offsetof(fsim_profile_excess_power, weight_kg) == offsetof(fsim::control::ProfileExcessPower, weightKg));
static_assert(sizeof(fsim_profile_orientation) == sizeof(fsim::control::ProfileOrientation) &&
              offsetof(fsim_profile_orientation, roll_rad) == offsetof(fsim::control::ProfileOrientation, rollRad) &&
              offsetof(fsim_profile_orientation, weight_kg) == offsetof(fsim::control::ProfileOrientation, weightKg));
static_assert(sizeof(fsim_profile_rates) == sizeof(fsim::control::ProfileRates) && offsetof(fsim_profile_rates, tas_ms) == offsetof(fsim::control::ProfileRates, tasMs));

FSIM_API void fsim_performance_profile_init(fsim_performance_profile* p) {
    if (!p) return;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    std::memset(p, 0, sizeof *p);
    p->struct_size = sizeof *p;
    p->time_s = p->altitude_msl_m = p->weight_kg = p->tas_ms = nan;
    p->min_altitude_msl_m = p->max_altitude_msl_m = p->max_turn_rate_rad_s = p->max_climb_rate_ms = nan;
}

FSIM_API int fsim_vehicle_performance_profile(fsim_world* world, uint32_t id, int32_t mode, fsim_performance_profile* out, int32_t* reason) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (reason) *reason = static_cast<int32_t>(fsim::control::Reason::None);
    if (!world || !out) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_performance_profile: bad arguments");
    if (mode < 0 || mode >= static_cast<int32_t>(fsim::control::FlightMode::Count)) {
        if (reason) *reason = static_cast<int32_t>(fsim::control::Reason::InvalidParameter);
        return absent(FSIM_INVALID_ARGUMENT, "fsim_vehicle_performance_profile: not a flight mode");
    }
    fsim::control::PerformanceProfile& p = world->profile;
    const auto why = world->world.performanceProfile(id, static_cast<fsim::control::FlightMode>(mode), p);
    if (why != fsim::control::Reason::None) { // (a query's no: its reason, nothing logged)
        if (reason) *reason = static_cast<int32_t>(why);
        return absent(FSIM_INVALID_ARGUMENT, std::string("fsim_vehicle_performance_profile: ") + fsim::control::reasonName(why));
    }
    fsim_performance_profile r;
    fsim_performance_profile_init(&r);
    r.mode = static_cast<int32_t>(p.mode), r.energy = static_cast<int32_t>(p.energy);
    r.clean = p.clean ? 1 : 0, r.flaps_out = p.flapsOut ? 1 : 0, r.gear_down = p.gearDown ? 1 : 0;
    r.time_s = p.timeS, r.altitude_msl_m = p.altitudeMslM, r.weight_kg = p.weightKg, r.tas_ms = p.tasMs;
    r.min_altitude_msl_m = p.minAltitudeMslM, r.max_altitude_msl_m = p.maxAltitudeMslM;
    r.max_turn_rate_rad_s = p.maxTurnRateRadS, r.max_climb_rate_ms = p.maxClimbRateMs;
    auto points = [](const std::vector<fsim::control::ProfilePoint>& v, const fsim_profile_point*& to, uint32_t& n) {
        to = v.empty() ? nullptr : reinterpret_cast<const fsim_profile_point*>(v.data()), n = static_cast<uint32_t>(v.size());
    };
    auto accelerations = [](const std::vector<fsim::control::ProfileAcceleration>& v, const fsim_profile_acceleration*& to, uint32_t& n) {
        to = v.empty() ? nullptr : reinterpret_cast<const fsim_profile_acceleration*>(v.data()), n = static_cast<uint32_t>(v.size());
    };
    points(p.minAirspeed, r.min_airspeed, r.min_airspeed_count), points(p.maxAirspeed, r.max_airspeed, r.max_airspeed_count);
    points(p.bestEnduranceAirspeed, r.best_endurance_airspeed, r.best_endurance_airspeed_count);
    points(p.bestRangeAirspeed, r.best_range_airspeed, r.best_range_airspeed_count);
    accelerations(p.minAcceleration, r.min_acceleration, r.min_acceleration_count);
    accelerations(p.maxAcceleration, r.max_acceleration, r.max_acceleration_count);
    accelerations(p.maxDeceleration, r.max_deceleration, r.max_deceleration_count);
    r.excess_power = p.excessPower.empty() ? nullptr : reinterpret_cast<const fsim_profile_excess_power*>(p.excessPower.data());
    r.excess_power_count = static_cast<uint32_t>(p.excessPower.size());
    points(p.maxDescentRate, r.max_descent_rate, r.max_descent_rate_count), points(p.burn, r.burn, r.burn_count);
    r.max_orientation = p.maxOrientation.empty() ? nullptr : reinterpret_cast<const fsim_profile_orientation*>(p.maxOrientation.data());
    r.max_orientation_count = static_cast<uint32_t>(p.maxOrientation.size());
    r.max_orientation_rate = p.maxOrientationRate.empty() ? nullptr : reinterpret_cast<const fsim_profile_rates*>(p.maxOrientationRate.data());
    r.max_orientation_rate_count = static_cast<uint32_t>(p.maxOrientationRate.size());
    return copyOut(r, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

FSIM_API const char* fsim_requirement_kind_name(int kind) {
    return kind >= 0 && kind < static_cast<int>(fsim::control::RequirementKind::Count)
               ? fsim::control::requirementKindName(static_cast<fsim::control::RequirementKind>(kind))
               : "?";
}

FSIM_API const char* fsim_constraint_name(int constraint) {
    return constraint >= 0 && constraint < static_cast<int>(fsim::control::Constraint::Count)
               ? fsim::control::constraintName(static_cast<fsim::control::Constraint>(constraint))
               : "?";
}

FSIM_API void fsim_activity_progress_init(fsim_activity_progress* p) {
    if (!p) return;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    std::memset(p, 0, sizeof *p);
    p->struct_size = sizeof *p;
    p->percent = p->segment_percent = p->distance_to_go_m = p->time_to_go_s = p->cross_track_m = nan;
    p->course_rad = p->heading_rad = p->altitude_msl_m = p->speed_ms = p->speed_reference = nan;
    p->arrival_s = p->arrival_delta_s = nan;
}

FSIM_API int fsim_activity_get_progress(const fsim_world* world, fsim_activity_id activity, fsim_activity_progress* out) {
    FSIM_AGENT_ACTIVITY(world, activity, FSIM_NOT_ALLOWED);
    const auto* a = world ? world->world.activity(activity) : nullptr;
    if (!a) return FSIM_INVALID_ARGUMENT;
    const auto& g = a->progress;
    fsim_activity_progress p;
    fsim_activity_progress_init(&p);
    p.segment = g.segment, p.segments = g.segments, p.laps = g.laps, p.segment_id = g.segmentId;
    p.percent = g.percent, p.segment_percent = g.segmentPercent;
    p.distance_to_go_m = g.distanceToGoM, p.time_to_go_s = g.timeToGoS, p.cross_track_m = g.crossTrackM;
    p.course_rad = g.courseRad, p.heading_rad = g.headingRad, p.altitude_msl_m = g.altitudeMslM;
    p.speed_ms = g.speedMs, p.speed_reference = g.speedReference;
    fsim::control::ArrivalEstimate arrival; // (1.30: asked of its behaviour, apart from the record's progress)
    if (world->world.activityArrival(activity, arrival)) p.arrival_s = arrival.arrivalS, p.arrival_delta_s = arrival.deltaS;
    return copyOut(p, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

FSIM_API void fsim_commanded_state_init(fsim_commanded_state* c) {
    if (!c) return;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    std::memset(c, 0, sizeof *c);
    c->struct_size = sizeof *c;
    c->latitude_rad = c->longitude_rad = c->altitude_msl_m = c->heading_rad = c->turn_rate_rad_s = nan;
    c->airspeed_ms = c->vertical_speed_ms = c->north_ms = c->east_ms = c->roll_rad = c->pitch_rad = nan;
    c->load_factor_g = c->roll_rate_rad_s = c->pitch_rate_rad_s = c->yaw_rate_rad_s = c->throttle = nan;
    c->north_acceleration_ms2 = c->east_acceleration_ms2 = c->down_acceleration_ms2 = c->altitude_m = c->altitude_reference = nan;
}

FSIM_API int fsim_vehicle_commanded(const fsim_world* world, uint32_t id, fsim_commanded_state* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !world->world.controls(id)) return FSIM_INVALID_ARGUMENT;
    const fsim::control::VehicleCommandState s = world->world.commandState(id);
    fsim_commanded_state c;
    fsim_commanded_state_init(&c);
    c.top_level = static_cast<int32_t>(s.top);
    c.latitude_rad = s.latitudeRad, c.longitude_rad = s.longitudeRad, c.altitude_msl_m = s.altitudeMslM;
    c.heading_rad = s.headingRad, c.turn_rate_rad_s = s.turnRateRadS, c.airspeed_ms = s.airspeedMs;
    c.vertical_speed_ms = s.verticalSpeedMs, c.north_ms = s.northMs, c.east_ms = s.eastMs;
    c.roll_rad = s.rollRad, c.pitch_rad = s.pitchRad;
    c.load_factor_g = s.loadFactorG, c.roll_rate_rad_s = s.rollRateRadS, c.pitch_rate_rad_s = s.pitchRateRadS, c.yaw_rate_rad_s = s.yawRateRadS;
    c.throttle = s.throttle;
    c.north_acceleration_ms2 = s.northAccelerationMs2, c.east_acceleration_ms2 = s.eastAccelerationMs2, c.down_acceleration_ms2 = s.downAccelerationMs2;
    c.altitude_m = s.altitudeM, c.altitude_reference = s.altitudeReference;
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

FSIM_API int fsim_vehicle_capability_flight_mode(fsim_world* world, uint32_t id, uint32_t capability) {
    FSIM_AGENT_VEHICLE(world, id, -1);
    const auto* d = capabilityAt(world, id, capability);
    return d ? static_cast<int>(d->mode) : -1;
}

FSIM_API const char* fsim_flight_mode_name(int mode) {
    return mode >= 0 && mode < static_cast<int>(fsim::control::FlightMode::Count)
               ? fsim::control::flightModeName(static_cast<fsim::control::FlightMode>(mode))
               : "?";
}

// --- Support and availability (ABI 1.7) ------------------------------------------------------

FSIM_API void fsim_capability_status_init(fsim_capability_status* status) {
    if (!status) return;
    *status = fsim_capability_status{};
    status->struct_size = sizeof *status;
    status->next_available_s = std::numeric_limits<double>::quiet_NaN();
    status->description = "";
}

FSIM_API int fsim_vehicle_capability_status_info(const fsim_world* world, uint32_t id, const char* capability, fsim_capability_status* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !capability || !out) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_capability_status_info: bad arguments");
    const fsim::control::CapabilityStatus s = world->world.capabilityStatus(id, capability);
    fsim_capability_status c;
    fsim_capability_status_init(&c);
    c.availability = static_cast<int32_t>(s.availability);
    c.reason = static_cast<int32_t>(s.reason);
    c.range_count = s.rangeCount;
    c.reasons = s.reasons;
    c.associated = s.associated;
    c.next_available_s = s.nextAvailableS;
    c.description = s.description;
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

FSIM_API int fsim_vehicle_capability_limits(const fsim_world* world, uint32_t id, const char* capability, fsim_parameter_limit* out,
                                            uint32_t capacity, uint32_t* count) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    if (!world || !capability || !count || (capacity && !out)) return fail(FSIM_INVALID_ARGUMENT, "fsim_vehicle_capability_limits: bad arguments");
    const fsim::control::CapabilityStatus s = world->world.capabilityStatus(id, capability);
    *count = s.rangeCount;
    for (uint32_t i = 0; i < s.rangeCount && i < capacity; ++i)
        out[i] = fsim_parameter_limit{static_cast<uint32_t>(s.ranges[i].parameter), 0u, s.ranges[i].min, s.ranges[i].max};
    return FSIM_OK;
}

FSIM_API const char* fsim_availability_name(int availability) {
    return availability >= FSIM_AVAILABLE && availability <= FSIM_EXPENDED
               ? fsim::control::availabilityName(static_cast<fsim::control::Availability>(availability))
               : "?";
}

FSIM_API const char* fsim_reason_description(int reason) {
    return reason >= 0 && reason < static_cast<int>(fsim::control::Reason::Count) ? fsim::control::reasonDescription(static_cast<fsim::control::Reason>(reason))
                                                                                  : "";
}

FSIM_API int fsim_vehicle_capability_accepted(fsim_world* world, uint32_t id, uint32_t capability) {
    FSIM_AGENT_VEHICLE(world, id, 0);
    const auto* d = capabilityAt(world, id, capability);
    return d ? static_cast<int>(d->accepted) : -1;
}

FSIM_API const char* fsim_vehicle_capability_superseded(fsim_world* world, uint32_t id, uint32_t capability) {
    FSIM_AGENT_VEHICLE(world, id, "");
    const auto* d = capabilityAt(world, id, capability);
    return d ? world->intern(d->superseded) : nullptr;
}

FSIM_API void fsim_support_info_init(fsim_support_info* info) {
    if (!info) return;
    *info = fsim_support_info{};
    info->struct_size = sizeof *info;
    info->feature = info->capability = info->missing = info->evidence = "";
}

FSIM_API int fsim_vehicle_support(const fsim_world* world, uint32_t id, const char* feature, fsim_support_info* out) {
    FSIM_AGENT_VEHICLE(world, id, FSIM_NOT_ALLOWED);
    const fsim::control::SupportInfo* s = world && feature && out ? world->world.support(id, feature) : nullptr;
    if (!s) return fail(FSIM_INVALID_ARGUMENT, std::string("fsim_vehicle_support: no feature '") + (feature ? feature : "") + "' on vehicle " + std::to_string(id));
    fsim_support_info c;
    fsim_support_info_init(&c);
    c.support = static_cast<int32_t>(s->support);
    c.rules = s->rules;
    c.stage = s->stage;
    c.feature = s->feature;
    c.capability = s->capability;
    c.missing = s->missing;
    c.evidence = s->evidence;
    return copyOut(c, out) ? FSIM_OK : FSIM_INVALID_ARGUMENT;
}

FSIM_API uint32_t fsim_support_feature_count(void) { return static_cast<uint32_t>(fsim::control::supportFeatureCount()); }

FSIM_API const char* fsim_support_feature(uint32_t index) { return fsim::control::supportFeature(index); }

FSIM_API const char* fsim_support_name(int support) {
    return support >= FSIM_SUPPORTED && support <= FSIM_NOT_SUPPORTED ? fsim::control::supportName(static_cast<fsim::control::Support>(support)) : "?";
}

FSIM_API const char* fsim_rule_name(int rule) {
    return rule > 0 && rule < static_cast<int>(fsim::control::Rule::Count) ? fsim::control::ruleName(static_cast<fsim::control::Rule>(rule)) : "";
}

FSIM_API const char* fsim_rule_description(int rule) {
    return rule > 0 && rule < static_cast<int>(fsim::control::Rule::Count) ? fsim::control::ruleDescription(static_cast<fsim::control::Rule>(rule)) : "";
}

FSIM_API uint32_t fsim_command_field_count(int level) {
    switch (level) {
    case FSIM_LEVEL_ACTUATOR: return 8;
    case FSIM_LEVEL_ATTITUDE: return 6;
    case FSIM_LEVEL_ACCELERATION: return 4;
    case FSIM_LEVEL_VELOCITY: return 4;
    case FSIM_LEVEL_POSITION: return 5;
    default: return 0;
    }
}

FSIM_API uint32_t fsim_command_field_count_full(int level) {
    if (level < FSIM_LEVEL_ACTUATOR || level >= FSIM_LEVEL_BEHAVIOR) return 0;
    fsim::control::Command c;
    switch (level) {
    case FSIM_LEVEL_ACTUATOR: c = fsim::control::ActuatorCommand{}; break;
    case FSIM_LEVEL_ATTITUDE: c = fsim::control::AttitudeCommand{}; break;
    case FSIM_LEVEL_ACCELERATION: c = fsim::control::AccelerationCommand{}; break;
    case FSIM_LEVEL_VELOCITY: c = fsim::control::VelocityCommand{}; break;
    default: c = fsim::control::PositionCommand{}; break;
    }
    double* slots[fsim::control::kMaxCommandFields];
    return static_cast<uint32_t>(fsim::control::commandFields(c, slots));
}

FSIM_API int fsim_world_command_batch(fsim_world* world, int level, const uint32_t* ids, uint32_t count, const double* values, uint32_t stride) {
    FSIM_NOT_AGENT(world, FSIM_NOT_ALLOWED);
    const uint32_t fields = fsim_command_field_count(level);
    if (!world || !fields || (count && (!ids || !values)) || (stride && stride < fields))
        return fail(FSIM_INVALID_ARGUMENT, "fsim_world_command_batch: bad arguments (level " + std::to_string(level) + ")");
    const std::size_t step = stride ? stride : fields;
    int result = FSIM_OK;
    for (uint32_t i = 0; i < count; ++i) {
        const double* row = values + i * step;
        int r = FSIM_INVALID_ARGUMENT;
        switch (level) {
        case FSIM_LEVEL_ACTUATOR: r = fsim_vehicle_command_actuator(world, ids[i], reinterpret_cast<const fsim_actuator_command*>(row)); break;
        case FSIM_LEVEL_ATTITUDE: r = fsim_vehicle_command_attitude(world, ids[i], reinterpret_cast<const fsim_attitude_command*>(row)); break;
        case FSIM_LEVEL_ACCELERATION: r = fsim_vehicle_command_acceleration(world, ids[i], reinterpret_cast<const fsim_acceleration_command*>(row)); break;
        case FSIM_LEVEL_VELOCITY: r = fsim_vehicle_command_velocity(world, ids[i], reinterpret_cast<const fsim_velocity_command*>(row)); break;
        case FSIM_LEVEL_POSITION: r = fsim_vehicle_command_position(world, ids[i], reinterpret_cast<const fsim_position_command*>(row)); break;
        default: break;
        }
        if (r != FSIM_OK && result == FSIM_OK) result = r;
    }
    if (result != FSIM_OK) return fail(result, "fsim_world_command_batch: " + fsim::sdk::lastError());
    fsim::sdk::lastError().clear();
    return FSIM_OK;
}

} // extern "C"
