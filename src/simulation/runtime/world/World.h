#pragma once
#include "fsim/WeaponControls.h"
#include "simulation/mission_systems/weapon/WeaponLink.h"
#include "simulation/mission_systems/weapon/LaunchZone.h"
#include "simulation/mission_systems/weapon/NavigationV1.h"
#include "simulation/mission_systems/weapon/NavigationStrapdownV2.h"
#include "simulation/mission_systems/weapon/NavigationCaptureV2.h"
#include "simulation/mission_systems/components/interfaces/SeekerNavigationPoseV1.h"
#include "simulation/mission_systems/weapon/PulseManagerV1.h"

// The simulation session behind fsim::World (design 9.2): vehicles by name
// and type, lockstep stepping through the vehicle pool, control cascades and
// effects on the worker that owns each vehicle, the environment applied per
// step, the message fabric, and the shared-memory publisher for viewers.

#include "simulation/flight/AirframeIcing.h"
#include "simulation/flight/NegativeGFuelFeed.h"
#include "simulation/flight/PilotPhysiology.h"
#include "simulation/flight/PowerBusModel.h"
#include "simulation/flight/TurbineStallModel.h"
#include "simulation/communications/network/Comm.h"
#include "simulation/flight_control/Adapter.h"
#include "simulation/flight_control/CapabilityHost.h"
#include "simulation/flight_control/Catalog.h"
#include "simulation/flight_control/ControlStack.h"
#include "simulation/mission_systems/Host.h"
#include "simulation/mission_systems/damage/Destruction.h"
#include "simulation/mission_systems/damage/State.h"
#include "simulation/runtime/world/DebrisField.h"
#include "simulation/runtime/world/WorldGroundContact.h"
#include "simulation/runtime/world/WorldVehicleCollision.h"
#include "simulation/mission_systems/weapon/Guidance.h"
#include "simulation/mission_systems/weapon/MotionHistory.h"
#include "simulation/mission_systems/weapon/ContactFuze.h"
#include "simulation/mission_systems/weapon/FuzeDelay.h"
#include "simulation/mission_systems/weapon/CaptureEpoch.h"
#include "simulation/mission_systems/weapon/MaterialPoint.h"
#include "simulation/mission_systems/components/Profile.h"
#include "simulation/mission_systems/components/Bindings.h"
#include "simulation/mission_systems/components/Providers.h"
#include "simulation/mission_systems/components/interfaces/MeasuredGuidanceV2.h"
#include "simulation/mission_systems/weapon/FuzeAdapter.h"
#include "simulation/flight_control/OwnRotorPlant.h"
#include "simulation/mission_systems/weapon/PlantAdapter.h"
#include "simulation/mission_systems/damage/WarheadAdapter.h"
#include "simulation/mission_systems/countermeasure/Dispenser.h"
#include "simulation/mission_systems/rcs/Table.h"
#include "simulation/mission_systems/track/Fusion.h"
#include "simulation/flight_control/Features.h"
#include "simulation/communications/dms/Dms.h"
#include "simulation/runtime/services/MaCore.h"
#include "simulation/runtime/services/MaServiceBindings.h"
#include "simulation/runtime/stores/StoreFlightBinding.h"
#include "fsim/VehicleProfile.h"
#include "simulation/environment/Effect.h"
#include "simulation/environment/Carrier.h"
#include "fsim/EnvironmentState.h"
#include "fsim/Frames.h"
#include "fsim/InitialConditions.h"
#include "fsim/RefuelV1.h"
#include "fsim/Rng.h"
#include "contracts/simulation/WorldOptions.h"
#include "foundation/io/TerrainTiles.h"
#include "foundation/transport/Recording.h"
#include "foundation/transport/TacticalOverlaySegmentV1.h"
#include "foundation/transport/AvionicsShowcaseSegmentV1.h"
#include "foundation/transport/WorldPublisher.h"
#include "foundation/transport/WeaponDiagnosticsV1.h"
#include "foundation/transport/WeaponThermalBandV1.h"
#include "simulation/flight/GroundProvider.h"
#include "simulation/flight/VehiclePool.h"

#include <array>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <deque>
#include <optional>
#include <string>
#include <string_view>
#include <cstring>
#include <mutex>
#include <shared_mutex>
#include <thread>
#include <unordered_map>
#include <vector>

namespace fsim::sim {
class JsbsimModel;
class SurfaceUnitModel;
}
namespace fsim::effects {
class WindShearProfile;
}
namespace fsim::control {
struct PerformanceProfile; // fsim/PerformanceProfile.h
}
namespace fsim::ms::damage { struct SceneLiquidInputs; struct SceneLiquidOnlyWork; }
namespace fsim::ms::components { struct ThermalReticleResultV1; }

namespace fsim::ms::rf { struct PathOptions; }
namespace fsim::ms::refuel {
struct AircraftRefuelHardware;
}

namespace fsim::session {

class World;
struct LiquidMaterialDiagnostic;
struct LiquidMaterialDiagnosticState;
struct WorldDamageContinuation;
struct WorldDamageApplication;
struct LiquidMaterialDataset;
struct WeaponLinkAccess { std::mutex mutex;World* world=nullptr; };

struct VehicleSpec {
    std::string name;                   ///< unique in the world; empty = "<type>-<id>"
    std::string type = "jsbsim:c172x";  ///< "<flight model>:<aircraft>"; a bare aircraft name means JSBSim
    sim::InitialConditions initial;
    std::string model;                  ///< optional visual override for the viewer (glTF path)
    unsigned controlDivider = 1;        ///< run the control stack every N FDM steps
    /// Where its definition is (<dir>/<aircraft>/<aircraft>.xml); empty: found by its name (a piece's: its aircraft's
    /// pieces/, MS-7g)
    std::filesystem::path aircraftDir;
    /// Sections of the aircraft's profile to replace for this vehicle (those
    /// present(); docs/control-architecture.md, 7.4); null = the aircraft's own.
    std::shared_ptr<const control::VehicleProfile> profile;
};

struct VehicleInfo {
    std::uint32_t id = 0;
    std::string name, type, aircraft, model;
    sim::InitialConditions initial;
    bool alive = false;
    std::uint64_t generation = 0;
    ms::Role role = ms::Role::Aircraft; ///< a weapon in flight (ADR-30, MS-2): released by `launcher`
    std::uint32_t launcher = 0;
    double launchTimeS = 0.0;
};

/// A warhead going off (MS-7g's damage part): its store card's, where and how it moved (ECEF).
struct Detonation {
    std::string store;                    ///< its store card's id ("aim-120c")
    double positionEcef[3] = {0, 0, 0};   ///< the warhead's centre (m)
    double velocityEcef[3] = {0, 0, 0};   ///< the missile's (m/s)
    double axisEcef[3] = {1, 0, 0};       ///< its nose
    std::uint32_t weapon = 0;             ///< the weapon's vehicle (0: none in the world - a scripted one)
    double stepFraction = std::numeric_limits<double>::quiet_NaN(); ///< swept encounter fraction; NaN: current world state
};

class World final : public control::WorldView {
public:
    explicit World(const WorldOptions& options);
    ~World() override;
    World(const World&) = delete;
    World& operator=(const World&) = delete;
    /// Native source extension. Freeze a catalogue copy before any vehicle is
    /// created; later replacement cannot alter existing releases or Worlds.
    bool setPayloadProvidersV1(const ms::components::ProviderRegistryV1&,std::string& error);
    // Internal referee fixture only; not exposed by any SDK/Agent facade.
    void enableLiquidMaterialDiagnosticV1(bool);
    std::shared_ptr<const LiquidMaterialDiagnostic> liquidMaterialDiagnosticV1() const;

    // --- Vehicles ------------------------------------------------------------
    /// Create (load) a vehicle. Returns its id, or 0 on failure (logged).
    std::uint32_t createVehicle(const VehicleSpec& spec);
    bool removeVehicle(std::uint32_t id);
    /// Re-apply initial conditions (`ic` null = the spec's) and reset controls/effects. With `seed`, the vehicle's
    /// random stream (its effects', JSBSim's turbulence and sensor noise) restarts from it, as a new vehicle's does from
    /// the world's seed and its id - the world's seed gives a new vehicle's, to the bit; without, it goes on (design 7.2).
    bool resetVehicle(std::uint32_t id, const sim::InitialConditions* ic = nullptr, std::optional<std::uint64_t> seed = std::nullopt);
    bool alive(std::uint32_t id) const noexcept;
    const VehicleInfo* info(std::uint32_t id) const noexcept;
    std::uint32_t find(const std::string& name) const noexcept;
    std::vector<std::uint32_t> vehicleIds() const;
    std::size_t vehicleCount() const noexcept { return liveCount_; }

    // --- State ---------------------------------------------------------------
    const sim::VehicleState* vehicleState(std::uint32_t id) const noexcept override;
    const effects::SensedState* sensedState(std::uint32_t id) const noexcept;
    sim::FlightModel* model(std::uint32_t id) noexcept;
    const sim::ControlInputs* inputs(std::uint32_t id) const noexcept;

    // --- Control (design 9.3, docs/control-architecture.md) ---------------------
    /// What every existing entry point calls: an update of the vehicle's own
    /// activity at the same level, else a new one (10.7). False if the vehicle
    /// is unknown or the command rejected (a behaviour nobody registered, an
    /// axis an autopilot or override activity holds).
    bool command(std::uint32_t id, const control::Command& command);
    /// The per-step path as a controller's (an agent's: VecEnv's actions, ADR-31 AB-3) - a behaviour or a must fly naming
    /// another aircraft by its entity id refused to an agent's, as its NEW would be.
    bool command(std::uint32_t id, const control::Command& command, control::ControllerId controller);
    /// command() with its answer (the C ABI reports why a command was refused).
    control::CommandResult commandResult(std::uint32_t id, const control::Command& command);
    /// NEW: a command becomes an activity, or is rejected with a reason.
    control::CommandResult submit(std::uint32_t id, const control::Command& command, const control::CommandOptions& options = {});
    /// The same, its agent's checks made (overrides applied).
    control::CommandResult submitChecked(std::uint32_t id, const control::Command& command, const control::CommandOptions& options);
    /// NEW for a support effector the vehicle has (gear, flaps, brakes, speedbrake, pitch trim) or its engines' throttles.
    control::CommandResult submit(std::uint32_t id, const control::SupportCommand& command, const control::CommandOptions& options = {});
    /// NEW of a route (fsim.guidance.route) with its waypoints (docs/architecture/modules/simulation/vehicle-interface.md, 4.5), its loiter points'
    /// loiters (docs/architecture/modules/simulation/flight-autonomy.md, 4.31), its planned states (4.34), its paths (4.36), its branches (4.37) and its
    /// civil path terminators' data (4.38).
    control::CommandResult submit(std::uint32_t id, const control::RouteCommand& route, Span<const control::Waypoint> waypoints,
                                  const control::CommandOptions& options = {}, Span<const control::RouteLoiter> loiters = {},
                                  Span<const control::RouteState> states = {}, Span<const control::RoutePath> paths = {},
                                  Span<const control::RouteBranch> branches = {}, Span<const control::RouteTerminator> terminators = {});
    /// NEW of a curve (fsim.guidance.curve) with its segments (docs/architecture/modules/simulation/vehicle-interface.md, 4.7): Bezier segments, or as
    /// A-GRA's schema gives them (docs/architecture/modules/simulation/flight-autonomy.md, 4.26); its reference in a frame beside it, `shape` (4.27).
    control::CommandResult submit(std::uint32_t id, const control::CurveCommand& curve, Span<const control::BezierSegment> segments,
                                  const control::CommandOptions& options = {}, const control::CurveShape* shape = nullptr);
    control::CommandResult submit(std::uint32_t id, const control::CurveCommand& curve, Span<const control::NurbsSegment> segments,
                                  const control::CommandOptions& options = {}, const control::CurveShape* shape = nullptr);
    /// NEW of a pattern (fsim.guidance.pattern) with its shape (docs/architecture/modules/simulation/flight-autonomy.md, 4.23).
    /// NEW of a must fly with its zone given (docs/architecture/modules/simulation/flight-autonomy.md, 4.43): the zone checked and laid out as it is given.
    control::CommandResult submit(std::uint32_t id, const control::MustFlyCommand& mustFly, const control::OpZone& zone,
                                  const control::CommandOptions& options = {});
    /// NEW of a must fly with its corridor given (4.44): the line checked and laid out as it is given.
    control::CommandResult submit(std::uint32_t id, const control::MustFlyCommand& mustFly, const control::OpLine& line,
                                  const control::CommandOptions& options = {});
    /// NEW of a must fly with its volume given (4.45): the volume checked and laid out as it is given.
    control::CommandResult submit(std::uint32_t id, const control::MustFlyCommand& mustFly, const control::OpVolume& volume,
                                  const control::CommandOptions& options = {});
    control::CommandResult submit(std::uint32_t id, const control::PatternCommand& pattern, const control::PatternShape& shape,
                                  const control::CommandOptions& options = {});
    /// NEW of a marshall with its pattern's shape (docs/architecture/modules/simulation/flight-autonomy.md, 4.46; Marshalls.cpp): its slot chosen first - the
    /// altitude asked for, else the lowest of its stack clear of every other aircraft's marshall round the same point - then
    /// submitted as any NEW is; StackFull (index 3) where none is. Flown as its pattern, its stack beside it.
    control::CommandResult submit(std::uint32_t id, const control::MarshallCommand& marshall, const control::PatternShape& shape,
                                  const control::CommandOptions& options = {});
    /// NEW of a route intercept (docs/architecture/modules/simulation/flight-autonomy.md, 4.47; Intercepts.cpp): the vehicle's kept plan joined where its method
    /// chooses from where the aircraft is, and flown from there - the plan activated by it.
    control::CommandResult submit(std::uint32_t id, const control::InterceptCommand& intercept, const control::CommandOptions& options = {});
    /// Several NEWs at once (docs/architecture/modules/simulation/flight-autonomy.md, 4.8), made in order at
    /// this simulation time, each answered on its own; `details`, if given,
    /// gets each answer's details (commandDetails()) in the same order.
    std::vector<control::CommandResult> submitBatch(std::uint32_t id, Span<const control::BatchCommand> batch,
                                                    std::vector<control::CommandDetails>* details = nullptr);
    /// Everything the checks found for the vehicle's last NEW, validation or
    /// UPDATE (docs/architecture/modules/simulation/flight-autonomy.md, 4.8): every finding and every value
    /// flown other than asked. Null for an unknown vehicle.
    const control::CommandDetails* commandDetails(std::uint32_t id) const noexcept;
    /// UPDATE: a new setpoint for a live activity (the fast path).
    control::CommandResult update(control::ActivityId activity, const control::Command& setpoint);
    control::CommandResult update(control::ActivityId activity, const control::SupportCommand& setpoint);
    /// UPDATE of a route: new options (kHold keeps one) and waypoints with their loiters, states, paths, branches and
    /// terminators (none: those it has); flown afresh from its start.
    control::CommandResult update(control::ActivityId activity, const control::RouteCommand& route, Span<const control::Waypoint> waypoints,
                                  Span<const control::RouteLoiter> loiters = {}, Span<const control::RouteState> states = {},
                                  Span<const control::RoutePath> paths = {}, Span<const control::RouteBranch> branches = {},
                                  Span<const control::RouteTerminator> terminators = {});
    /// UPDATE of a curve: options, and segments appended (append 1) or a new curve.
    control::CommandResult update(control::ActivityId activity, const control::CurveCommand& curve, Span<const control::BezierSegment> segments,
                                  const control::CurveShape* shape = nullptr);
    control::CommandResult update(control::ActivityId activity, const control::CurveCommand& curve, Span<const control::NurbsSegment> segments,
                                  const control::CurveShape* shape = nullptr);
    /// UPDATE of a pattern with its shape: the fields given in either merged (kHold keeps one), flown afresh.
    control::CommandResult update(control::ActivityId activity, const control::PatternCommand& pattern, const control::PatternShape& shape);
    /// UPDATE of a marshall, with its pattern's shape or without: its slot chosen afresh where its stack moves (4.46). Its
    /// pattern takes an UPDATE through it alone (a PatternCommand's: wrong_command_type).
    control::CommandResult update(control::ActivityId activity, const control::MarshallCommand& marshall, const control::PatternShape& shape);
    control::CommandResult update(control::ActivityId activity, const control::MarshallCommand& marshall);
    /// A route intercept takes no UPDATE (4.47): not_updatable, a new one replacing it.
    control::CommandResult update(control::ActivityId activity, const control::InterceptCommand& intercept);
    /// UPDATE of a must fly with a zone given in place of its own (4.43), or a corridor (4.44).
    control::CommandResult update(control::ActivityId activity, const control::MustFlyCommand& mustFly, const control::OpZone& zone);
    control::CommandResult update(control::ActivityId activity, const control::MustFlyCommand& mustFly, const control::OpLine& line);
    control::CommandResult update(control::ActivityId activity, const control::MustFlyCommand& mustFly, const control::OpVolume& volume);
    /// CANCEL: the activity ends; its axes fly the vehicle default.
    control::CommandResult cancel(control::ActivityId activity);
    /// UPDATE and CANCEL declaring the caller's source, as a NEW's options do,
    /// and a policy's controller (docs/architecture/modules/simulation/vehicle-interface.md, 6.1;
    /// docs/architecture/modules/simulation/flight-autonomy.md, 4.12): under ControlMode::Granted a source
    /// below the activity's may not address it (AuthorityHeld, naming it), nor
    /// a controller another's. The calls above are the default policy's.
    control::CommandResult update(control::Caller caller, control::ActivityId activity, const control::Command& setpoint);
    control::CommandResult update(control::Caller caller, control::ActivityId activity, const control::SupportCommand& setpoint);
    control::CommandResult update(control::Caller caller, control::ActivityId activity, const control::RouteCommand& route,
                                  Span<const control::Waypoint> waypoints, Span<const control::RouteLoiter> loiters = {},
                                  Span<const control::RouteState> states = {}, Span<const control::RoutePath> paths = {},
                                  Span<const control::RouteBranch> branches = {}, Span<const control::RouteTerminator> terminators = {});
    control::CommandResult update(control::Caller caller, control::ActivityId activity, const control::CurveCommand& curve,
                                  Span<const control::BezierSegment> segments, const control::CurveShape* shape = nullptr);
    control::CommandResult update(control::Caller caller, control::ActivityId activity, const control::CurveCommand& curve,
                                  Span<const control::NurbsSegment> segments, const control::CurveShape* shape = nullptr);
    control::CommandResult update(control::Caller caller, control::ActivityId activity, const control::MustFlyCommand& mustFly,
                                  const control::OpZone& zone);
    control::CommandResult update(control::Caller caller, control::ActivityId activity, const control::MustFlyCommand& mustFly,
                                  const control::OpLine& line);
    control::CommandResult update(control::Caller caller, control::ActivityId activity, const control::MustFlyCommand& mustFly,
                                  const control::OpVolume& volume);
    control::CommandResult update(control::Caller caller, control::ActivityId activity, const control::PatternCommand& pattern,
                                  const control::PatternShape& shape);
    control::CommandResult update(control::Caller caller, control::ActivityId activity, const control::MarshallCommand& marshall,
                                  const control::PatternShape& shape);
    control::CommandResult update(control::Caller caller, control::ActivityId activity, const control::MarshallCommand& marshall);
    control::CommandResult update(control::Caller caller, control::ActivityId activity, const control::InterceptCommand& intercept);
    control::CommandResult cancel(control::Caller caller, control::ActivityId activity);
    /// An activity command (docs/architecture/modules/simulation/flight-autonomy.md, 4.10) - disable, enable,
    /// reset, delete, change its rank, unassign it - declaring the caller's
    /// source as UPDATE does; `rank` for ChangeRank.
    control::CommandResult activityCommand(control::Caller caller, control::ActivityId activity, control::ActivityCommand command,
                                           control::Rank rank = {});
    /// The operator's input to a route's conditional branch (docs/architecture/modules/simulation/flight-autonomy.md, 4.37): branch `branch` commanded, or
    /// no longer - declaring the caller's source as UPDATE does.
    control::CommandResult commandBranch(control::Caller caller, control::ActivityId activity, std::uint32_t branch, bool commanded = true);
    control::CommandResult commandBranch(control::ActivityId activity, std::uint32_t branch, bool commanded = true) {
        return commandBranch(control::Source::Policy, activity, branch, commanded);
    }
    // --- Flight tasks (docs/architecture/modules/simulation/flight-autonomy.md, 4.11): kept by id, flown on a task command ---
    control::Reason storeTask(std::uint32_t id, control::TaskId task, const control::Command& command, Span<const control::Waypoint> waypoints = {},
                              Span<const control::BezierSegment> segments = {}, control::TaskRepetition repetition = {},
                              const control::PatternShape* shape = nullptr);
    /// A task whose command is a batch item's - a route's waypoints, a curve's segments either way, a pattern's shape
    /// beside it (its options not kept: a task command gives them). InvalidParameter for a support command's.
    control::Reason storeTask(std::uint32_t id, control::TaskId task, const control::BatchCommand& command, control::TaskRepetition repetition = {});
    control::CommandResult commandTask(std::uint32_t id, control::TaskId task, const control::CommandOptions& options = {});
    control::CommandResult cancelTask(std::uint32_t id, control::TaskId task, control::Caller caller = {});
    control::Reason removeTask(std::uint32_t id, control::TaskId task);
    /// A task's status; empty for one not kept (or an unknown vehicle).
    std::optional<control::TaskStatus> taskStatus(std::uint32_t id, control::TaskId task);
    std::vector<control::TaskStatus> tasks(std::uint32_t id);
    // --- Route plans (docs/architecture/modules/simulation/flight-autonomy.md, 4.39): kept by id, taken through the plan activation states ---
    /// A plan published (A-GRA's MA_RoutePlanMT): taken where FA listens for its id (None: A-GRA's notification
    /// CONFIRMED); WrongPlanState where it does not; InvalidParameter for id 0 or malformed metadata.
    control::Reason publishPlan(std::uint32_t id, const control::RoutePlan& plan);
    /// A plan activation command (A-GRA's), answered at once: completed or failed, and the plan's state after it.
    control::PlanCommandResult planCommand(std::uint32_t id, control::PlanId plan, control::PlanCommand command,
                                           const control::CommandOptions& options = {});
    /// FA's own deactivation (VI 1.2.5.7), the platform's: a plan ready for activation or activated is Deactivated, its
    /// live activity canceled with `reason`, its execution Canceled.
    control::PlanCommandResult abortPlan(std::uint32_t id, control::PlanId plan, control::Reason reason = control::Reason::Restricted);
    /// Forget a plan: UnknownPlan; WrongPlanState while its activity is live.
    control::Reason removePlan(std::uint32_t id, control::PlanId plan);
    /// A plan's status; empty for one not kept (or an unknown vehicle).
    std::optional<control::PlanStatus> planStatus(std::uint32_t id, control::PlanId plan) const;
    /// Every plan kept, in the order they were first prepared for upload (A-GRA's query for identifiers only).
    std::vector<control::PlanStatus> plans(std::uint32_t id) const;
    /// A plan's content as uploaded last, its metadata with it; empty for one not kept, or not yet uploaded.
    std::optional<control::RoutePlan> plan(std::uint32_t id, control::PlanId plan) const;
    // FA's own plans and the airfields (docs/architecture/modules/simulation/flight-autonomy.md, 4.40): the platform's, read only to MA
    /// FA's own plan: kept Uploaded, in place of any plan by its id not flying. InvalidParameter, UnknownAirfield (a takeoff's
    /// or a landing's path naming an airfield or runway the vehicle does not keep), WrongPlanState, PlanStoreFull.
    control::Reason loadPlan(std::uint32_t id, const control::RoutePlan& plan);
    /// An airfield: kept in place of any by its id, its revision one more. InvalidParameter, PlanStoreFull.
    control::Reason loadAirfield(std::uint32_t id, const control::Airfield& airfield);
    /// Every airfield kept, as loaded (A-GRA's query for the airfields).
    std::vector<control::Airfield> airfields(std::uint32_t id) const;
    std::optional<control::Airfield> airfield(std::uint32_t id, control::AirfieldId airfield) const;
    /// A route plan validated without flying it (docs/architecture/modules/simulation/flight-autonomy.md, 4.41): its route checked as its NEW would be, in
    /// the weather given, from its origin, its verdict over its parts (a patch's). Kept or not; nothing is kept or flown.
    /// commandDetails(id) has its findings and adjustments.
    control::PlanValidationResult validatePlan(std::uint32_t id, const control::RoutePlan& plan, const control::PlanValidation& v = {});
    /// A kept plan's, as uploaded last: UnknownPlan; WrongPlanState before its first upload.
    control::PlanValidationResult validatePlan(std::uint32_t id, control::PlanId plan, const control::PlanValidation& v = {});
    // --- Reports (docs/architecture/modules/simulation/flight-autonomy.md, 4.12): what an activity flies, and where to ---
    /// What a live activity flies now, or waits to fly: its setpoint as
    /// updated, a route's waypoints, a curve's segments (appended ones too: its
    /// flyout curve). False for an activity not live.
    bool activitySetpoint(control::ActivityId activity, control::Setpoint& out) const;
    /// A live route's next point with a required time of arrival, as it estimates it now (docs/architecture/modules/simulation/flight-autonomy.md, 4.33):
    /// when it will arrive, and that against its window; false where it has none.
    bool activityArrival(control::ActivityId activity, control::ArrivalEstimate& out) const;
    /// A route intercept's status (4.47; A-GRA's MA_RoutePlanInterceptStatusType): false for any other activity.
    bool interceptStatus(control::ActivityId activity, control::InterceptStatus& out) const;
    /// Where a live activity flies to (A-GRA's ActualEndPoint): the point it
    /// flies to now, then those after it, `max` at most.
    std::vector<control::EndPoint> endPoints(control::ActivityId activity, std::size_t max = 16) const;
    /// What the vehicle is commanded (A-GRA's VehicleCommandState): the
    /// cascade's levels, the acceleration they command in north, east and
    /// down, the altitude as its mode commanded it. NaN fields for an unknown vehicle.
    control::VehicleCommandState commandState(std::uint32_t id) const;
    // --- The navigation report (docs/architecture/modules/simulation/flight-autonomy.md, 4.14; A-GRA's MA_NavigationReport) ---
    /// What the vehicle flies on, how much is left and for how long, its
    /// playtime to its recovery point and its contingency (Navigation.cpp).
    /// Energy::Unknown for an unknown vehicle, or one its flight model says
    /// nothing of.
    control::NavigationReport navigationReport(std::uint32_t id) const;
    /// Its recovery point and reserve: Reason::OutOfRange for a point off the
    /// Earth or a reserve outside [0, 1).
    control::Reason setNavigation(std::uint32_t id, const control::NavigationSettings& settings);
    control::NavigationSettings navigation(std::uint32_t id) const noexcept;
    // --- The terrain (docs/architecture/modules/simulation/flight-autonomy.md, 4.19; VI 1.2.6.9, A-GRA's elevation request) ---
    /// The ground's height above the WGS-84 ellipsoid at a place, as the
    /// physics has it; empty where it has no data (a terrain tile it cannot load).
    std::optional<double> terrainHeightM(double latitudeRad, double longitudeRad) const {
        return ground_->knownHeightAboveEllipsoidM(latitudeRad, longitudeRad);
    }
    // --- The barometric altimeter (docs/architecture/modules/simulation/flight-autonomy.md, 4.20; VI 1.2.6.5 and 1.2.6.8) ---
    /// The QNH a vehicle's altimeter is set to (A-GRA's QNH setting), Pa - what
    /// its barometric altitudes are read and flown at: applied (Reason::None),
    /// or OutOfRange outside 850 to 1,100 hPa (nothing changes); UnknownVehicle.
    /// Until set, the standard 1013.25 hPa: the altimeter reads pressure altitude.
    control::Reason setQnh(std::uint32_t id, double qnhPa);
    double qnh(std::uint32_t id) const noexcept; ///< NaN for an unknown vehicle
    /// What its altimeter reads now, and the air it reads it in (StateData;
    /// A-GRA's MA_AirDataType). NaN fields for an unknown vehicle.
    control::StateData stateData(std::uint32_t id) const;
    /// The world's air now (its environment's sea-level temperature and pressure).
    control::Air air() const noexcept { return control::Air{environment_.temperatureSeaLevelK, environment_.pressureSeaLevelPa}; }
    // --- Mission data's owners (ADR-31, AB-2c) -------------------------------------
    // Reference frames and operational geometry are each an owner's: 0, the range's common mission data - every MA reads
    // and names it, the range alone writes it - or a vehicle's, its MA's own, which no other vehicle sees. A vehicle
    // (`viewer`) sees its own, then the common: its own shadows a common one of the same id. The range (viewer 0) sees
    // the common. Each vehicle's commands name what it sees (its host's SessionView is its own).
    // --- Reference frames (docs/architecture/modules/simulation/flight-autonomy.md, 4.21; A-GRA's ReferenceFrame) ---
    /// A frame by id (A-GRA's ReferenceFrameID), the owner's: fixed, moving at a constant velocity from a time, or
    /// following a vehicle or a designation (AB-2b). 0: refused - a value not finite, a latitude off the Earth, an origin
    /// not one, an unknown vehicle; for a vehicle's own, one following another vehicle than itself or its designations.
    control::FrameId createFrame(const control::FrameSpec& spec, std::uint32_t owner = 0);
    bool removeFrame(control::FrameId id, std::uint32_t owner = 0);
    std::optional<control::FrameSpec> frame(control::FrameId id, std::uint32_t viewer = 0) const;
    /// A frame as it is at a time (NaN: now; simulation seconds, simTime()): a
    /// vehicle's from its state now, carried on at its velocity to another
    /// time. Empty for an unknown frame, or one whose vehicle is gone.
    std::optional<control::FramePose> framePose(control::FrameId id, double timeS = std::numeric_limits<double>::quiet_NaN(),
                                                std::uint32_t viewer = 0) const;
    /// Where a point in a frame is at a time (NaN: now).
    std::optional<control::GeoPoint> framePoint(control::FrameId id, const control::FrameOffset& offset,
                                                double timeS = std::numeric_limits<double>::quiet_NaN(), std::uint32_t viewer = 0) const;
    /// The frames a viewer sees, by id.
    std::vector<control::FrameId> frames(std::uint32_t viewer = 0) const;
    // --- Operational geometry (docs/architecture/modules/simulation/flight-autonomy.md, 4.42; A-GRA's OpPoint) ---
    /// An operational point, kept by its id in place of any by it, its revision one more (Geometry.cpp). InvalidParameter:
    /// id 0; neither a place nor a frame, or both; a latitude off the Earth, a value not finite, a code not one; a frame
    /// the world does not have, or offsets without one; an altitude reference without its altitude; a window of bearings
    /// given one way alone, or beyond half a turn.
    control::Reason setOpPoint(const control::OpPoint& point, std::uint32_t owner = 0);
    bool removeOpPoint(control::OpPointId id, std::uint32_t owner = 0);
    /// The operational points a viewer sees, by id.
    std::vector<control::OpPointId> opPoints(std::uint32_t viewer = 0) const;
    std::optional<control::OpPoint> opPoint(control::OpPointId id, std::uint32_t viewer = 0) const;
    /// An operational zone (4.43; A-GRA's OpZone), kept by its id in place of any by it, its revision one more; a moving one's
    /// time left out, now (Geometry.cpp). InvalidParameter for one A-GRA's schema would not take, or a frame the world does not
    /// have.
    control::Reason setOpZone(const control::OpZone& zone, std::uint32_t owner = 0);
    bool removeOpZone(control::OpZoneId id, std::uint32_t owner = 0);
    std::vector<control::OpZoneId> opZones(std::uint32_t viewer = 0) const;
    std::optional<control::OpZone> opZone(control::OpZoneId id, std::uint32_t viewer = 0) const;
    /// An operational line (4.44; A-GRA's OpLine), kept as a zone is (Geometry.cpp). InvalidParameter for one A-GRA's schema
    /// would not take, or a frame the world does not have.
    control::Reason setOpLine(const control::OpLine& line, std::uint32_t owner = 0);
    bool removeOpLine(control::OpLineId id, std::uint32_t owner = 0);
    std::vector<control::OpLineId> opLines(std::uint32_t viewer = 0) const;
    std::optional<control::OpLine> opLine(control::OpLineId id, std::uint32_t viewer = 0) const;
    /// An operational volume (4.45; A-GRA's OpVolume), kept as a zone is (Geometry.cpp). InvalidParameter for one A-GRA's schema
    /// would not take, or a frame the world does not have.
    control::Reason setOpVolume(const control::OpVolume& volume, std::uint32_t owner = 0);
    bool removeOpVolume(control::OpVolumeId id, std::uint32_t owner = 0);
    std::vector<control::OpVolumeId> opVolumes(std::uint32_t viewer = 0) const;
    std::optional<control::OpVolume> opVolume(control::OpVolumeId id, std::uint32_t viewer = 0) const;
    // --- The performance profile (docs/architecture/modules/simulation/flight-autonomy.md, 4.15; A-GRA's MA_FlightControlModesPerformanceProfileType) ---
    /// A flight mode's performance profile at the vehicle's condition now - HSA/CSA, waypoint or curve following -
    /// into `out`, its vectors reused (PerformanceProfile.cpp). InvalidParameter for another mode (A-GRA profiles
    /// those three), the support table's refusal for one the vehicle does not offer, UnknownVehicle.
    control::Reason performanceProfile(std::uint32_t id, control::FlightMode mode, control::PerformanceProfile& out);
    /// What flies a vehicle's primary axes nobody owns: the neutral actuator
    /// command (as always) or a hold of the heading, airspeed and height each
    /// had when it was let go. Reason::None if set.
    control::Reason setVehicleDefault(std::uint32_t id, control::VehicleDefault mode);
    control::VehicleDefault vehicleDefault(std::uint32_t id) const noexcept;
    /// Envelope protection (docs/control-architecture.md, 11): Limit by default
    /// for an aircraft with an envelope, else Off. Reason::None if set.
    control::Reason setProtection(std::uint32_t id, control::ProtectionMode mode);
    control::ProtectionMode protection(std::uint32_t id) const noexcept;
    /// What protection saw since the last call (each call starts a new count).
    control::EnvelopeStatus envelope(std::uint32_t id);
    /// A live or recently ended activity; null if unknown.
    const control::ActivityRecord* activity(control::ActivityId activity) const noexcept;
    /// A vehicle's live activities, then the ended ones it remembers, newest first.
    std::vector<control::ActivityRecord> activities(std::uint32_t id) const;
    /// What a vehicle offers (empty for an unknown vehicle).
    const std::vector<control::CapabilityDescriptor>& capabilities(std::uint32_t id);
    /// A capability's availability as a policy is answered (docs/architecture/modules/simulation/flight-autonomy.md,
    /// 4.1): for one the vehicle does not offer, Unavailable with NotSupported,
    /// NotImplemented or UnknownCapability.
    control::CapabilityStatus capabilityStatus(std::uint32_t id, std::string_view capability) const;
    /// Whether the vehicle's aircraft can do a public feature at all
    /// (docs/architecture/modules/simulation/flight-autonomy.md, 4.2), by its identifier or a behaviour's id;
    /// null for an unknown vehicle or feature.
    const control::SupportInfo* support(std::uint32_t id, std::string_view feature) const noexcept;
    /// Every public feature's support on the vehicle, in supportFeature()'s order; null for an unknown vehicle.
    const control::SupportTable* supportTable(std::uint32_t id) const noexcept;
    /// What the vehicle flies with: its aircraft's profile, with the spec's sections over it.
    const control::VehicleProfile* profile(std::uint32_t id) const noexcept;
    control::ControlStack* controls(std::uint32_t id) noexcept;
    const control::ControlStack* controls(std::uint32_t id) const noexcept;
    /// What the vehicle can do, as its guidance plans with it (docs/architecture/modules/simulation/vehicle-interface.md, 7.1): computed
    /// afresh first if its loops changed. Null for an unknown vehicle.
    const control::Performance* performance(std::uint32_t id) noexcept;

    // --- Authority and availability (docs/architecture/modules/simulation/vehicle-interface.md, 6 and 7.2) ---------
    /// Open (as ADR-26, the default) or Granted: a policy's NEW then needs a
    /// grant for its capability, and what the policy flies without one ends.
    /// NotAllowed, nothing changed, for a mode other than Granted on a platform with bound MA services (bindMaService).
    control::Reason setControlMode(std::uint32_t id, control::ControlMode mode);
    control::ControlMode controlMode(std::uint32_t id) const noexcept;
    /// A policy's controller asks for control of a capability (by id):
    /// Reason::None if granted; else NotAllowed, the reason it is unavailable,
    /// AuthorityHeld (another controller holds it), UnknownCapability. On a platform with bound MA services only a
    /// capability's bound owner is granted it: NotAllowed for every other controller, the default policy's included.
    control::Reason requestControl(std::uint32_t id, std::string_view capability, control::ControllerId controller = 0);
    /// A controller lets go: the grant ends, and its live activities of the
    /// capability end Canceled(Released). NotGranted for another's grant.
    control::Reason releaseControl(std::uint32_t id, std::string_view capability, control::ControllerId controller = 0);
    /// The platform takes it back: the grant ends, and the policy's live activities of it end Canceled(`reason`).
    control::Reason revokeControl(std::uint32_t id, std::string_view capability, control::Reason reason = control::Reason::Revoked);
    /// Whether the policy may request the capability; a grant for one no longer allowed is revoked.
    control::Reason setAllowed(std::uint32_t id, std::string_view capability, bool allowed);
    control::ControlStatus controlStatus(std::uint32_t id, std::string_view capability) const;
    /// A capability's precedence (docs/architecture/modules/simulation/flight-autonomy.md, 4.9; lower first, 0 until set): the platform's
    /// setting, by which two activities of one source contest axes before their ranks. UnknownCapability, or why
    /// the vehicle does not offer it.
    control::Reason setCapabilityPrecedence(std::uint32_t id, std::string_view capability, std::uint32_t precedence);
    std::uint32_t capabilityPrecedence(std::uint32_t id, std::string_view capability) const;
    /// The platform restricts a capability (or, Available, lifts it): a policy's NEW for it is refused with
    /// `reason`. The status reports the id it is about and when it is expected back (NaN: not known).
    control::Reason setAvailability(std::uint32_t id, std::string_view capability, control::Availability availability,
                                    control::Reason reason = control::Reason::Restricted, std::uint64_t associated = 0,
                                    double nextAvailableS = control::kUnknown);
    /// Counts every change to grants, what is allowed, the control mode, availability and the performance (6.3).
    std::uint32_t controlRevision(std::uint32_t id) noexcept;

    // --- Mission Systems (ADR-30, docs/architecture/modules/simulation/adr-30-mission-systems.md) ----------------------
    // Their grants and availability go through the calls above: a capability id
    // under "fsim.ms." is a Mission Systems capability's instance id.
    /// A vehicle's Mission Systems: its payloads, their capabilities and activities; null for an unknown vehicle.
    const ms::Host* missionSystems(std::uint32_t id) const noexcept;
    ms::CapabilityStatus missionCapabilityStatus(std::uint32_t id, std::string_view capability) const;
    ms::CommandResult submit(std::uint32_t id, const ms::StateCommand& command, const ms::CommandOptions& options = {});
    ms::CommandResult submit(std::uint32_t id, const ms::BitCommand& command, const ms::CommandOptions& options = {});
    /// Search with a radar (MS-4): the AMTI capability of its payload.
    ms::CommandResult submit(std::uint32_t id, const ms::AmtiCommand& command, const ms::CommandOptions& options = {});
    /// Task an electronic-attack or countermeasures payload (MS-9b / SIM-M05).
    ms::CommandResult submit(std::uint32_t id, const ms::PayloadTask& command, const ms::CommandOptions& options = {});
    /// Task an electronic-attack jammer in DRFM deception mode (additive V1).
    ms::CommandResult submit(std::uint32_t id, const ms::EaDeceptionCommandV1& command, const ms::CommandOptions& options = {});
    /// A payload's own reported numeric figures (e.g. jammer active/power/frequency/bandwidth/ERP).
    std::vector<ms::PayloadValue> payloadReport(std::uint32_t id, std::uint16_t payload) const;
    /// Current physiological pilot G-LOC / greyout / blackout / hypoxia telemetry for `id`.
    sim::PilotPhysiologyState pilotPhysiology(std::uint32_t id) const noexcept;
    /// Current structural airframe in-flight icing accretion & aerodynamic penalty telemetry for `id`.
    sim::AirframeIcingState airframeIcing(std::uint32_t id) const noexcept;
    /// Current negative-G / inverted-flight fuel collector & starvation telemetry for `id`.
    sim::NegativeGFuelState fuelFeedState(std::uint32_t id) const noexcept;
    /// Current turbine inlet-distortion compressor stall / flameout / windmill relight telemetry for `id`.
    sim::TurbineStallState turbineStallState(std::uint32_t id) const noexcept;
    /// Current MIL-STD-704F electrical bus & RAT hydraulic authority telemetry for `id`.
    sim::PowerBusState powerBusState(std::uint32_t id) const noexcept;
    /// A radar payload's picture (empty for an unknown vehicle or a payload that is not a radar).
    ms::RadarStatus radarStatus(std::uint32_t id, std::uint16_t payload) const noexcept;
    /// A radar payload's detections with serial >= `since` that it still keeps (its last 2048), oldest first.
    std::vector<ms::AmtiDetection> amtiDetections(std::uint32_t id, std::uint16_t payload, std::uint64_t since = 0) const;
    /// A radar payload's confirmed tracks (MS-5), predicted to now.
    std::vector<ms::AmtiTrack> amtiTracks(std::uint32_t id, std::uint16_t payload) const;
    std::vector<ms::FusedEntityV1> fusedTracksV1(std::uint32_t id) const;
    ms::FusionStatusV1 fusionStatusV1(std::uint32_t id) const;
    std::shared_ptr<WeaponLinkAccess> weaponLinkAccessV1();
    std::uint64_t weaponLinkInstanceV1() const noexcept {return weaponLinkInstance_;}
    ms::WeaponLinkCapabilityV1 weaponLinkCapabilityV1(std::uint32_t owner,std::uint32_t controller,std::uint32_t weapon) const;
    std::uint32_t designateFusedV1(std::uint32_t owner,std::uint64_t instance,std::uint64_t entity);
    std::vector<ms::FusedDesignationV1> fusedDesignationsV1(std::uint32_t owner) const;
    ms::WeaponAssessmentReceiptV1 assessWeaponV1(std::uint32_t owner,std::uint32_t controller,const ms::WeaponAssessmentRequestV1&);
    bool cancelWeaponAssessmentV1(std::uint32_t owner,std::uint32_t controller,std::uint64_t instance,std::uint32_t weapon,std::uint64_t assessment);
    ms::WeaponAssessmentStatusV1 weaponAssessmentStatusV1(std::uint32_t owner,std::uint32_t controller,std::uint32_t weapon,std::uint64_t assessment) const;
    std::vector<ms::WeaponFeedbackV1> weaponFeedbackV1(std::uint32_t owner,std::uint32_t controller,std::uint32_t weapon,std::uint64_t assessment,std::uint64_t since) const;
    /// What a payload's passive sensor holds (MS-9a: a warning receiver's emitters).
    std::vector<ms::Contact> contacts(std::uint32_t id, std::uint16_t payload) const;
    /// Read-only native Tactical & EMSO overlay snapshot (VIS-M14: radars, EA jammers, ESM CRLB, links, DLZ/LCOS/CCIP, swaths, extended propulsion).
    ipc::TacticalOverlayFrameV1 tacticalOverlayFrame() const;
    ms::CommandResult cancelMission(std::uint32_t id, control::Caller caller, ms::ActivityId activity);
    /// The platform fails a payload (a contingency), or repairs it (back to off).
    ms::Reason failPayload(std::uint32_t id, std::uint16_t payload, bool failed);
    // stores (MS-7): the inventory, loads (a scenario's), strike, consent, jettison
    std::vector<ms::StoreInfo> stores(std::uint32_t id) const;
    ms::Reason loadStore(std::uint32_t id, std::uint16_t payload, int station, const std::string& store, int count = 1,
                         double massKg = -1.0);
    ms::Reason loadLoadout(std::uint32_t id, const std::string& loadout);
    ms::CommandResult submit(std::uint32_t id, const ms::StrikeCommand& command, const ms::CommandOptions& options = {});
    ms::CommandResult submit(std::uint32_t id, const ms::JettisonCommand& command, const ms::CommandOptions& options = {});
    /// Release consent for a strike asking for it (the activity's vehicle is in its id).
    ms::Reason strikeConsent(ms::ActivityId activity, bool granted);
    std::optional<ms::StrikeStatus> strikeStatus(ms::ActivityId activity) const;
    /// The vehicle's whole mass as its flight model last worked it out (kg; its fuel and stores among it): a load shows
    /// after the next step. NaN if unknown.
    double massKg(std::uint32_t id) const;
    /// Where its CG is now from its model's origin (body axes x forward, y right, z down; m): what its picture is hung
    /// back by from its state's position. False: no such vehicle (out left alone).
    bool cgFromOriginBodyM(std::uint32_t id, double out[3]) const;

    // --- Weapons in flight and the radio path (ADR-30, MS-2) ------------------------
    /// Release a store from an aircraft: a new entity at its station, with its velocity, attitude and the
    /// ejection's push. 0 (logged) if the launcher is unknown or the store's model will not load.
    std::uint32_t launchWeapon(std::uint32_t launcher, const ms::WeaponLaunch& launch);
    /// (after each step) the stores the vehicles' store management released, flown as weapons (MS-7).
    void flyReleases();
    /// (before each step) each vehicle's station point masses set to the stores it carries, where they changed.
    void applyStoreMasses();
    /// Each aircraft's external tanks' fuel into its own tanks as they burn (before applyStoreMasses).
    void transferFuel();
    /// The weapons in flight (by id), then those that ended, newest first (the last 256).
    std::vector<ms::WeaponRecord> weapons() const;
    std::optional<ms::WeaponControlSnapshotV1> weaponControlsV1(std::uint32_t weapon) const;
    /// Internal referee observation of the actual scalar receiver, not an image
    /// or actor report. Borrowed until the next step/reset/destruction; no sample
    /// or clock advance. Null when the actual receiver has no capture.
    const ms::components::ThermalReticleResultV1* weaponReticleObservationV1(std::uint32_t weapon) const noexcept;
    /// Internal referee diagnostic only: actual controller read epoch, then
    /// the estimated navigation epoch consumed by that read. No SDK facade.
    std::optional<std::pair<double,double>> weaponNavigationControlEpochsV2(std::uint32_t weapon) const;
    ms::Reason dispense(std::uint32_t vehicle, bool flare);
    ms::CountermeasureInventory countermeasures(std::uint32_t vehicle) const;
    std::vector<ms::DecoyState> decoys() const;
    std::vector<ms::EngagementEvent> engagementEvents(std::uint64_t since = 0) const;
    ms::LaunchZone launchZone(std::uint32_t vehicle, const std::string& store, std::uint32_t target) const;
    ms::LaunchZoneV2 launchZoneV2(std::uint32_t vehicle, const std::string& store, std::uint32_t target) const;
    ms::LaunchZoneWezV1 launchZoneWezV1(std::uint32_t vehicle, const std::string& store, std::uint32_t target) const;
    std::uint32_t seekerTarget(std::uint32_t vehicle, const std::string& store) const;
    /// The radio path between two entities, over the world's ground (the physics terrain, else sea level).
    std::optional<ms::RadioPath> radioPath(std::uint32_t from, std::uint32_t to, const ms::RadioPathOptions& options) const;
    /// The radar cross section of `target` as `observer` sees it (MS-3): its type's table at the aspect between them.
    std::optional<ms::RadarCrossSection> radarCrossSection(std::uint32_t observer, std::uint32_t target, const ms::RcsQuery& query) const;
    /// An aircraft type's (or store's) RCS table: aircraft/<type>/rcs.bin, a stock aircraft's stand-in design's, or
    /// models/<type>.rcs.bin among the assets; null without one.
    std::shared_ptr<const ms::rcs::Table> rcsTable(const std::string& aircraft) const;

    // --- Effects ---------------------------------------------------------------
    bool addEffect(std::uint32_t id, std::unique_ptr<effects::Effect> effect);
    /// Give every vehicle (present and future) its own instance from `factory`.
    using EffectFactory = std::function<std::unique_ptr<effects::Effect>()>;
    void addEffectToAll(EffectFactory factory);
    void clearEffects(std::uint32_t id);

    // --- Environment, time, comm ---------------------------------------------
    const sim::EnvironmentState& environment() const noexcept override { return environment_; }
    bool navigation(std::uint32_t id, control::NavigationReport& out) const noexcept override;
    void setEnvironment(const sim::EnvironmentState& environment);
    double simTime() const noexcept override { return simTime_; }
    std::uint32_t vehicles(std::uint32_t* ids, std::uint32_t max) const noexcept override;
    double dt() const noexcept { return options_.dt; }
    int frameSkip() const noexcept { return options_.frameSkip; }
    comm::Network& network() noexcept { return network_; }
    const comm::Network& network() const noexcept { return network_; }
    Rng& rng() noexcept { return rng_; }

    // --- Systems, nets and the DMS (ADR-31, AB-4) -------------------------------
    /// C2 nodes' ids count from here: clear of the vehicles' and the designations'.
    static constexpr std::uint32_t kC2Nodes = 0x60000000u;
    /// A C2 node: a compute and communications node with a position (no flight model, no VI or MS). Its id, or 0 for a
    /// position that is not one.
    std::uint32_t createC2Node(const comm::C2NodeSpec& spec);
    bool removeC2Node(std::uint32_t id);
    const comm::C2NodeSpec* c2Node(std::uint32_t id) const noexcept;
    std::vector<std::uint32_t> c2Nodes() const;
    comm::NetId createNet(const comm::NetSpec& spec) { return dms_.createNet(spec); }
    /// Put a live vehicle or a C2 node on a net (false for anything else).
    bool joinNet(std::uint32_t entity, comm::NetId net);
    bool leaveNet(std::uint32_t entity, comm::NetId net) { return dms_.leave(entity, net); }
    /// Its SystemID (`want` 0: the next free) and tail number: 0 for another's id, or an entity that cannot have one.
    comm::SystemId assignSystem(std::uint32_t entity, comm::SystemId want, const std::string& tailNumber);
    Dms& dms() noexcept { return dms_; }
    const Dms& dms() const noexcept { return dms_; }
    /// The MA cores (AB-5): A-GRA's rules applied to what C2 sends each platform.
    MaCore& maCore() noexcept { return maCore_; }
    const MaCore& maCore() const noexcept { return maCore_; }
    /// A system's Data Dissemination Plan (AB-4b; the range's): false for an entity with no system yet.
    bool setDissemination(std::uint32_t entity, const comm::DisseminationPlan& plan) { return dms_.setPlan(entity, plan, simTime_); }
    /// A-GRA's native messages, built by the MA core from the platform's own reports (never an agent's bytes) and sent
    /// through its DMS: its position report (its own ship as its navigation reports it; a C2 node: where it is), its
    /// heartbeat, its radar's tracks (each its own entity report; `payload` 0xFFFF: every radar's). Published, or to
    /// `destinations`; the message numbers (none: refused, `why`).
    std::vector<std::uint64_t> publishNative(std::uint32_t entity, comm::Topic topic, std::uint16_t payload,
                                             const std::vector<comm::SystemId>& destinations, comm::DmsReason& why);

    // --- Agents (ADR-31, docs/architecture/design/agent-boundary.md) -------------------------------
    /// An agent the range made: an MA's decisions bound to one vehicle, commanding as a controller of its own.
    struct AgentRecord {
        std::uint32_t vehicle = 0;
        control::ControllerId controller = 0;
        std::string name;
        /// Its audit (AB-2d): each call it made, by its index (session::auditCall), and those refused it.
        std::vector<std::uint64_t> calls, refused;
    };
    /// Agents' controllers count from here: clear of the small numbers a program names its own controllers by.
    static constexpr control::ControllerId kAgentControllers = 0x40000000u;
    /// Make an agent for a live aircraft (not a weapon): its controller, or 0 for a vehicle that cannot have one.
    control::ControllerId mintAgent(std::uint32_t vehicle, const std::string& name);
    const std::vector<AgentRecord>& agents() const noexcept { return agents_; }

    // --- MA services (docs/sdk/mission-training.md, section 9) ----------------------
    /// Bind one MA service - one of a platform's agents, by the controller minted for it - to the command
    /// capabilities and the DMS sides it owns. The range's alone. False, `error` saying why, and nothing changed for:
    /// a controller this world did not mint or minted for another platform, a platform that is gone, a capability the
    /// platform does not offer for command, and anything another bound service already owns.
    ///
    /// A binding accepted, the platform is consistent with every binding made on it so far: it is under
    /// ControlMode::Granted, the existing mode in which only a grant's holder commands a capability, and stays there
    /// (setControlMode to another: NotAllowed); each capability's grant is its bound owner's or no one's, an unowned
    /// capability's no one's; and no live or waiting policy activity is a controller's that does not own its
    /// capability. What stood in the way before - another controller's grant, the default policy's among them, or a
    /// policy activity flown without one - is taken back by the platform's existing act: the grant revoked, that
    /// capability's policy activities ended Canceled(Revoked) - every controller's, the new owner's own among them: its
    /// activities go on under its grant only on a capability no other controller held or acted on.
    /// From then on only a capability's owner is granted it (requestControl by any other controller: NotAllowed); C2's
    /// control designation, a live override and a lost-communication plan go to the owners, and the DMS answers its
    /// ingress and egress owners alone. A capability the platform does not allow or cannot give when it is bound is
    /// its owner's to request later. A platform never bound is untouched.
    bool bindMaService(const MaServiceBinding& binding, std::string& error);
    const MaServiceBindings& maServices() const noexcept { return maServices_; }
    /// Count an agent's call in its audit (its record's index, the call's), refused or not.
    void audit(std::size_t record, std::uint16_t call, bool refused) {
        if (record >= agents_.size()) return;
        AgentRecord& a = agents_[record];
        if (a.calls.size() <= call) a.calls.resize(call + 1u), a.refused.resize(call + 1u);
        ++a.calls[call];
        if (refused) ++a.refused[call];
    }
    /// A refusal of a call already counted (its claims: AB-2d).
    void auditRefusal(std::size_t record, std::uint16_t call) {
        if (record >= agents_.size()) return;
        AgentRecord& a = agents_[record];
        if (a.refused.size() <= call) a.calls.resize(call + 1u), a.refused.resize(call + 1u);
        ++a.refused[call];
    }

    // --- Designations (ADR-31, AB-2b; A-GRA's target designation) ----------------
    /// A target named by a vehicle's own radar track: an id clear of the vehicles' (from kDesignations), which a
    /// behaviour's, a must fly's or a strike's target may be. A behaviour reading it each step reads the track's
    /// estimate as that step began - not the aircraft behind it - and nothing once the track is gone (it lapses).
    static constexpr std::uint32_t kDesignations = 0x80000000u;
    struct Designation {
        std::uint64_t fusedEntityV1=0;
        bool retiredV1=false;
        std::uint32_t id = 0;
        std::uint32_t owner = 0;   ///< the vehicle whose track it is
        std::uint16_t payload = 0; ///< its radar
        std::uint64_t track = 0;   ///< the radar's own numbering
        comm::SystemId source = comm::kNoSystem; ///< a network track's source system (AB-4b); 0: the owner's own radar
        bool valid = false;        ///< false once the track is gone, or undesignated
        sim::VehicleState estimate{}; ///< the track's estimate, as a vehicle's state (position, velocity, heading)
    };
    /// Designate one of a vehicle's radar tracks: its target id, or 0 for a track it does not hold now.
    std::uint32_t designate(std::uint32_t owner, std::uint16_t payload, std::uint64_t track);
    /// Designate a track its system received over a link (AB-4b: a network track - its source system's radar track),
    /// flown on its last report carried forward by its velocity; 0 for one its picture does not hold now.
    std::uint32_t designateLink(std::uint32_t owner, comm::SystemId source, std::uint16_t payload, std::uint64_t track);
    /// End a designation of the vehicle's own (false for one not its own, or ended).
    bool undesignate(std::uint32_t owner, std::uint32_t target);
    const Designation* designation(std::uint32_t target) const noexcept;
    /// A vehicle's designations, live and lapsed.
    std::vector<Designation> designations(std::uint32_t owner) const;
    /// A command from an agent's controller (simulation/runtime/services/AgentRules.h): on its own vehicle, naming no
    /// other aircraft by its entity id - a behaviour's target, a must fly's entity (L4). Reason::None for any other
    /// controller's.
    control::Reason agentRefusal(std::uint32_t vehicle, control::ControllerId controller, const control::Command* command,
                                 const control::MustFlyCommand* mustFly = nullptr) const;
    const std::string& name() const noexcept { return options_.name; }
    bool published() const noexcept { return publisher_ && publisher_->active(); }
    /// A recording is being written (ADR-31, AB-6: a file another process could read the truth from).
    bool recording() const noexcept { return recorder_.isOpen(); }
    /// Ask the viewers to follow a vehicle, as a tab to it would (each request once; the user's choice stands after it):
    /// false if it is not alive or the world is not published.
    bool focusViewer(std::uint32_t id) noexcept {
        if (!published() || !alive(id)) return false;
        publisher_->requestFocus(id);
        return true;
    }
    /// The elevation tiles used for physics when `terrain` is on (null otherwise).
    io::TerrainTiles* terrain() noexcept { return terrain_.get(); }

    // --- Stepping ------------------------------------------------------------
    /// Advance every vehicle by `n` world steps (frameSkip FDM steps each).
    void step(unsigned n = 1);
    std::uint64_t vehicleSteps() const noexcept { return vehicleSteps_; }
    std::uint64_t worldSteps() const noexcept { return worldSteps_; }
    /// Push the current state to viewers now, regardless of the publish interval.
    void publishNow();

    // --- MS-7g's damage part (docs/architecture/modules/simulation/adr-30-mission-systems.md, G3 - G7) ------------------------------------------------
    /// A warhead goes off: shared finite fields use actual captured material paths;
    /// external assess adapters retain kDamageReachM dispatch. Consequences include fuel's
    /// leaks and fires, an engine seized, a control channel stuck, the crew, the skin - drawn from each vehicle's own
    /// damage stream; the engagement's events that made (also kept for takeEngagementEvents).
    std::vector<ipc::EngagementEvent> detonate(const Detonation& detonation);
    /// Explicit internal diagnostic for causal captured-live-source execution.
    /// The legacy public/native detonate overload remains synchronous.
    std::vector<ipc::EngagementEvent> detonateCapturedV1(const Detonation& detonation);
    /// The engagement's events since last taken: the detonations' and, as the damaged aircraft fly on, their fires'
    /// rates and their sections' separations.
    std::vector<ipc::EngagementEvent> takeEngagementEvents();
    /// Internal diagnostic mapping for stream-event attribution. Capture while
    /// the entity is live; a removed/reused slot never resolves an old ID.
    std::optional<std::uint32_t> vehicleStreamSlot(std::uint32_t id) const noexcept;
    /// What a vehicle's damage is (null: none).
    const ms::damage::VehicleDamage* damage(std::uint32_t id) const noexcept;
    /// A piece that left a hit aircraft flies on as a vehicle of its own (role Debris; its type
    /// "debris:<aircraft>:<section>:<x>,<y>,<z>" - its aircraft's model, that section alone, drawn so far from its
    /// centre: G6) from its section's own flight model (hangar's aircraft/<type>/pieces/).
    static constexpr double kDamageReachM = 150.0;
    /// A section's root failed outright (a test's or a scenario's structural failure, as failPayload is a payload's):
    /// it leaves as a hit's would. False: no such vehicle, damage data or section, or it is gone already.
    bool separateSection(std::uint32_t id, const std::string& section);

    /// VIS-M11 destruction & lightweight rigid-body debris configuration (B-54, B-55, B-58).
    /// LegacyCompatible retains jsbsim:<piece> child vehicles for frozen SIM-M02/M03 tests while populating passive debris shards;
    /// LightweightDebris spawns zero jsbsim:<piece> vehicles and activates multi-tier catastrophic ullage/cook-off, belly-slide & water impacts.
    enum class DestructionModeV1 : std::uint8_t {
        LegacyCompatible = 0,
        LightweightDebris = 1,
    };
    void setDestructionModeV1(DestructionModeV1 mode) noexcept { destructionMode_ = mode; }
    DestructionModeV1 destructionModeV1() const noexcept { return destructionMode_; }
    void setImpactSurfaceV1(ms::damage::SurfaceKind surface) noexcept { impactSurfaceOverride_ = surface; }
    void clearImpactSurfaceV1() noexcept { impactSurfaceOverride_.reset(); }
    const DebrisField& debrisField() const noexcept { return debrisField_; }
    ipc::CombatVfxFrameV1 combatVfxFrame() const { return collectCombatVfxFrame(); }
    const ms::damage::VehicleDestructionState* destructionState(std::uint32_t id) const noexcept;

    // --- Ground/deck wheel friction, graded scrape & mid-air physical collision (Req #2 / #3) ---
    /// Register a pluggable moving flight-deck contact provider (e.g. a 6-DOF aircraft carrier deck).
    /// Pass nullptr to clear. Integrator binds Carrier's flight deck sampler here.
    void setDeckContactProvider(std::shared_ptr<const DeckContactProvider> provider) noexcept {
        deckContactProvider_ = std::move(provider);
    }
    const std::shared_ptr<const DeckContactProvider>& deckContactProvider() const noexcept {
        return deckContactProvider_;
    }
    /// Override contact surface kind (PavedRunway / CarrierDeck / UnpavedSoil / Rock / Water) for scenarios & tests.
    void setGroundSurfaceV1(ContactSurfaceKind surface) noexcept { groundSurfaceOverride_ = surface; }
    void clearGroundSurfaceV1() noexcept { groundSurfaceOverride_.reset(); }
    /// Read-only wheel spin-up, thermal smoke, and scrape contact telemetry for a live vehicle (null if unknown).
    const VehicleGroundContactState* groundContactState(std::uint32_t id) const noexcept;
    /// Chronological list of authoritative aircraft-to-aircraft mid-air physical collisions in this world.
    const std::vector<MidairCollisionRecord>& midairCollisions() const noexcept { return midairCollisions_; }

    // --- Dynamic 6-DOF sea-surface aircraft carrier fleet & deck physics (Req #1) ---
    effects::CarrierId addCarrier(const effects::CarrierSpec& spec);
    bool removeCarrier(effects::CarrierId id);
    bool carrierState(effects::CarrierId id, effects::CarrierState& out) const noexcept;
    std::vector<effects::CarrierState> carriers() const;
    std::vector<effects::CarrierVisualOverlayState> carrierOverlays() const;
    const std::shared_ptr<effects::CarrierFleet>& carrierFleet() const noexcept { return carriers_; }
    std::optional<effects::CarrierDeckTelemetry> carrierDeckTelemetry(std::uint32_t vehicleId) const;
    bool armCarrierCatapult(std::uint32_t vehicleId, int catIndex = 0, double targetEndAirspeedMs = 0.0);
    bool fireCarrierCatapult(std::uint32_t vehicleId);
    bool setCarrierHook(std::uint32_t vehicleId, bool deploy, bool immediate = false);
    bool releaseCarrierArrestment(std::uint32_t vehicleId);

    // --- Receiver aerial refueling probe / UARRSI slipway door & cockpit optical AAR visual cue ---
    bool setRefuelProbe(std::uint32_t vehicleId, bool deploy, bool immediate = false);
    double refuelProbePosition(std::uint32_t vehicleId) const noexcept;
    bool refuelProbeDamaged(std::uint32_t vehicleId) const noexcept;
    ms::RefuelVisualCueV1 refuelVisualCue(std::uint32_t vehicleId) const;

private:
    struct Entry {
        explicit Entry(effects::SensedState& sensedSlot, sim::VehicleState& slideSlot)
            : sensed(sensedSlot), slideState(slideSlot) {}
        ms::track::Fusion fusion;
        VehicleInfo info;
        std::size_t slot = 0;
        control::ControlStack stack;       ///< the control runtime
        control::CapabilityHost host;      ///< its contract layer (bound to `stack`)
        control::ActivityId commanded = 0; ///< the activity the last accepted command made or updated
        control::Level level = control::Level::Actuator; ///< as last published and recorded
        std::shared_ptr<const control::VehicleProfile> profile;
        std::shared_ptr<control::CapabilityCatalog> catalog; ///< its aircraft type's (or its own, with a profile of its own)
        std::shared_ptr<const control::SupportTable> support; ///< likewise: what it can do at all
        sim::PropertyHandle flapsPosition;                   ///< for flap activities that complete in position
        sim::PropertyHandle rollInertia;                     ///< live Ixx (slug*ft^2) for loaded roll-loop scheduling (B-22)
        sim::PropertyHandle pilotNz;                         ///< exact body-spine normal load factor Nz (-a_z/g, includes gear & TVC)
        sim::PropertyHandle aeroQbar;                        ///< live dynamic pressure qbar (psf) for airframe icing drag/lift forces
        /// Its body's angular accelerations (p, q, r dot), for its state data's orientation accelerations (StateData.cpp).
        std::array<sim::PropertyHandle, 3> angularAcceleration;
        sim::EffectorInputs effectors;                       ///< as last written to the flight model
        std::vector<std::unique_ptr<effects::Effect>> effects;
        effects::SensedState& sensed;
        struct PntCoupling {
            bool active = false;
            bool gnssDenied = false;
            double horizErrorM = 0.0;
            double vertErrorM = 0.0;
            double velErrorMs = 0.0;
            double driftAzRad = 0.0;
        } pntCoupling;
        Rng rng;
        sim::ControlInputs inputs;         ///< last inputs the cascade produced
        sim::VehicleState working;         ///< per-sub-step state for control/effects
        std::vector<ms::weapon::MotionSample> engagementPath; ///< worker-owned native samples for this step
        std::vector<sim::VehicleState> engagementStates; ///< same indices: pose/velocity at each native sample
        std::vector<std::optional<ms::damage::V3>> engagementCg; ///< same epochs: CG from fixed origin, body metres
        struct Matter {
            sim::RigidMassPropertiesV1 rigid;
            double pressurePa=0, temperatureK=0, densityKgM3=0;
            std::vector<std::optional<double>> tankFuelKg; ///< Actual native contents at this capture; null is unavailable.
        };
        struct EngagementMatterSlot {
            bool valid = false;
            Matter value;
        };
        std::vector<EngagementMatterSlot> engagementMatter; ///< reusable native mass/inertia/atmosphere buffers (0 allocs/step)
        std::size_t engagementMatterCount = 0;
        // Worker-owned property bindings; native values are still sampled at each boundary.
        mutable std::array<sim::PropertyHandle, 3> matterAtmosphere;
        mutable bool matterFuelBound=false;
        mutable std::vector<std::pair<std::size_t,sim::PropertyHandle>> matterFuelReads;
        std::shared_ptr<const LiquidMaterialDataset> liquidMaterials;
        ms::damage::V3 liquidOriginShiftBodyM;
        double engagementModelTimeS = 0; ///< model clock at the beginning of this World step
        unsigned controlDivider = 1;
        bool forceApplied = false;         ///< external force pushed last step (needs zeroing)
        bool windApplied = false;
        double rotorAirframeAcceleration[3] = {};
        double rotorAirframeTimeS = std::numeric_limits<double>::quiet_NaN();
        control::NavigationSettings navigation; ///< its recovery point and reserve
        ms::Host ms;                       ///< its Mission Systems (ADR-30)
        std::uint64_t missionSignature = ~0ull; ///< what its published Mission record shows (~0: not yet written)
        std::unique_ptr<ms::weapon::PulseManagerV1> pulseManagerV1;
        bool weaponEnded = false;          ///< a weapon whose end is recorded (MS-2)
        bool seekerActivated = false;      ///< active seeker rising-edge event already emitted once
        /// Its damage (MS-7g), its own stream for its chances, what it reads to fly the damage on
        std::unique_ptr<ms::damage::VehicleDamage> damage;
        std::optional<int> damageOwnedSection;
        Rng damageRng;
        struct DamageReads {
            std::array<PropertyHandle, 3> aero, total;
            PropertyHandle weight, qbar;
            std::vector<PropertyHandle> tanks;
        } damageReads;
        std::map<int, double> fireRates;   ///< each burning tank's leak as last recorded (kg/s)
        std::map<int, double> leakMistRates; ///< each un-ignited holed tank's fuel-mist leak as last recorded (kg/s)
        double wreckFireUntilS = 0.0;      ///< a ground strike's fire burns on until then (0: none)
        std::string wreckFireName;         ///< the component its Fire events name
        std::string engineFireComponent;   ///< engine component name for persistent in-flight engine-bay fire (VIS-M11b)
        double engineFireElapsedS = 0.0;   ///< elapsed seconds of in-flight engine-bay burn
        double fireBlowoffAccumS = 0.0;    ///< sustained high-IAS / low-O2 flame blow-off dwell (s)
        double fireEmberAccumS = 0.0;      ///< throttle accumulator for in-flight burning sparks/embers
        bool crewLost = false;             ///< its controls held where they were
        bool crewEjected = false;          ///< VIS-M11: pilot ejection already triggered once for this life
        double nominalExtentRmsM = 0.0;    ///< cached undamaged uniform bounding-volume RMS extent (m) for O(1) radar/IR queries
        double cachedExtentRmsM = 0.0;     ///< O(1) per-tick live attached-geometry RMS extent (recomputed only on detachment)
        std::size_t cachedExtentAttachedCount = ~static_cast<std::size_t>(0); ///< attached panel+component count for extent cache
        std::vector<std::string> cachedPayloadCapStrings; ///< static payload capability list strings for zero-alloc publishMission()
        const ms::damage::Airframe* cachedAirframe = nullptr; ///< cached immutable Airframe pointer (0 map lookups/tick)
        double cachedAirframeOriginRadiusM = 60.0;            ///< cached max panel corner radius from model origin (m)
        double overspeedQultPa = 0.0;                         ///< FAR 25.335 / MIL-A-8861 ultimate dive dynamic pressure q_ult (Pa)
        double overspeedCasTriggerMs = 1e9;                   ///< L1 fast-path CAS gate (< V_D) avoiding property reads in normal flight
        double lastPilotNzG = 1.0;                            ///< cached latest body-spine Nz from preStep (0 extra property reads in stepDamage)
        const ms::refuel::AircraftRefuelHardware* cachedRefuelHw = nullptr; ///< cached AAR hardware spec (0 scans/tick)
        bool fixedRefuelProbe = false;                        ///< cached fixed-probe flag (0 scans/tick)
        bool hasCargoChute = false;                           ///< cached cargo parachute flag for O(1) weapon skip
        std::shared_ptr<const ms::rcs::Table> cachedRcsTable;
        bool rcsTableResolved = false;
        const sim::SurfaceUnitModel* surfaceModel = nullptr;
        sim::JsbsimModel* jsbsimModel = nullptr;
        const sim::RigidMassSourceV1* rigidMassSource = nullptr; ///< cached RigidMassSourceV1 view (0 dynamic_cast/tick)
        bool hasGunPayload = false;                              ///< cached Family::Gun presence for O(1) gun step skip
        bool highBypassTurbofan = false;                         ///< high-BPR podded turbofan flag for ESDU 81009 OEI drag
        bool hadPositiveFuel = false;                            ///< true if aircraft initialized with > 1 kg fuel
        mutable bool hasIrStores = false;                        ///< cached IR store presence for O(1) on-rail skip
        mutable std::uint64_t irStoresRev = ~0ull;               ///< storeRevision at last hasIrStores check
        struct CachedEngineGeo {
            int engineIndex = -1;
            double centreBodyM[3] = {0.0, 0.0, 0.0};
            double inletAreaM2 = 0.65;
        };
        std::vector<CachedEngineGeo> cachedEngines;              ///< cold per-engine geometry (empty until read on OEI)
        sim::PowerBusState powerBus{};                           ///< live MIL-STD-704F main-bus / RAT / OEI engine state
        int crewSectionIndex = -1;
        std::uint64_t cachedStoreRcsRev = ~0ull;
        std::vector<std::shared_ptr<const ms::rcs::Table>> cachedStoreRcsTables;
        sim::PilotPhysiology pilot;        ///< physiological G-tolerance, AGSM stamina, hypoxia & G-LOC state
        sim::AirframeIcing icing;          ///< structural airframe icing accretion & Pitot blockage model
        sim::NegativeGFuelFeed fuelFeed;   ///< negative-G / inverted collector-tank fuel starvation model
        sim::TurbineStallModel turbineStall; ///< jet inlet-distortion compressor stall, flameout & windmill relight model
        std::uint8_t pilotEventMask = 0;   ///< bit0=entered G-LOC, bit1=recovered (flushed on main thread)
        ms::damage::VehicleDestructionState destruction;
        Rng destructionRng;
        VehicleGroundContactState groundContact;
        effects::CarrierDeckEffect* carrierDeckEffect = nullptr; ///< non-owning view into `effects` for CatapultArrested aircraft
        bool lastSyncedHookCmd = false;
        bool refuelProbeCommanded = false;
        bool refuelProbeExplicit = false;
        bool refuelProbeDamaged = false;
        bool inTankerWake = false;
        double refuelProbePos01 = 0.0; ///< Live hydraulic probe / UARRSI slipway door extension [0..1]
        Rng refuelVisualRng;
        double refuelVisualJitterM[3] = {0.0, 0.0, 0.0}; ///< Correlated optical tracking jitter (AR(1), m)
        std::deque<ms::RefuelVisualCueV1> refuelVisualHistory; ///< 0.16 s optical/neuromuscular transport lag buffer
        struct GroundContactCache {
            bool bound = false;
            int boundWheelCount = 0;
            sim::PropertyHandle cgIn[3];
            sim::PropertyHandle gearForceLbs[3];
            struct WheelHandles {
                sim::PropertyHandle xIn, yIn, zIn;
                sim::PropertyHandle wow;
                sim::PropertyHandle compVelFps;
                sim::PropertyHandle muStatic, muDynamic, muRolling;
                double baseMuStatic = -1.0;
                double baseMuDynamic = -1.0;
                double baseMuRolling = -1.0;
                double lastFricScale = 1.0;
                double lastRollScale = 1.0;
            };
            std::array<WheelHandles, sim::VehicleState::kMaxWheels> wheels;
            std::vector<AirframeExtremityProbe> probes;
            double gearDesignSinkMs = 4.5;
            double gearCollapseSinkMs = 9.5;
            double tirePressurePsi = 200.0;
            double extremityCrushM = 0.45;
            double massKgEstimate = 8000.0;
            double sizeScale = 1.0;
            double wreckHalfZ = 1.4;
            double lastHookSparkTimeS = -1.0;
        } groundContactCache;
        bool slidePoseActive = false;
        std::uint32_t slideWreckBodyId = 0;
        sim::VehicleState& slideState;
        double slidePositionEcef[3] = {};
        double impactCraterEcef[3] = {};
        double slideVelocityEcef[3] = {};
        double slideNormalEcef[3] = {};
        double slideSparkAccumS = 0.0;
        double slideMinBellyCgM = 1.55;
        double slideSizeScale = 1.0;
        double slideMassKg = 8500.0;
        effects::CarrierId wreckCarrierId = effects::kNoCarrier;
        bool wreckOnCarrierDeck = false;
        bool wreckPlungedOverboard = false;
        double wreckShipLocalPosM[3] = {};
        double wreckShipLocalVelMs[3] = {};
        double wreckShipLocalRot[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
        double lastCarrierBumpTimeS = -1e9;
        bool impactedHandled = false;
        ms::WeaponRecord origin;           ///< a weapon's: the store it was (MS-7; store, station, activity, target, jettisoned)
        std::uint32_t launchSeekerCue = 0; ///< actual on-rail observation, never a designation ID
        std::unique_ptr<ms::components::GuidanceProviderV1> guidance;
        std::unique_ptr<ms::components::SeekerProviderV1> seekerProvider;
        ms::components::SeekerResultV2 seekerResultV2;
        double guidanceDecisionTimeS=std::numeric_limits<double>::quiet_NaN();
        struct OnRailSeeker {
            const ms::StoreCard* card=nullptr;
            std::optional<ms::weapon::Spec> configuredSpec;
            std::shared_ptr<const ms::components::ProfileV1> profile;
            const ms::components::DescriptorV1* seekerDescriptor=nullptr;
            std::unique_ptr<ms::components::SeekerProviderV1> provider;
            ms::components::SeekerResultV2 result;
            std::vector<std::uint32_t> attributions;
            std::map<double,std::vector<std::uint32_t>> sceneAttributionsV3;
            double timeS=std::numeric_limits<double>::quiet_NaN();
            double startedTimeS=0;
        };
        mutable std::map<std::uint16_t,OnRailSeeker> onRailSeekers;
        std::map<double,std::vector<std::uint32_t>> seekerAttributionsV3;
        std::shared_ptr<const ms::components::ProfileV1> payloadProfile;
        std::unique_ptr<ms::weapon::FuzeAdapter> fuzeAdapter;
        std::unique_ptr<ms::damage::WarheadAdapter> warheadAdapter;
        ms::weapon::PlantAdapterV1 plantAdapter;
        ms::components::PlantProvidersV1 plantProviders;
        std::array<std::array<PropertyHandle,3>,5> plantMetadata;
        std::optional<ms::damage::V3> contactNoseFromOriginBodyM; ///< immutable authored point tip; absent: unavailable
        std::optional<ms::damage::V3> burstFromOriginBodyM, fuzeFromOriginBodyM;
        bool fixedBurstRequired=false;
        ms::weapon::ContactFuzeState contactFuze; ///< one contact-initiation channel per actual release
        ms::weapon::FuzeTurnStateV1 fuzeTurn;
        // Explicit time-armed proximity sensing has a separate captured history
        // for each actual scene object; main-seeker association is not authority.
        std::map<std::pair<std::uint32_t,std::uint64_t>,ms::weapon::FuzeTurnStateV1> proximityTurnsV1;
        ms::weapon::FuzeDelayStateV1 fuzeDelay;
        double fuzeAgeBoundaryS=0; ///< contiguous captured release-age boundary, independent of clock subtraction
        bool terrainContactEnabled=false; ///< explicit validated STRUCTURE-contact sensor; absent is legacy identity
        std::optional<ms::weapon::MaterialPointSample> arrestedBurst; ///< actual ground-contact station retained for a delayed fuze
        std::optional<double> groundBurstAgeS; ///< target-independent terrain contact delay; separate from target-scoped proximity delay
        ms::weapon::CaptureEpochV1 engagementCaptureEpoch;
        double guidanceDemand[3] = {0, 0, 0}; ///< ECEF specific acceleration, never applied as a force
        struct FinControlReads {
            PropertyHandle version, qbar, area, diameter, span, referenceVersion, aeroReferenceX, lag, normalizationVersion, actuatorVersion, channelRate, finCount;
            std::array<PropertyHandle, 3> inertia, limits;
            std::array<PropertyHandle, 3> lowerStops, upperStops;
            std::vector<PropertyHandle> finRates;
            std::size_t passiveFinCountV1=0;
            std::array<PropertyHandle, 12> derivatives;
            std::array<PropertyHandle, 3> aeroForce, aeroMoment;
            PropertyHandle totalAxialForce; ///< configured V1 incidence kinematics: native non-gravity Fx
            PropertyHandle vectorVersion,vectorLimit,vectorRate,vectorPitchGain,vectorYawGain,vectorExitX;
            PropertyHandle vectorPitch,vectorYaw;
            std::array<PropertyHandle,3> propulsionForce,propulsionMoment;
            struct OperatingFin {
                PropertyHandle actual,minimum,maximum,rate;
                std::array<PropertyHandle,3> mixer,failure;
                std::vector<PropertyHandle> angles;
                std::vector<std::array<PropertyHandle,6>> loads;
            };
            PropertyHandle operatingVersion,operatingSubsteps;
            std::array<PropertyHandle,3> operatingInput,operatingLag,operatingChannel;
            std::array<std::array<PropertyHandle,3>,3> operatingFailure;
            std::vector<OperatingFin> operatingFins;
        } finControl;
        struct FinTelemetryReads {
            bool bound=false;
            PropertyHandle version, count;
            std::vector<std::array<PropertyHandle,10>> fins;
        };
        mutable FinTelemetryReads finTelemetry;
        bool finControllerAvailable=false;
        std::array<double,3> finDemandBodyMs2{};
        mutable bool diagnosticPropertiesBoundV1=false;
        mutable std::map<std::string,PropertyHandle> diagnosticPropertiesV1;
        double finControllerTimeS=std::numeric_limits<double>::quiet_NaN();
        double finNavigationTimeS=std::numeric_limits<double>::quiet_NaN();
        std::unique_ptr<ms::countermeasure::Dispenser> dispenser;
        StoreFlightBinding storeFlight;
    };
    /// Counts the steps: a vehicle's host is told its weight every eighth, and the step after its stores change.
    unsigned loadTick_ = 0;
    /// What a vehicle may still take on before its maximum take-off weight, kg (infinite: its profile declares none):
    /// that limit less what it weighs now - its flight model's mass at the last step, and what its stations have
    /// taken on or lost since.
    double weightRoomKg(Entry& e);

    /// What the control cascades see of other vehicles during a step: each
    /// one's state as the step began (Control.h, WorldView), whichever worker
    /// steps which vehicle and however far it has got.
    class StepView final : public control::WorldView, public control::OwnRotorPlantView {
    public:
        explicit StepView(const World& world) noexcept : world_(world) {}
        const sim::VehicleState* vehicleState(std::uint32_t id) const noexcept override;
        double simTime() const noexcept override { return world_.simTime_; }
        const sim::EnvironmentState& environment() const noexcept override { return world_.environment_; }
        std::uint32_t vehicles(std::uint32_t* ids, std::uint32_t max) const noexcept override { return world_.vehicles(ids, max); }
        /// Its own report, for the vehicle whose control update asks (4.37: a route's branch).
        bool navigation(std::uint32_t id, control::NavigationReport& out) const noexcept override { return world_.navigation(id, out); }
        bool ownRotorPlantV1(std::uint32_t id,control::OwnRotorPlant& out) const noexcept override {
            const auto& context=control::ownRotorPlantContextV1;
            if(context.owner!=this || context.vehicle!=id || !context.snapshot.available)return false;
            out=context.snapshot;return true;
        }


    private:
        const World& world_;
    };
    /// What the vehicles' hosts ask of the world when they check a command
    /// (docs/architecture/modules/simulation/flight-autonomy.md, 4.18, 4.19): the energy on board, the
    /// ground's height. Asked at a NEW or an UPDATE, never while stepping.
    class Answers final : public control::SessionView {
    public:
        explicit Answers(const World& world, std::uint32_t vehicle = 0) noexcept : world_(world), vehicle_(vehicle) {}
        control::EnergyNow energyNow(std::uint32_t id) const override;
        double groundM(double latitudeRad, double longitudeRad) const override { return world_.ground_->pointHeightAboveEllipsoidM(latitudeRad, longitudeRad); }
        double groundResolutionM() const override { return world_.ground_->resolutionM(); }
        double utcSeconds() const override { return world_.environment_.epochUtcSeconds + world_.simTime_; }
        double simTimeS() const override { return world_.simTime_; }
        bool frame(control::FrameId id, control::FrameSpec& spec, control::FramePose& now) const override;
        bool opPoint(control::OpPointId id, control::OpPoint& out) const override;
        const control::OpZone* opZone(control::OpZoneId id) const override;
        const control::OpLine* opLine(control::OpLineId id) const override;
        const control::OpVolume* opVolume(control::OpVolumeId id) const override;

    private:
        const World& world_;
        std::uint32_t vehicle_; ///< whose mission data it sees (AB-2c): its own, then the common
    };

    Entry* entry(std::uint32_t id) noexcept;
    std::uint32_t createVehicleChecked(const VehicleSpec&,const std::function<bool(sim::FlightModel&)>&,
        std::unique_ptr<sim::FlightModel> preloaded=nullptr);
    std::uint32_t launchWeaponChecked(std::uint32_t,const ms::WeaponLaunch&,const std::function<bool(sim::FlightModel&)>&,
        std::unique_ptr<sim::FlightModel> preloaded=nullptr, std::uint32_t targetId = 0);
    bool buildWeaponLaunchSpec(const Entry& from,const ms::WeaponLaunch& launch,VehicleSpec& outSpec,
                               std::uint32_t targetId = 0) const;
    /// After a binding was recorded: the platform's grants and policy activities made the bindings' (bindMaService).
    void settleMaOwnership(Entry& e, std::uint32_t platform, control::ControllerId bound);
    const Entry* entry(std::uint32_t id) const noexcept;
    /// A marshall's slot (4.46; Marshalls.cpp): into `m`'s altitude - the one asked for, clear of the others, or the lowest of
    /// its stack clear of every other aircraft's live or waiting marshall round the same point - else StackFull.
    control::Reason slotMarshall(const Entry& e, control::MarshallCommand& m) const;
    /// A marshall's UPDATE: its slot chosen afresh where its stack moves or a slot is asked for, then the host's.
    control::CommandResult updateMarshall(control::Caller caller, control::ActivityId activity, const control::MarshallCommand& marshall,
                                          const control::PatternShape* shape);
    void preStep(std::size_t slot, int subStep, sim::FlightModel& model, sim::ControlInputs& inputs);
    bool stepDeadEnginePowerBusAndAero(Entry& e, sim::FlightModel& model, bool anyEngDmg, bool flamedOut, bool fuelDry,
                                       double push[3], double turn[3]) noexcept;
    void applyEnvironment(sim::FlightModel& model) const;
    /// Populate ITU-R P.838-3 rain parameters from live EnvironmentState::precipitation (exact no-op when clear).
    void applyEnvironmentRain(ms::rf::PathOptions& po) const noexcept;
    void levelChanged(Entry& e);
    void publishVehicle(const Entry& e);
    static bool parseType(const std::string& type, std::string& family, std::string& aircraft);

    WorldOptions options_;
    std::filesystem::path jsbsimRoot_;
    std::shared_ptr<sim::GroundProvider> baseGround_;         ///< ocean/DEM terrain WITHOUT moving carriers (for DebrisField Jolt)
    std::shared_ptr<sim::GroundProvider> ground_;
    std::shared_ptr<io::TerrainTiles> terrain_;              ///< set when options.terrain (baseGround_ aliases it)
    std::unique_ptr<sim::VehiclePool> pool_;
    // Address-stable per-slot storage (never freed or reallocated while World lives)
    // so zero-copy SDK buffers (fsim_vehicle_sensed_ptr / fsim_vehicle_state_ptr)
    // cannot dangle after removeVehicle() or new vehicle spawns.
    std::deque<effects::SensedState> sensedStates_;
    std::deque<sim::VehicleState> slideStates_;
    std::vector<std::unique_ptr<Entry>> entries_;               ///< by slot (null when never used)
    std::unordered_map<std::uint32_t, std::size_t> idToSlot_;
    std::vector<std::size_t> freeSlots_;
    std::vector<std::string> slotAircraft_;                     ///< loaded aircraft per slot (for reuse)
    /// Each loaded aircraft's profile (JSBSim properties under fsim/), read on its first load.
    std::unordered_map<std::string, std::shared_ptr<const control::VehicleProfile>> profiles_;
    /// What each aircraft type offers, from its profile through its adapter.
    std::unordered_map<std::string, std::shared_ptr<control::CapabilityCatalog>> catalogs_;
    /// What each aircraft type can do at all (docs/architecture/modules/simulation/flight-autonomy.md, 4.2).
    std::unordered_map<std::string, std::shared_ptr<const control::SupportTable>> supports_;
    /// What each aircraft type carries (ADR-30: aircraft/<type>/payloads.json); null without a fit.
    std::unordered_map<std::string, std::shared_ptr<const ms::Fit>> fits_;
    /// Each aircraft type's damage data (MS-7g: hangar's <type>.damage.json beside its definition; none: it takes none)
    std::unordered_map<std::string, std::shared_ptr<const ms::damage::Airframe>> airframes_;
    std::unordered_map<std::string,std::shared_ptr<const LiquidMaterialDataset>> liquidMaterials_;
    std::unordered_map<std::string,std::string> liquidMaterialErrors_;
    std::map<std::string, std::shared_ptr<const ms::StoreCard>> storeCards_; ///< the store library, read when first needed
    mutable std::unordered_map<std::string, std::shared_ptr<const ms::weapon::LaunchZoneTableV1>> launchZoneTables_;
    std::shared_ptr<const ms::weapon::LaunchZoneTableV1> launchZoneTable(const ms::StoreCard& card) const;
    ms::components::BindingsV1 payloadBindings_;
    ms::components::ProviderRegistryV1 payloadProviders_=ms::components::builtInProvidersV1();
    std::shared_ptr<const ms::components::ProfileV1> payloadProfile(
        const ms::StoreCard&,std::string& error) const;
    bool bindPayloadProfile(std::shared_ptr<const ms::StoreCard>,const std::filesystem::path&,std::string& error);
    std::optional<ms::weapon::Spec> configuredWeaponSpec(const ms::StoreCard&,std::string& error) const;
    static ms::weapon::NativePlantIdentityV1 nativePlantIdentity(const Entry&);
    static ms::weapon::NativePlantIdentityV1 nativePlantIdentity(sim::FlightModel&,const ms::weapon::PlantAdapterV1&);
    std::vector<ipc::EngagementEvent> engagement_;                           ///< events not yet taken
    std::unordered_map<std::string, std::filesystem::path> aircraftDirs_; ///< each aircraft type's definition's directory
    /// One vehicle's station masses as its stores now are (applyStoreMasses's, at once).
    void applyStoreMasses(Entry& e);
    /// What a parting section takes off its aircraft (MS-7g): the aircraft as it was, where its CG was from its model's
    /// origin (body axes, m), its tanks' fuel (kg), each station's stores (number, kg).
    struct Parting {
        sim::VehicleState before;
        double cgFromOrigin[3] = {0.0, 0.0, 0.0};
        double fuelKg = 0.0;
        std::vector<std::pair<int, double>> stations;
        double pushBody[3] = {0.0, 0.0, 0.0}; ///< what it leaves its aircraft with (m/s, body axes): the break's spring, a hit's push
    };
    /// What a hit gave a section that it breaks off: the impulse on the section's own panels (N s, body axes) and the
    /// velocity the whole aircraft took from the hit (m/s) - the section leaves with the difference.
    struct Thrown {
        double impulseBody[3] = {0.0, 0.0, 0.0};
        double sharedBody[3] = {0.0, 0.0, 0.0};
        double sharedAngularBody[3] = {0.0, 0.0, 0.0};
        std::optional<ms::damage::V3> sharedCgFromOriginBodyM;
    };
    void separatedAt(Entry& e, int section, const sim::VehicleState* as, const Thrown* thrown,
                     std::vector<ipc::EngagementEvent>* events, bool forceBurning = false);
    std::uint32_t launchPiece(Entry& from, int section, const Parting& part);
    void stepDamage();
    bool pendingDetonationEffects() const noexcept;
    void advanceDetonationEffects();
    std::shared_ptr<WorldDamageContinuation> damageContinuation_;
    void prepareEngagements();
    void applyWeaponPulseV1(Entry&,sim::FlightModel&,double nativeNowS);
    void bindWeaponLinkV1(Entry&,const Entry&,const ms::StoreCard&,const ms::weapon::Spec&);
    void prepareWeaponLinksV1();
    bool resolveFusedWeaponTargetV1(std::uint32_t,std::uint32_t,sim::VehicleState&) const;
    void sampleWeaponLinkV1(const Entry&,bool terminal=false);
    void finishWeaponLinksV1();
    void advanceWeaponNavigationV1();
    void advanceWeaponNavigationBoundaryV2();
    bool advanceWeaponNavigationReadV2(Entry&,const sim::VehicleState&,double,bool);
    sim::NativeStepObserverV1 weaponNavigationObserverV2(Entry&,sim::FlightModel&,double);
    std::optional<ms::FusedEntityV1> fusedWeaponInputV1(std::uint32_t owner,std::uint32_t target) const;
    ms::weapon::WeaponLinkPathV1 weaponLinkPathV1(const Entry&,const Entry&,const ms::WeaponLinkProfileV1&) const;
    bool resolveWeaponTarget(std::uint32_t launcher, std::uint32_t target, sim::VehicleState& out) const;
    ms::Reason weaponLaunchEligibility(const Entry& launcher, std::uint16_t store, std::uint32_t target) const;
    struct ThermalSnapshotV1;
    std::uint32_t onRailSeekerObservation(const Entry& launcher, const ms::StoreCard& card, std::uint16_t store) const;
    const Entry::OnRailSeeker* sampleOnRailSeeker(const Entry&,const ms::StoreCard&,std::uint16_t) const;
    void evaluateOnRailSeekerV1(const Entry& launcher,std::uint16_t store,Entry::OnRailSeeker& cached,
        const std::vector<ms::countermeasure::Dispenser*>& activeDispensers,
        const std::vector<ThermalSnapshotV1>& thermalSnapshots) const;
    void sampleOnRailSeekers();
    std::optional<ms::damage::AttachedGeometryView> seekerGeometryV1(const Entry&) const;
    std::optional<ms::components::ImageExtentV2> projectedSeekerExtent(const Entry&,
        const sim::VehicleState& observer) const;
    std::optional<ms::components::ImageExtentV2> projectedSeekerExtentWithCgV1(const Entry&,
        const sim::VehicleState& observer,const double cg[3]) const;
    void finishEngagements();
    bool groundWeaponContact(Entry&,const sim::TerrainContactSnapshotV1&,double age,double offset);
    void detonateArrestedWeapon(Entry&,double fraction);
    sim::VehicleState engagementStateAt(const Entry& e, double offsetS) const;
    /// Current decision-step offset; piecewise-linear captured CG offsets from
    /// the fixed model origin in body metres. Stopped bodies hold the last
    /// native value. Missing/invalid captures never use the final model's CG.
    std::optional<ms::damage::V3> engagementCgAt(const Entry& e, double offsetS) const;
    std::optional<ms::weapon::MaterialPointSample> weaponPointAt(const Entry& e, double offsetS,
        const std::optional<ms::damage::V3>& pointFromOrigin) const;
    static bool captureMatterInto(const Entry& e, sim::FlightModel& model, Entry::Matter& out);
    static void pushEngagementMatter(Entry& e, sim::FlightModel& model);
    static std::optional<Entry::Matter> captureMatter(const Entry& e, sim::FlightModel& model);
    std::optional<Entry::Matter> engagementMatterAt(const Entry& e, double offsetS) const;
    bool appendLiquidMaterialV1(const Entry&,const sim::VehicleState&,const Entry::Matter&,
        const ms::damage::AttachedGeometryView&,ms::damage::SceneLiquidInputs&,std::string&) const;
    bool appendUnsectionedLiquidMaterialV2(const Entry&,const sim::VehicleState&,const Entry::Matter&,
        ms::damage::SceneLiquidInputs&,std::string&) const;
    void captureLiquidAssessmentV1(const Entry&,const ms::damage::Impact&,std::uint64_t source,
        std::uint64_t sourceGeneration,const std::vector<ms::damage::SceneLiquidOnlyWork>&,const ms::damage::FragmentFieldV1&);
    std::shared_ptr<LiquidMaterialDiagnosticState> liquidMaterialDiagnosticStateV1_;
    struct ContactTransfer {
        std::uint32_t victim=0;
        int section=-1;
        ms::damage::V3 pointBody, pointEcef, normalEcef, impulseEcef, weaponImpulseEcef, weaponAngularEcef;
        double fraction=0, dissipatedJ=0, closingMs=0;
    };
    std::optional<ContactTransfer> contactTransfer(const Entry& weapon, std::uint32_t victim,
                                                   const ms::weapon::ContactFuzeResult& contact) const;
    void contactReaction(Entry& weapon, const ContactTransfer& contact);
    void contactDamage(Entry& weapon, const ContactTransfer& contact);
    std::vector<ipc::EngagementEvent> detonateAt(const Detonation& detonation, const ContactTransfer* contact,bool causal=false);
    std::vector<ipc::EngagementEvent> applyDamage(Entry& victim, const Detonation& cause,
        const ms::damage::Impact& impact, const sim::VehicleState& encounter, const double* cg,
        double pressurePa, const std::vector<ms::damage::VehicleDamage::PointImpulse>& contact,
        bool materialOriginMoment=false,bool liquidAware=false);
    std::vector<ipc::EngagementEvent> applyDamageWithSource(Entry& victim, const Detonation& cause,
        const ms::damage::Impact& impact, const sim::VehicleState& encounter, const double* cg,
        double pressurePa, const std::vector<ms::damage::VehicleDamage::PointImpulse>& contact,
        std::optional<std::uint32_t> sourceStreamSlot,std::uint64_t sourceGeneration,
        bool materialOriginMoment=false,bool liquidAware=false);
    // Internal-only aggregate policy; original callers retain the exact null policy.
    std::vector<ipc::EngagementEvent> applyDamagePreparedV1(Entry& victim, const Detonation& cause,
        const ms::damage::Impact& impact, const sim::VehicleState& encounter, const double* cg,
        double pressurePa, const std::vector<ms::damage::VehicleDamage::PointImpulse>& contact,
        std::optional<std::uint32_t> sourceStreamSlot,std::uint64_t sourceGeneration,
        bool materialOriginMoment,bool liquidAware,const WorldDamageApplication* prepared);
    void recordEngagement(const std::string& kind, const Entry& entity, std::uint32_t target = 0,
                          const std::string& reason = "", bool destroyed = false);
    std::vector<ms::EngagementEvent> combatEvents_;
    std::uint64_t nextCombatSerial_ = 1;
    std::uint32_t nextDecoyId_ = ms::kDecoyIds;
    std::vector<std::unique_ptr<ms::countermeasure::Dispenser>> retiredDispensers_;
    std::vector<ms::countermeasure::Trajectory> decoyTrajectories_; ///< includes final partial lifetimes through finish
    bool captureEngagementMotion_ = false;
    std::vector<ms::countermeasure::Dispenser*> dispensers() const {
        std::vector<ms::countermeasure::Dispenser*> out;
        for (const auto& e : entries_) if (e && e->dispenser) out.push_back(e->dispenser.get());
        for (const auto& d : retiredDispensers_) out.push_back(d.get());
        return out;
    }
    bool ensureDamage(Entry& e);  ///< its damage begun (its data, its stream, what it reads); false: it takes none
    /// A section fails at its root and leaves. `as`: the aircraft's state to launch it from, where the pool's is not
    /// it (a ground strike's wreck is stopped: its pieces leave with what the strike left them).
    void separated(Entry& e, int section, const sim::VehicleState* as = nullptr, const Thrown* thrown = nullptr);
    /// Optional authoritative surface/carrier override when an impact is resolved by 3-D swept carrier collision
    /// (flight deck, island superstructure, stern ramp transom, bow stem, or hull side) instead of DEM heightfield.
    struct CarrierImpactOverride {
        effects::CarrierId carrierId = effects::kNoCarrier;
        std::uint8_t partKind = 0; ///< 0=deck, 1=island, 2=mast, 3=ramp/hull side
        double contactEcef[3] = {0.0, 0.0, 0.0};
        double surfaceVelocityEcef[3] = {0.0, 0.0, 0.0};
        double normalEcef[3] = {0.0, 0.0, 1.0};
        bool onCarrierDeck = false;
    };
    /// A vehicle that is no weapon struck the ground or a carrier structure this step: what the strike does to it
    /// (ms/damage/Impact.h) - its sections that break off thrown on, its fuel's fireball and the fire that burns on,
    /// the engagement's events.
    void impacted(Entry& e, const sim::VehicleState& before, const sim::VehicleState& after,
                  const CarrierImpactOverride* carrierOverride = nullptr);
    void engage(const ipc::EngagementEvent& event); ///< kept for takeEngagementEvents, and recorded (MS-7g, G7)
    void damageFlight(Entry& e, ms::damage::Flight& out);
    ipc::EngagementEvent engagementEvent(const Entry& e, ipc::EngagementKind kind, const std::string& name) const;
    std::unordered_map<std::string, std::vector<std::string>> pointMasses_; ///< (MS-7) each aircraft type's point masses' names, in order
    /// Each type's RCS table (MS-3), read when first asked for; null without one.
    mutable std::unordered_map<std::string, std::shared_ptr<const ms::rcs::Table>> rcsTables_;
    mutable std::mutex rcsTablesMutex_; ///< guards rcsTables_ during parallel radar/store RCS lookups
    /// The radars' path losses beyond free space, by the two entities and the frequency: the radio path's (P.528, the
    /// terrain, the gases) is worked out once a second of simulation time, the free space each look. A path's loss is
    /// the same both ways (reciprocity): two radars looking at each other share it, always worked out from the lower id
    /// to the higher, whoever asks first.
    struct PathKey {
        std::uint32_t lo = 0, hi = 0;
        double frequencyHz = 0.0;
        bool operator==(const PathKey& o) const noexcept { return lo == o.lo && hi == o.hi && frequencyHz == o.frequencyHz; }
    };
    struct PathKeyHash {
        std::size_t operator()(const PathKey& k) const noexcept {
            std::uint64_t f;
            static_assert(sizeof f == sizeof k.frequencyHz);
            std::memcpy(&f, &k.frequencyHz, sizeof f);
            std::uint64_t h = (static_cast<std::uint64_t>(k.lo) << 32 | k.hi) * 0x9E3779B97F4A7C15ull ^ f * 0xC2B2AE3D27D4EB4Full;
            return static_cast<std::size_t>(h ^ (h >> 29));
        }
    };
    struct PathExcess {
        double timeS = -1e300, excessDb = 0.0;
        bool terrainMasked = false;
        bool hasLoss = true;
    };
    // Flat open-addressed path-excess cache: completely lock-free during parallel World::sense() reads
    // (worker misses buffer locally and merge deterministically after pool_->forEach).
    class PathCacheTable {
    public:
        const PathExcess* find(const PathKey& key) const noexcept {
            if (slots_.empty()) return nullptr;
            const std::size_t mask = slots_.size() - 1u;
            std::size_t idx = PathKeyHash{}(key) & mask;
            while (slots_[idx].occupied) {
                if (slots_[idx].key == key) return &slots_[idx].value;
                idx = (idx + 1u) & mask;
            }
            return nullptr;
        }
        void put(const PathKey& key, const PathExcess& value) {
            if (count_ >= 65536u) clear();
            if (slots_.empty()) {
                slots_.resize(16384u);
            } else if ((count_ + 1u) * 2u >= slots_.size()) {
                rehash(slots_.size() * 2u);
            }
            const std::size_t mask = slots_.size() - 1u;
            std::size_t idx = PathKeyHash{}(key) & mask;
            while (slots_[idx].occupied) {
                if (slots_[idx].key == key) {
                    slots_[idx].value = value;
                    return;
                }
                idx = (idx + 1u) & mask;
            }
            slots_[idx].key = key;
            slots_[idx].value = value;
            slots_[idx].occupied = true;
            ++count_;
        }
        void clear() noexcept {
            for (auto& s : slots_) s.occupied = false;
            count_ = 0;
        }
    private:
        struct Slot {
            PathKey key;
            PathExcess value;
            bool occupied = false;
        };
        void rehash(std::size_t newCap) {
            std::vector<Slot> next(newCap);
            const std::size_t mask = newCap - 1u;
            for (const auto& s : slots_) {
                if (!s.occupied) continue;
                std::size_t idx = PathKeyHash{}(s.key) & mask;
                while (next[idx].occupied) idx = (idx + 1u) & mask;
                next[idx] = s;
            }
            slots_.swap(next);
        }
        std::vector<Slot> slots_;
        std::size_t count_ = 0;
    };
    mutable PathCacheTable pathExcess_;
    std::vector<const Entry*> senseIdToEntry_;
    mutable std::vector<std::vector<std::pair<PathKey, PathExcess>>> sensePathMisses_;
    void refreshFastEntryTable() {
        std::uint32_t maxId = 0;
        for (const auto& up : entries_) {
            if (up && up->info.id < 65536u && up->info.id > maxId) maxId = up->info.id;
        }
        senseIdToEntry_.assign(static_cast<std::size_t>(maxId) + 1u, nullptr);
        for (const auto& up : entries_) {
            if (up && up->info.id < senseIdToEntry_.size()) senseIdToEntry_[up->info.id] = up.get();
        }
    }
    const Entry* entryFast(std::uint32_t id) const noexcept {
        if (id < senseIdToEntry_.size()) return senseIdToEntry_[id];
        return entry(id);
    }
    void gatherActiveEaEmissions(Span<const sim::VehicleState> states, std::vector<ms::Emission>& out) const;
    void gatherActiveDircmBeams(std::vector<ms::DircmBeam>& out) const;
    void gatherActiveLaserSpots(std::vector<ms::LaserSpot>& out) const;
    void applyPntCouplingToSensed(Entry& e, double nowS) const noexcept;
    void evaluateWeaponGnssJamming();
    std::vector<std::size_t> sensing_;   ///< the slots whose sensors look this step
    std::vector<ms::Emission> emissions_; ///< what radiates this step: every vehicle's radars, jammers and datalink carriers
    std::vector<ms::Emission> noiseJammers_;     ///< pre-filtered Noise EA emissions for O(J) radar/IFF/weapon-link jamming
    std::vector<ms::Emission> deceptionJammers_; ///< pre-filtered DRFM/deception EA emissions for O(J) false-echo queries
    mutable std::vector<ms::Emission> eaGatherBuf_;  ///< reusable scratch buffer for gatherActiveEaEmissions (zero per-tick alloc)
    mutable std::vector<ms::Emission> eaScratchBuf_; ///< reusable per-entity emission scratch inside gatherActiveEaEmissions
    std::vector<Entry*> engLiveWeaponsBuf_;          ///< reusable live-weapon list inside prepareEngagements
    std::vector<ms::Emission> engJammersBuf_;        ///< reusable active EA jammer buffer inside prepareEngagements
    std::vector<ms::DircmBeam> engDircmBuf_;         ///< reusable active DIRCM beam buffer inside prepareEngagements
    std::vector<ms::LaserSpot> engLaserSpotsBuf_;    ///< reusable active laser spot buffer inside prepareEngagements
    std::vector<std::uint32_t> stepImpactsBuf_;      ///< reusable ground-impact weapon ID list inside World::step
    std::vector<sim::VehicleState> pubStatesBuf_;    ///< reusable publisher state buffer inside World::step
    std::vector<ms::Host::DispenseRequest> dispenseReqBuf_; ///< reusable per-vehicle dispense request scratch
    std::vector<ms::track::Fusion::Observation> fusionObsBuf_; ///< reusable fuseTracksV1 scratch (0 alloc/tick)
    std::vector<ms::GunBurst> gunBurstsBuf_;                   ///< reusable stepGunProjectiles burst scratch
    std::vector<std::uint16_t> onRailInstalledBuf_;            ///< reusable sampleOnRailSeekers installed store IDs
    std::vector<const ms::StoreCard*> onRailActiveCardsBuf_;   ///< reusable sampleOnRailSeekers active IR cards
    std::vector<sim::VehicleState> c2EmissionStates_; ///< synthetic carrier states for C2 nodes emitting datalink traffic
    std::vector<ms::Decoy> activeFlares_; ///< active pyrotechnic flares visible to optical/IR sensors this step
    /// Active radar chaff dipole cloud exposed to airborne AMTI radars this step.
    struct ActiveChaff {
        std::uint32_t id = 0;
        ms::countermeasure::Decoy decoy;
        double ageS = 0.0;
        double extentRmsM = 1.0;
        sim::VehicleState state{};
    };
    std::vector<ActiveChaff> activeChaff_;
    /// Free-flying ballistic gun projectile (MS-9c / SIM-M10).
    struct GunProjectile {
        std::uint32_t id = 0;
        std::uint32_t shooter = 0;
        std::uint64_t shooterGeneration = 0;
        double positionEcef[3] = {0.0, 0.0, 0.0};
        double velocityEcef[3] = {0.0, 0.0, 0.0};
        double massKg = 0.1;
        double areaM2 = 0.000314;
        double calibreM = 0.02;
        double explosiveKg = 0.0;
        double dragK = 0.0;
        double ageS = 0.0;
        double maxAgeS = 8.0;
        bool tracer = false;
    };
    std::vector<GunProjectile> gunProjectiles_;
    std::vector<std::pair<GunProjectile, double>> gunSpawnedBuf_; ///< reusable stepGunProjectiles spawn scratch
    std::uint32_t nextGunProjectileId_ = 1;
    std::uint64_t gunRoundsFiredCount_ = 0;
    Rng gunRng_;
    void stepGunProjectiles(double dt);
    std::unique_ptr<ipc::MissionRecord> missionScratch_; ///< publishMission's record, reused
    std::optional<ms::RadarCrossSection> radarCrossSection(const Entry& o, const Entry& t, const ms::RcsQuery& query) const;
    /// The sensors' looks after a step (MS-4).
    void sense();
    void fuseTracksV1();
    /// The vehicles' Mission Systems records for the viewers, those whose payloads or radars changed (MS-4).
    void publishMission();
    std::vector<sim::ControlInputs> poolInputs_;
    std::vector<ipc::FlightStatus> poolStatus_; ///< each slot's flight status, filled as a snapshot is published (fillStatus)
    void fillStatus();
    std::vector<sim::VehicleState> stepStates_;                 ///< by slot: every state as the current step began
    std::vector<sim::VehicleState> afterStates_;                ///< stable end-step snapshot, reused without steady-state allocation
    StepView stepView_{*this};
    std::vector<EffectFactory> worldEffects_;
    sim::EnvironmentState environment_;
    std::uint64_t appliedEnvironment_ = ~0ull;
    comm::Network network_;
    Dms dms_;      ///< (ADR-31, AB-4) systems, nets, each system's DMS
    MaCore maCore_; ///< (AB-5) each platform's MA core
    MaServiceBindings maServices_; ///< explicit MA-service ownership, where the range configured it
    struct WeaponBinding {
        std::uint32_t owner=0,controller=0,target=0;
        std::uint64_t activity=0,generation=0;
        double nextInputS=0,endedS=-1;
        std::unique_ptr<ms::weapon::WeaponChannelV1> channel;
        std::unique_ptr<ms::weapon::NavigationV1> navigation;
        std::unique_ptr<ms::weapon::NavigationStrapdownV2> strapdownNavigation;
        ms::weapon::NavigationCaptureV2 navigationCapturesV2;
        sim::FlightModel* navigationNativeModelV2=nullptr;
        double navigationNativeStartV2=0,navigationNativeDtV2=0;
        bool navigationNativeGnssV2=true,navigationCaptureFailedV2=false;
        ms::weapon::NavigationEstimateV1 navigationEstimate() const noexcept {
            return strapdownNavigation?strapdownNavigation->estimate():(navigation?navigation->estimate():ms::weapon::NavigationEstimateV1{});
        }
        ms::weapon::V3 navigationVelocity;
        double navigationTimeS=0;
    };
    ms::components::SeekerNavigationPoseV1 weaponNavigationPoseV1(const Entry&) const;
    void resetWeaponNavigationV1(Entry&);
    std::map<std::uint32_t,WeaponBinding> weaponLinksV1_;
    std::map<std::uint32_t,ms::weapon::WeaponLinkResourceV1> weaponLinkResourcesV1_;
    std::shared_ptr<WeaponLinkAccess> weaponLinkAccess_;
    std::uint64_t weaponLinkInstance_=0;
    std::uint64_t scriptedDetonationSequence_=0;
    Rng dmsRng_;   ///< its draws (loss, jitter): a stream of its own, so a world without nets flies as before
    struct C2Node {
        comm::C2NodeSpec spec;
        bool alive = true;
    };
    std::vector<C2Node> c2Nodes_; ///< by id - kC2Nodes - 1, never reused
    std::vector<AgentRecord> agents_; ///< (ADR-31) every agent made, in order
    std::deque<Designation> designations_; ///< (ADR-31, AB-2b) by id - kDesignations - 1, never reused; deque keeps &estimate stable
    /// Each live designation's estimate from its track now (the step's start), or lapsed.
    void refreshDesignations();
    void stepDms();
    std::unique_ptr<ipc::WorldPublisher> publisher_;
    void publishWeaponDiagnosticsV1();
    struct WeaponSensorCacheV1 {
        std::uint32_t entity = 0;
        std::uint64_t generation = 0;
        const void* provider = nullptr;
        bool thermalPopulated = false;
        bool thermalValidated = false;
        double thermalTimeS = -1.0;
        unsigned thermalBand = 0;
        bool rfPopulated = false;
        bool rfValidated = false;
        double rfTimeS = -1.0;
    };
    void fillWeaponDiagnosticsV1(const Entry&,ipc::WeaponDiagnosticFrameV1&,WeaponSensorCacheV1* = nullptr);
    void fillWeaponSensorDiagnosticsV1(const Entry&,ipc::WeaponDiagnosticFrameV1&,WeaponSensorCacheV1* = nullptr);
    std::unique_ptr<ipc::WeaponDiagnosticsV1> weaponDiagnosticsV1_;
    std::unique_ptr<ipc::WeaponThermalBandV1> weaponThermalBandV1_;
    std::unique_ptr<ipc::WeaponDiagnosticsRecorderV1> weaponDiagnosticsRecorderV1_;
    std::unique_ptr<ipc::WeaponDiagnosticFrameV1> weaponDiagnosticScratchV1_;
    WeaponSensorCacheV1 weaponDiagnosticScratchCacheV1_;
    std::map<std::uint32_t,std::unique_ptr<ipc::WeaponDiagnosticFrameV1>> weaponDiagnosticHistoryV1_;
    std::map<std::uint32_t,WeaponSensorCacheV1> weaponDiagnosticHistoryCacheV1_;
    std::string weaponDiagnosticFailureV1_;
    struct WeaponEventGeneration {std::uint64_t source=0,target=0;};
    std::map<std::uint64_t,WeaponEventGeneration> weaponEventGenerationsV1_;
    std::map<std::pair<std::uint32_t,std::uint64_t>,std::deque<std::size_t>> weaponEventIndicesV1_;
    void recordWeaponEventGenerationV1(const ms::EngagementEvent&,std::uint64_t,std::uint64_t,std::size_t);

    struct WeaponEffectsDiagnosticCache {
        std::uint64_t generation=0,revision=0,publishedRevision=0;
        double retainedUntilS=0;
        std::string name,store;
        std::unique_ptr<ipc::WeaponDiagnosticEffectsV1> value;
    };
    std::map<std::pair<std::uint32_t,std::uint64_t>,WeaponEffectsDiagnosticCache> weaponEffectsDiagnosticsV1_;
    void pruneWeaponEffectsDiagnosticsV1();
    void captureWeaponFragmentDiagnosticsV1(std::uint32_t,std::uint64_t,const ms::damage::FragmentFieldV1&,
        double sampleTimeS,double burstTimeS,std::string_view name,std::string_view store,
        double explosiveKg,std::uint32_t topology);
    void captureWeaponImpactDiagnosticsV1(std::uint32_t,std::uint64_t,const Entry&,const ms::damage::Impact&);
    void fillWeaponEffectsDiagnosticsV1(ipc::WeaponDiagnosticFrameV1&);


    ipc::RecordWriter recorder_;
    ipc::DebrisRecorderV1 debrisRecorder_;
    ipc::CombatVfxRecorderV1 combatVfxRecorder_;
    ipc::TacticalOverlayRecorderV1 tacticalRecorder_;
    ipc::TacticalOverlayFrameV1 collectTacticalOverlayFrame() const;
    ipc::AvionicsShowcaseRecorderV1 avionicsRecorder_;
    ipc::AvionicsShowcaseFrameV1 collectAvionicsShowcaseFrame() const;
    void captureAvionicsFragmentKillV1(std::uint32_t weapon, std::uint64_t generation,
                                       const ms::damage::FragmentFieldV1& field,
                                       double burstEpoch, std::string_view store, double explosiveKg);
    void captureAvionicsImpactKillV1(std::uint32_t weapon, const Entry& victim, const ms::damage::Impact& impact);
    std::deque<ipc::AvionicsTerminalKillWireV1> recentTerminalKills_;
    struct RcsPolarCacheEntry {
        bool valid = false;
        std::string aircraft;
        std::uint64_t storeRevision = 0;
        std::uint64_t doorsRevision = 0;
        ipc::AvionicsRcsPolarWireV1 wire{};
    };
    mutable std::unordered_map<std::uint32_t, RcsPolarCacheEntry> rcsPolarCache_;
    struct TimedCombatVfxEvent {
        double simTime = 0.0;
        ipc::CombatVfxEventWireV1 wire;
    };
    std::deque<TimedCombatVfxEvent> combatVfxEvents_;
    std::uint32_t nextCombatVfxSerial_ = 1;
    void pushCombatVfxEvent(ipc::CombatVfxEventWireV1 ev);
    ipc::CombatVfxFrameV1 collectCombatVfxFrame() const;
    DestructionModeV1 destructionMode_ = DestructionModeV1::LegacyCompatible;
    std::optional<ms::damage::SurfaceKind> impactSurfaceOverride_;
    std::shared_ptr<const DeckContactProvider> deckContactProvider_;
    std::shared_ptr<const DeckContactProvider> defaultCarrierDeckContact_;
    std::shared_ptr<effects::CarrierFleet> carriers_;
    std::optional<ContactSurfaceKind> groundSurfaceOverride_;
    std::vector<MidairCollisionRecord> midairCollisions_;
    struct HeavyWakeSource {
        std::size_t slot = 0;
        double massKg = 100000.0;
        double wingspanM = 40.0;
    };
    std::vector<HeavyWakeSource> wakeSourcesBuf_; ///< reusable per-tick wake-vortex generator buffer (0 allocs/tick)
    std::uint64_t nextCollisionSerial_ = 1;
    std::map<std::pair<std::uint32_t, std::uint32_t>, double> midairPairCooldownUntilS_;
    void stepGroundContacts(double dt);
    void stepVehicleCollisions(double dt);
    const effects::WindShearProfile* findWindShearProfile(std::uint32_t vehicleId) const noexcept;
    void sampleLocalWindNed(const effects::WindShearProfile* ws, double latRad, double lonRad,
                            double altMslM, double& wNorthOut, double& wEastOut) const noexcept;
    DebrisField debrisField_;
    Rng debrisRng_;
    struct RetiredDestructionRecord {
        std::uint32_t slot = 0;
        std::uint64_t generation = 0;
        ms::damage::VehicleDestructionState state;
    };
    std::unordered_map<std::uint32_t, RetiredDestructionRecord> retiredDestruction_;
    ipc::DebrisFrameV1 collectDebrisFrame() const;
    void retireDestroyedVehicles();
    void applySlidePose(std::size_t slot, sim::VehicleState& state) const noexcept;
    ms::damage::V3 terrainNormalAt(double latRad, double lonRad) const noexcept;
    ms::damage::SurfaceKind detectImpactSurfaceAt(double latRad, double lonRad,
                                                  const ms::damage::V3* normalEcef = nullptr) const noexcept;
    ms::damage::SurfaceKind detectImpactSurface(const sim::VehicleState& state,
                                                const ms::damage::V3* normalEcef = nullptr) const noexcept;
    void evaluateUnsectionedDetonationTargets(const Detonation& d, const ms::damage::Warhead& warhead,
                                              const ms::damage::V3& burstAt, const std::vector<sim::VehicleState>& states,
                                              const Entry* weapon, std::vector<ipc::EngagementEvent>& out);
    void evaluateEntryDestruction(Entry& e, const ms::damage::Impact* impact, double pressurePa, int newlySeparated,
                                  double dtS, std::vector<ipc::EngagementEvent>* events);
    void stepWreckSlidesAndFuel(double dt);
    bool weaponDiagnosticCaptureBindingReadyV1_=false;
    double lastRecordedTime_ = -1.0;
    /// Per slot, the stores as last recorded ('M' records written when they change; kept apart from Entry, whose
    /// layout the step's speed is measured with)
    std::vector<std::vector<ipc::MissionStore>> recordedStores_;
    std::uint64_t recordedEnvironment_ = ~0ull; ///< the environment's revision last recorded ('E' records)
    void recordVehicle(const Entry& e);
    /// A weapon's flight over: its record kept (ADR-30, MS-2).
    void endWeapon(Entry& e, ms::WeaponEnd end, const sim::VehicleState& state);
    std::deque<ms::WeaponRecord> endedWeapons_;
    void recordFrame();
    std::vector<ms::WeaponControlSnapshotV1> collectWeaponControls() const;
    Rng rng_;
    std::uint32_t nextId_ = 1;
    std::size_t liveCount_ = 0;
    std::size_t activeTankerWakeCount_ = 0;
    double simTime_ = 0.0;
    std::uint64_t vehicleSteps_ = 0, worldSteps_ = 0;
    // Lock-free simulation-layer step timing telemetry published into WorldHeader.
    double stepTimeEmaUs_ = 0.0;
    std::uint32_t stepTimePeakWindowUs_ = 0;
    std::uint32_t stepTimePeakHeldUs_ = 0;
    std::int64_t stepPeakWindowStartNs_ = 0;
    std::unordered_map<std::uint32_t, std::unique_ptr<Answers>> views_; ///< each vehicle's host's view (AB-2c: its own data)
    /// A frame and its owner (AB-2c).
    struct KeptFrame {
        control::FrameSpec spec;
        std::uint32_t owner = 0;
    };
    std::map<control::FrameId, KeptFrame> frames_; ///< the reference frames, by id (4.21)
    /// Is a frame there for a viewer (common, or its own)?
    bool seesFrame(control::FrameId id, std::uint32_t viewer) const;
    /// Mission data by (owner, id): 0 the range's common, else a vehicle's own (AB-2c).
    template <typename T>
    using Owned = std::map<std::pair<std::uint32_t, std::uint64_t>, T>;
    control::FrameId lastFrame_ = 0;
    Owned<control::OpPoint> opPoints_;   ///< the operational points (4.42)
    Owned<control::OpZone> opZones_;     ///< the operational zones (4.43)
    Owned<control::OpLine> opLines_;     ///< the operational lines (4.44)
    Owned<control::OpVolume> opVolumes_; ///< the operational volumes (4.45)

    // Asynchronous standby JSBSim weapon model preloader: eliminates ~350 ms main-thread
    // XML parse stalls on missile release while remaining bit-exact via JsbsimModel::reset().
    struct StandbyPreloadRequest {
        std::string aircraft;
        sim::AircraftSpec files;
    };
    struct StandbyPreloader {
        std::mutex mutex;
        std::condition_variable cv;
        bool stop = false;
        std::deque<StandbyPreloadRequest> queue;
        std::unordered_map<std::string, std::vector<std::unique_ptr<sim::FlightModel>>> ready;
        std::unordered_map<std::string, std::size_t> queuedOrLoading;
        std::vector<std::thread> threads;
    } standby_;
    void requestStandbyModels(const std::string& aircraft, std::size_t desiredReady);
    std::unique_ptr<sim::FlightModel> popStandbyModel(const std::string& aircraft);
    std::size_t standbyReadyCount(const std::string& aircraft);
    void stopStandbyPreloader() noexcept;
    struct ClutterPool;
    std::shared_ptr<ClutterPool> clutterPool_;
    void stopClutterPool() noexcept;
};

} // namespace fsim::session
