#pragma once
#include "fsim/WeaponControls.h"

#include "contracts/world_stream/DebrisLayoutV1.h"
#include "contracts/world_stream/TacticalOverlayLayoutV1.h"
#include "foundation/core/Span.h"
#include "foundation/transport/TacticalOverlaySegmentV1.h"
#include "fsim/VehicleState.h"
#include "visualization/scene/AviationPbr.h"
#include "visualization/scene/TireVisuals.h"

#include <vsg/all.h>

#include <filesystem>
#include <functional>
#include <limits>
#include <array>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace fsim::world {

class Exhaust;

/// Shared models, N vsg::MatrixTransforms (design 8.2 "Many vehicles").
/// The default model is a glTF file when given, else a procedural placeholder
/// built in the JSBSim body frame (x forward, y right, z down) so no axis
/// conversion is needed for the placeholder; glTF models get a fixed
/// model->body rotation. Per vehicle, setModel() picks a different file: the
/// vehicle's own `model` override or `<modelDir>/<type>.glb` for its type;
/// each file is loaded and compiled once and shared by every vehicle using it.
///
/// Moving control surfaces: a model node named `fsim:<channel>[:<gain>]`
/// (channel aileron, elevator, rudder or flaps) turns about its own x axis by
/// gain times the vehicle's deflection of that channel (VehicleState, radians;
/// aileron is the left one); channel speedbrake is the drag devices' opening
/// (0..1), its gain the radians a panel opens - an airbrake's plate, a spoiler,
/// or a control surface's share of the speedbrake (`fsim:rudder+speedbrake:0.4`). A part several channels move - a stabilator
/// that also rolls, a flaperon - is named `fsim:<channel>[:<gain>]+<channel>
/// [:<gain>]...` and turns by the sum. A trailing `@<lo>,<hi>` (degrees) holds
/// the turn within the part's own stops: a canard that travels further than
/// the elevons on its channel. `fsim:gear:<deg>[:<g0>:<g1>]` turns a landing
/// gear leg or door by deg as the gear position (0 up, 1 down) goes from g0 to
/// g1; `fsim:afterburner[:<engine>]` marks where that engine's jet leaves the
/// nozzle (its origin at the exit, its x axis along the jet): the viewer draws
/// the exhaust there (world::Exhaust: flame, glow, heat haze), sized by the
/// node's own geometry, the model's flame mesh the node carries standing in
/// when that drawing is off - stretched along x with the afterburner (throttle
/// position past 1, JSBSim's augmented turbine) and hidden without it. Each
/// vehicle gets its own copy of those nodes and of the nodes above them; the
/// geometry stays shared.
class VehicleVisuals {
public:
    /// A lifting surface of the model, from its manifest (`wing`, `strake` or
    /// `canard` lines): its right half's sections root to tip, each a leading
    /// edge (body axes from the model's origin, m) and a chord. The viewer's
    /// airflow effects hang on them.
    struct Surface {
        std::string kind;
        std::vector<vsg::dvec4> sections; ///< x, y, z of the leading edge; w the chord
    };

    /// A store station of the model, from its manifest (`station <n> <x> <y> <z> <bay>`): where a store's CG is
    /// carried (body axes from the model's origin, m), and the weapon bay it is in (0: none; its doors are the model's
    /// fsim:bay:<bay>:<deg> nodes).
    struct Station {
        vsg::dvec3 at;
        int bay = 0;
    };

    /// A vulnerable component as hangar places it (the manifest's `component <kind> <box|cylinder> <section> <x y z>
    /// <half x y z> <name>`: tools/models/hangar/hangar/vulnerability.py): an engine, a fuel tank, the crew or a control's
    /// actuator - what MS-7g's kill takes the presented areas of and where MS-7h draws a failed one's fire. A box in
    /// body axes (a cylinder's along x, its half y and z its radius), on the breakup section it parts with.
    struct Component {
        std::string kind, shape, section, name;
        vsg::dvec3 at, half;
    };

    /// A chaff and flare dispenser as hangar places it (the manifest's `dispenser <section> <x y z> <direction x y z>
    /// <name>`: tools/models/hangar/hangar/dispensers.py): where on the skin its cartridges leave and the way they go (a unit
    /// vector, body axes), on the breakup section it is on - what MS-9a's chaff and MS-7h's bundles start from.
    struct Dispenser {
        std::string section, name;
        vsg::dvec3 at, direction;
    };

    /// A missile's solid rocket motor as hangar describes it (the manifest's `rocket <index> <smoke> <exit diameter m>
    /// <peak thrust kN>`): its smoke class (0 minimum, 1 reduced, 2 aluminised), its nozzle's exit, its boost's thrust.
    struct Rocket {
        int smoke = 1;
        double exitDiameterM = 0.0;
        double peakThrustN = 0.0;
    };

    struct Settings {
        std::string modelPath;           ///< glTF/OBJ path; empty = placeholder
        double modelScale = 1.0;
        vsg::dvec3 modelForward{0.0, 0.0, -1.0}; ///< model-space nose direction (glTF default -Z)
        vsg::dvec3 modelUp{0.0, 1.0, 0.0};       ///< model-space up (glTF default +Y)
        double placeholderLengthM = 8.3; ///< c172-ish
        double placeholderSpanM = 11.0;
        std::vector<std::filesystem::path> modelDirs; ///< searched for `<type>.glb` / `.gltf` (type without its "jsbsim:" prefix)
        bool segmentation = false;       ///< also build the id-coloured copy (segmentation cameras)
        vsg::dvec3 modelOffset{0.0, 0.0, 0.0}; ///< where the model sits in the body frame (m: forward, right, down)
        /// Draw the engines' exhaust (world::Exhaust) at `fsim:afterburner`
        /// nodes instead of the flame mesh the model carries there.
        bool exhaust = true;
        std::vector<Surface> surfaces;   ///< from the manifest
        /// the engines' kinds by their index (the manifest's `engine` lines; none given, Exhaust::Kind's default)
        std::map<int, std::pair<double, bool>> engines;
        /// each one's ratings where its manifest gives them: its thrust dry and with reheat (N), the fuel a second each
        /// newton takes, dry and with reheat (kg/(N s)); 0: not said
        std::map<int, std::array<double, 4>> engineRatings;
        /// engines without a nozzle on the model (a turboprop's, a turboshaft's, a piston engine's exhaust: the manifest's `exhaust`
        /// lines): the engine's index, where its exhaust leaves it (body axes from the model's origin, m), its radius
        struct ExhaustAt {
            int engine = 0;
            vsg::dvec3 at;
            double radius = 0.1;
            double turbineExitK = 0.0; ///< optional exhaust stack temperature (K, B-59)
        };
        std::vector<ExhaustAt> exhausts;
        /// per-engine full-dry turbine exit temperature override (K, optional 8th field on `engine` lines, B-57)
        std::map<int, double> engineExhaustK;
        /// main/tail rotor or propeller disk geometry (`rotor <engine> <x> <y> <z> <radius> <nx> <ny> <nz>`, B-59)
        struct RotorAt {
            int engine = 0;
            vsg::dvec3 hub{0.0, 0.0, 0.0};
            double radiusM = 0.0;
            vsg::dvec3 axis{0.0, 0.0, -1.0}; ///< unit thrust/shaft axis in body frame (x fwd, y right, z down)
        };
        std::vector<RotorAt> rotors;
        /// a missile's rocket motors by their index (the manifest's `rocket` lines)
        std::map<int, Rocket> rockets;
        /// its store stations by number (the manifest's `station` lines)
        std::map<int, Station> stations;
        /// its vulnerable components (the manifest's `component` lines)
        std::vector<Component> components;
        /// its chaff and flare dispensers (the manifest's `dispenser` lines)
        std::vector<Dispenser> dispensers;
    };

    /// A stock aircraft drawn with a model designed here: the design whose
    /// model stands in for it, and where that model sits (body axes, m) so its
    /// wheels stand where the stock aircraft's do.
    struct StandIn {
        std::string design;
        vsg::dvec3 offset{0.0, 0.0, 0.0};
    };
    /// Reads a register of stand-ins (`models.txt` in a model directory, as
    /// `fsim hangar register` writes it): lines `<type> <design> <forward>
    /// <right> <down>`, # comments. Entries already in `out` are kept.
    static bool readStandIns(const std::filesystem::path& file, std::map<std::string, StandIn>& out);

    /// Compiles a subgraph loaded after the scene was compiled (render::Viewer::compile).
    using Compiler = std::function<bool(vsg::ref_ptr<vsg::Node>)>;

    VehicleVisuals(std::size_t count, const Settings& settings, vsg::ref_ptr<vsg::Options> options);
    ~VehicleVisuals();

    /// Apply `<modelPath>.manifest` (key value lines: forward, up, scale, and
    /// wing/strake/canard surfaces) to `settings` if the file exists. Returns
    /// true when a manifest was read.
    static bool applyManifest(Settings& settings);

    vsg::ref_ptr<vsg::Node> node() const { return root_; }

    /// Root of the id-coloured copy of every vehicle, or null unless
    /// `Settings::segmentation`. A view over this scene paints each vehicle
    /// one flat colour encoding its slot, so the pixels it covers name it.
    /// It follows the same transforms, visibility and masks as `node()`, so a
    /// camera that hides its own aircraft hides it here too.
    vsg::ref_ptr<vsg::Node> segmentationNode() const { return segRoot_; }

    /// Slot -> the colour its segmentation copy is painted, and back. Ids are
    /// 1-based over the low two bytes; 0 (black) means "no vehicle".
    static vsg::vec4 segmentationColour(std::size_t index);
    static unsigned segmentationId(std::uint8_t r, std::uint8_t g) noexcept {
        return static_cast<unsigned>(r) | (static_cast<unsigned>(g) << 8);
    }

    /// Write the latest snapshot into the transforms (render thread, per frame).
    /// Optional `tactical` carries B-57/B-59 8-engine and rotorcraft telemetry without breaking VehicleState.
    void update(Span<const sim::VehicleState> states, const ipc::TacticalOverlayFrameV1* tactical = nullptr);
    void setWeaponControls(const ms::WeaponControlSnapshotV1& sample);
    /// One base snapshot on the same simulation/wall clock as the body interpolator.
    void setWeaponControlsFrame(double clock,const std::vector<ms::WeaponControlSnapshotV1>& samples);
    /// Select presentation angles at the body's render clock; false uses exact newest values.
    void setWeaponControlsTime(double clock,bool interpolate=true);
    void clearWeaponControls();

    void setCompiler(Compiler compiler) { compiler_ = std::move(compiler); }

    /// Choose the model drawn for one vehicle: `modelPath` (its VehicleSpec
    /// override) when it loads, else `<modelDir>/<type>.glb`, else the default.
    /// Cheap when the choice is unchanged; a file that fails to load falls back
    /// to the default and is not retried.
    void setModel(std::size_t index, const std::string& modelPath, const std::string& type);

    /// The file drawn for a vehicle (empty for the default model).
    const std::string& modelOf(std::size_t index) const;

    /// Highlight one vehicle (or none with -1).
    void setSelected(int index);

    /// Show or hide one vehicle (mirror mode: slots without a live vehicle).
    void setVisible(std::size_t index, bool visible);

    /// A breakup section gone from a vehicle (MS-7g: an engagement's Separated event): no longer drawn on it, nor what
    /// is mounted on it. A piece of it is its own slot's ("debris:<aircraft>:<section>": its aircraft's model, that
    /// section alone). Names as the damage data's ("left wing") or the model's nodes' ("left-wing").
    void hideSection(std::size_t index, const std::string& section);
    /// Every vehicle whole again (a replay sought back).
    void clearSections();
    /// One vehicle's sections back on it (it was reset: whole again).
    void restoreSections(std::size_t index);
    /// Retire or restore a vehicle's intact hull mesh (VIS-M11 catastrophic kill: DebrisVisuals draws its breakup cloud).
    void setHullRetired(std::size_t index, bool retired);
    bool hullRetired(std::size_t index) const noexcept { return index < hullRetired_.size() && hullRetired_[index] != 0; }
    /// Apply native per-vehicle destruction & plastic airframe deformation state (zero wire ABI change).
    void setDestructionState(std::size_t index, const ipc::VehicleDestructionWireV1& state);
    float deformationOf(std::size_t index) const noexcept { return index < deform_.size() ? deform_[index].overallDamage : 0.0f; }
    void clearDestruction();

    /// Traversal mask of a visible vehicle (default MASK_ALL): a vsg::View whose
    /// mask does not overlap it skips the vehicle (a camera hiding its own aircraft).
    void setMask(std::size_t index, vsg::Mask mask);
    bool visible(std::size_t index) const noexcept {
        return index < visible_.size() && visible_[index] != 0 && !(index < hullRetired_.size() && hullRetired_[index] != 0);
    }
    int selected() const noexcept { return selected_; }

    std::size_t count() const { return transforms_.size(); }
    vsg::dmat4 modelTransform(std::size_t index) const noexcept {
        return index < transforms_.size() && transforms_[index] ? transforms_[index]->matrix : vsg::dmat4();
    }

    /// Animations found in the loaded model (e.g. propellers), empty for the placeholder.
    const vsg::Animations& animations() const { return animations_; }

    /// Draw the engines' exhaust (on by default when Settings::exhaust): off,
    /// the models' own flame meshes are shown as before (unless suppressed by
    /// `setSuppressStaticExhaust(true)` or Tacview mode).
    void setExhaust(bool on);
    bool exhaust() const noexcept { return exhaustOn_; }
    /// Hide both dynamic exhaust and the static GLB afterburner flame-cone fallback
    /// (used in Tacview / clean-smoke observation modes so orange static cones never protrude).
    void setSuppressStaticExhaust(bool suppress);
    bool suppressStaticExhaust() const noexcept { return suppressStaticExhaust_; }

    /// Camera parameters used for screen-space adaptive 3-D mesh scaling in Tacview mode.
    struct TacviewCamera {
        vsg::dvec3 eyeEcef{0.0, 0.0, 0.0};
        double fovYRad = 0.7853981633974483; ///< vertical FOV (rad, default 45 deg)
        double viewportHeightPx = 1080.0;    ///< active viewport height (px)
        bool valid = false;
    };

    /// Enable or disable true 3-D Tacview mode: force-colored Fresnel rim-lit 3-D meshes
    /// with smooth screen-space adaptive BVR magnification (strictly 1.0x in Realistic mode).
    void setTacviewMode(bool enabled) { setTacviewMode(enabled, TacviewCamera{}); }
    void setTacviewMode(bool enabled, const TacviewCamera& camera);
    bool tacviewMode() const noexcept { return tacviewEnabled_; }

    /// Assign tactical force color for slot `index` in 3-D Tacview mode.
    void setSlotForce(std::size_t index, TacviewForce force);
    TacviewForce slotForce(std::size_t index) const noexcept {
        return index < slotForce_.size() ? slotForce_[index] : TacviewForce::Neutral;
    }
    /// Classify force color from entity metadata (faction / role / type).
    static TacviewForce classifyTacviewForce(const std::string& faction,
                                             const std::string& role,
                                             const std::string& type) noexcept;

    /// Current visual magnification factor applied to slot `index` (strictly 1.0 in Realistic mode).
    double slotVisualScale(std::size_t index) const noexcept {
        return index < slotVisualScale_.size() ? slotVisualScale_[index] : 1.0;
    }

    /// Computes smooth adaptive 3-D mesh scale in Tacview mode: tapers to 1.0 below 400 m so
    /// close-up deck/formation scenes have zero overlap, and maintains ~54 px fighter / ~36 px
    /// missile legibility across 5-80 km BVR ranges (clamped to [1.0, 120.0]).
    static double computeTacviewScale(double distanceM,
                                      double fovYRad,
                                      double viewportHeightPx,
                                      double refRadiusM,
                                      bool isMissile) noexcept;
    /// How bright the day is where the camera looks (0 night .. 1 day); the
    /// exhaust's flame reads differently against a dark and a bright sky.
    void setDaylight(float daylight) noexcept { daylight_ = daylight; }
    /// Synchronize live ambient sea-level atmosphere (K, Pa) to the exhaust jet solver.
    void setAtmosphere(double seaLevelK, double seaLevelPa) noexcept;
    /// Unit direction toward the sun in ECEF (used for realistic tire/rim PBR shading).
    void setSunDirection(const vsg::dvec3& sunDirEcef) noexcept { sunDirEcef_ = sunDirEcef; }
    /// Optional ground elevation query `(latRad, lonRad) -> heightAboveEllipsoidM` matching
    /// the rendered terrain/runway surface, enabling exact per-wheel anti-penetration clamping
    /// and load-dependent tire contact-patch deformation across all aircraft types.
    using GroundQuery = std::function<std::optional<double>(double latRad, double lonRad)>;
    void setGroundQuery(GroundQuery query) { groundQuery_ = std::move(query); }
    /// Optional analytical moving carrier-deck elevation query `(latRad, lonRad) -> deckHeightMslM`.
    /// Used for per-wheel tire contact-patch deformation WITHOUT applying visual CG offset snapping
    /// (JSBSim and CarrierVisuals share exact analytical CarrierGeometry with 0.000 m origin parity).
    void setCarrierDeckQuery(GroundQuery query) { carrierDeckQuery_ = std::move(query); }
    /// Live rendered ECEF position of slot `index`'s articulated arresting tailhook J-throat shoe
    /// (after visual deck-contact clamping), enabling 0.00 m lag arresting wire apex locking.
    bool tailhookTipEcef(std::size_t index, vsg::dvec3& outEcef) const noexcept;

    /// Where a model's exhausts and lifting surfaces are, and how big it is:
    /// what the viewer's airflow effects hang on (body axes from the vehicle's
    /// reference point, m, the model as it is drawn - moved and scaled).
    struct Shape {
        struct Jet {
            vsg::dvec3 exit, direction; ///< the jet's centre as it leaves the nozzle, and which way it runs
            double radius = 0.0;
            int engine = 0;
            bool exhaustStack = false;  ///< true for manifest-placed turboshaft/turboprop/piston exhaust stacks (B-59)
            double turbineExitK = 0.0;  ///< optional stack gas temperature (K)
        };
        std::vector<Jet> jets;          ///< the fsim:afterburner nodes at rest and placed manifest exhaust stacks
        std::vector<Surface> surfaces;  ///< from the manifest
        std::map<int, std::array<double, 4>> engineRatings; ///< from the manifest: thrust dry, with reheat (N); fuel per newton-second, dry, reheat
        std::map<int, std::pair<double, bool>> engines; ///< from the manifest: by index, the bypass ratio and an afterburner
        std::map<int, double> engineExhaustK;           ///< from the manifest: optional turbine exit temperature (K, B-57)
        std::vector<Settings::RotorAt> rotors;          ///< from the manifest: rotor/propeller hubs & radii (B-59)
        std::map<int, Rocket> rockets;                  ///< from the manifest: a missile's rocket motors, by index
        std::map<int, Station> stations;                ///< from the manifest: its store stations, by number (moved as the model is)
        std::vector<Component> components;              ///< from the manifest: its vulnerable components (moved and scaled as the model is)
        std::vector<Dispenser> dispensers;              ///< from the manifest: its chaff and flare dispensers (moved and scaled as the model is)
        vsg::dvec3 lo, hi;              ///< its bounding box (the exhaust flames' meshes left out)
        vsg::dvec3 tip;                 ///< the right wing tip's trailing edge (the widest point, lacking a wing)
        /// Symmetric X-configured (+/-45 deg) missile fins measured from the loaded mesh when no manifest wing exists.
        struct CruciformFins {
            bool valid = false;
            double tipLeX = 0.0;     ///< fin tip leading edge x in body frame (m, forward)
            double tipChord = 0.0;   ///< fin tip chord (m)
            double tipY = 0.0;       ///< fin tip lateral half-span along body +y (m)
            double upperTipZ = 0.0;  ///< upper fin tip body z (m, negative = up)
            double lowerTipZ = 0.0;  ///< lower fin tip body z (m, positive = down)
            double bodyRadius = 0.0; ///< measured cylindrical fuselage radius (m)
        };
        CruciformFins cruciformFins;
        bool valid = false;             ///< false for the placeholder and a model that did not load
        /// The furthest the bounding box reaches from the reference point (m; 0 when not valid).
        double reach() const noexcept;
    };
    const Shape& shape(std::size_t index) const;

    /// Real GLB breakup section subgraph extracted from a loaded aircraft model (already Vulkan-compiled,
    /// centered at its body-frame centroid so DebrisVisuals renders authentic aircraft sections on breakup).
    struct SectionVisual {
        std::string section;               ///< "nose", "centre", "left-wing", "right-wing", "tail"
        vsg::ref_ptr<vsg::Node> node;      ///< Transform wrapping compiled section children centered at centroidBodyM
        vsg::dvec3 centroidBodyM{0, 0, 0}; ///< body-frame geometric centre (m)
    };
    /// Real GLB section subgraphs for the model currently bound to `slot` (empty if placeholder or no sections).
    std::vector<SectionVisual> sectionVisualsOf(std::size_t slot) const;
    /// Root model node (body frame) currently bound to `slot`, for manifold3d Voronoi shard slicing.
    vsg::ref_ptr<vsg::Node> modelNodeOf(std::size_t slot) const;
    /// Linear-space hull paint tint for Voronoi debris shards matching the aircraft bound to `slot`.
    vsg::vec3 debrisTintOf(std::size_t slot) const noexcept;

    /// A store on one of a vehicle's stations (the store management's: MS-7), drawn with its type's model
    /// (`jsbsim:<card id, its hyphens dropped>`: aircraft/aim120c's for the card aim-120c) at the station's place -
    /// until it is released or jettisoned, when it is no longer in the list.
    struct Carried {
        int station = 0;
        std::string type;
    };
    /// The stores a vehicle carries now. A station that has held one shows its carriage from then on (its
    /// fsim:station:<n> node: the pylon and launcher stay when the store leaves); a store in a bay is drawn in it, behind
    /// its doors (setBayDoors).
    void setStores(std::size_t index, const std::vector<Carried>& stores);
    /// A different entity now owns this slot: discard the previous entity's carriage history.
    /// Ordinary releases and resets of the same entity keep that history.
    void resetCarriage(std::size_t index);
    /// How far open each station's weapon-bay doors are (0 shut .. 1), station by station, as the store management
    /// has them: the doors of the station's bay (its fsim:bay:<bay>:<deg> nodes) turn that far.
    void setBayDoors(std::size_t index, const std::vector<std::pair<int, double>>& stationDoors);
    /// Arrester tailhook deployment (0 stowed .. 1 deployed) for carrier aircraft (fsim:tailhook:<deg> / fsim:hook:<deg>).
    void setTailhookPosition(std::size_t index, double deployed01);
    double tailhookPosition(std::size_t index) const noexcept {
        return index < tailhookPos_.size() ? tailhookPos_[index] : 0.0;
    }
    /// Hide a tanker's static stowed flying boom (`fsim:stowed_boom`) while the articulated live boom deploys.
    void setRefuelBoomActive(std::size_t index, bool active);
    bool refuelBoomActive(std::size_t index) const noexcept {
        return index < refuelBoomActive_.size() && refuelBoomActive_[index] != 0u;
    }
    /// The type card's model a store is drawn with: "aim-120c" -> "jsbsim:aim120c".
    static std::string storeType(const std::string& card);

    /// The exhausts showing this frame (after update()): each one's row in the exhaust's numbers and where it runs
    /// from (its frame to ECEF: x along the jet); and the exhaust whose numbers they are (null without one).
    struct ShownFlame {
        std::uint32_t instance = 0;
        vsg::dmat4 world;
    };
    const std::vector<ShownFlame>& flames() const noexcept { return shownFlames_; }
    const Exhaust* exhaustData() const noexcept;

    /// A moving part of a model: a node named fsim:<channel>[:<gain>][+...],
    /// fsim:gear:<deg>[:<g0>:<g1>], fsim:afterburner[:<engine>],
    /// fsim:lef[:<gain>][@<lo>,<hi>], fsim:propeller:<engine>,
    /// fsim:nozzle:<engine>:<deg>, fsim:oleo:<wheel>[:<gain>],
    /// fsim:steer:<wheel>, fsim:wheel:<wheel>:<radius>, fsim:disc:<engine>:<rpm>
    /// or fsim:blades:<engine>:<rpm> - each moved by what the simulation
    /// reports (VehicleState), never by a guess of its own.
    struct Joint {
        enum Channel { Aileron, Elevator, Rudder, Flaps, Speedbrake }; ///< speedbrake: its opening 0..1, so a gain is radians open
        enum Kind { Surface, Gear, Afterburner, LeadingEdge, Propeller, Nozzle, Oleo, Steer, Wheel, Disc, Blades, Station, BayDoor,
                    Rolleron, RolleronDisc, FreeRoll, Section, Fin, BreakCap, Tailhook, StowedBoom };
        Kind kind = Surface;
        std::uint32_t finId=0;
        double finAngleRad=std::numeric_limits<double>::quiet_NaN();
        bool finHasFallback=false;
        double finFallbackGain=0; ///< approximate legacy primary channel; actual gain remains `gain`
        const vsg::MatrixTransform* node = nullptr; ///< in the shared model
        vsg::dmat4 rest;                           ///< its matrix at zero deflection
        Channel channel = Aileron;                 ///< the first channel in the name
        double gain = 1.0;
        std::vector<std::pair<Channel, double>> mix; ///< the channels after it
        double lo = -std::numeric_limits<double>::infinity(); ///< its stops (rad), from `@<lo>,<hi>` (degrees)
        double hi = std::numeric_limits<double>::infinity();
        double gearRad = 0.0, g0 = 1.0, g1 = 0.0; ///< gear: turned gearRad as the position goes g0 -> g1
        int engine = 0;                            ///< afterburner: the engine whose plume it is
        /// afterburner: the jet's radius (m), the widest point of the node's
        /// own geometry across its x axis; 0 when it has none - and half its
        /// width along its y axis and its height along z (a two-dimensional
        /// nozzle's flat jet)
        double radius = 0.0, radiusY = 0.0, radiusZ = 0.0;
        vsg::dmat4 inModel;                        ///< its rest matrix in the model's (body) frame, all above it at rest
        int parentJoint = -1;                      ///< index of nearest ancestor Joint in Rig::joints (-1 if top-level)
        vsg::dmat4 preJoint;                       ///< static transform from parent Joint (or model root) to this joint's pre-rest frame
        /// propeller: the turn it has made (0..1) and the sim time of that, so it
        /// turns on at the engine's rpm; a positive turn is about the node's x axis
        double phase = 0.0;
        double phaseTime = std::numeric_limits<double>::quiet_NaN();
        /// nozzle petal: turned this far (rad) wide open (VehicleState::nozzlePosition 1)
        double nozzleRad = 0.0;
        /// oleo, steer, wheel: the wheeled gear unit (VehicleState::wheel*), and a
        /// wheel's radius (m), which turns its rolling speed into its spin
        int wheel = 0;
        double wheelRadius = 0.0;
        /// disc, blades: a rotor's blur - its disc shown, its blades hidden,
        /// while the engine turns at `blurRpm` or more (with 5 % of hysteresis):
        /// sampled at the viewer's frame rate the blades of a fast rotor would
        /// seem to stand still or creep, where the eye sees a disc
        double blurRpm = 0.0;
        bool blurred = false;
        /// station: a store station's carriage (fsim:station:<n>), shown once a store has been on it (setStores)
        int station = 0;
        bool shown = false;
        /// bay door: a weapon bay's door (fsim:bay:<bay>:<deg>), turned gearRad as its doors open (setBayDoors)
        int bay = 0;
        double opening = 0.0;
        /// rolleron: a missile's rolleron (fsim:rolleron:<radius>), a notched wheel the airstream spins about its x axis,
        /// its rim at kRolleronRim of the airspeed, hidden for its disc (fsim:rolleron-disc:<radius>) above kBlurTurns
        /// turns a second; free roll: a free-rolling tail (fsim:freeroll:<turns per metre>), turning about its x axis
        /// so many turns per metre flown (wheelRadius: the rolleron's radius; gain: the tail's turns per metre)
        static constexpr double kRolleronRim = 0.5, kBlurTurns = 12.0;
        /// section: a breakup section of the airframe (fsim:section:<name>: nose, centre, left-wing, right-wing,
        /// tail), its node at its break with what is mounted on it below it - at rest while the airframe is whole
        /// (the engagement's breakup moves it: MS-7h)
        std::string section;
        /// Parses a node name; false when it is not a joint (or malformed).
        static bool parse(const std::string& name, Joint& joint);
        /// The node's matrix for the vehicle's state (a propeller or a wheel
        /// also advances its turn).
        vsg::dmat4 matrix(const sim::VehicleState& state);
        /// Advances the turn (0..1) at this many turns a second over the sim
        /// time since the last call; held while the clock stops or jumps.
        double turn(double perSecond, double simTime);
    };

    /// The joints of one slot's model and their transforms in that slot's own
    /// copy (empty for a model without joints).
    struct Pose {
        vsg::ref_ptr<vsg::Node> normal, geometry; ///< the slot's copies (null: the shared graph)
        std::vector<Joint> joints;                ///< one per transform, both copies
        std::vector<vsg::ref_ptr<vsg::MatrixTransform>> transforms;
        /// per transform: the Exhaust drawing it carries (-1 none), its logical engine index (0..7 for B-57),
        /// and the switch between that drawing and the model's own flame
        std::vector<int> flames;
        std::vector<int> flameEngines;
        std::vector<vsg::ref_ptr<vsg::Switch>> flameSwitches;
        /// Placed manifest exhaust stacks (B-59: UH-1H, UH-60, C-130J, C172) without fsim:afterburner nodes.
        struct PlacedFlame {
            int flameSlot = -1;
            int engine = 0;
            double radius = 0.15;
            double turbineExitK = 0.0;
            vsg::dmat4 inModel;
        };
        std::vector<PlacedFlame> placedFlames;
        /// Per-joint dynamic 64-byte tire deformation UBO & resolved aircraft tire profile (non-null for Joint::Wheel).
        std::vector<vsg::ref_ptr<vsg::vec4Array>> wheelUbos;
        std::vector<TireProfile> wheelProfiles;
        std::array<double, sim::VehicleState::kMaxWheels> lastTireDeflectionM{};
        bool tailhookTipValid = false;
        vsg::dvec3 tailhookTipEcef{0.0, 0.0, 0.0};
        /// Separate 3-D Tacview force-colored mesh copy & dynamic UBO (kept disjoint from `joints`/`transforms`).
        vsg::ref_ptr<vsg::Node> tacviewNode;
        vsg::ref_ptr<vsg::StateGroup> tacviewState;
        vsg::ref_ptr<vsg::vec4Array> tacviewUbo;
        bool tacviewUboValid = false;
        TacviewForce tacviewUboForce = TacviewForce::Neutral;
        bool tacviewUboSelected = false;
        float tacviewUboScale = 1.0f;
        std::vector<Joint> tacviewJoints;
        std::vector<vsg::ref_ptr<vsg::MatrixTransform>> tacviewTransforms;
    };
    const Pose& pose(std::size_t index) const { return poses_.at(index); }

private:
    /// Every joint in a graph and the nodes on the paths down to them: the
    /// nodes a vehicle needs its own copy of.
    struct Rig {
        std::vector<Joint> joints;
        std::vector<const vsg::Object*> spine;
        static Rig find(const vsg::ref_ptr<vsg::Node>& graph);
        /// A copy of `graph` with the spine duplicated and the rest shared;
        /// `transforms` receives each joint's copy, in joint order.
        vsg::ref_ptr<vsg::Node> copy(const vsg::ref_ptr<vsg::Node>& graph,
                                     std::vector<vsg::ref_ptr<vsg::MatrixTransform>>& transforms) const;
    };
    struct Model {
        vsg::ref_ptr<vsg::Node> normal, highlighted;
        vsg::ref_ptr<vsg::Node> geometry;        ///< state-free, white-vertex-colour copy for the segmentation pass
        vsg::ref_ptr<vsg::Node> tacviewGeometry; ///< state-free pos+normal copy for 3-D Tacview force-colored rendering
        Rig rig, geometryRig, tacviewRig;
        Shape shape;
        std::string aircraftStem;
        std::vector<vsg::ref_ptr<vsg::VertexIndexDraw>> wheelMeshes; ///< parallel to rig.joints (non-null for Joint::Wheel)
        std::vector<TireProfile> wheelProfiles;                      ///< parallel to rig.joints
        std::array<double, sim::VehicleState::kMaxWheels> maxOleoTravelM{};
        mutable bool sectionsBuilt = false;
        mutable std::vector<SectionVisual> sections;
    };
    /// A loaded model's shape: its jets from its rig, its surfaces from the
    /// manifest (moved as the model is), its extent from its vertices.
    static Shape measure(const vsg::ref_ptr<vsg::Node>& model, const Rig& rig, const Settings& s);
    /// Points slot `index` at model `m`: the shared graph, or the slot's own
    /// copy when the model has joints.
    void assign(std::size_t index, const Model& m);
    std::vector<Pose> poses_;
    vsg::ref_ptr<vsg::Node> buildPlaceholder(const Settings& s, const vsg::vec4& color) const;
    /// Flatten a model to transform + draw pairs with white vertex colours,
    /// dropping its own pipelines, textures and materials so one flat
    /// pipeline can paint it a single id colour.
    static vsg::ref_ptr<vsg::Node> stripState(const vsg::ref_ptr<vsg::Node>& model);
    /// Flatten a model to transform + draw pairs keeping only vec3 positions and vec3 normals
    /// (zero vertex-buffer copies when normals exist, excluding exhaust cones) for 3-D Tacview rendering.
    static vsg::ref_ptr<vsg::Node> stripTacviewGeometry(const vsg::ref_ptr<vsg::Node>& model);
    vsg::ref_ptr<vsg::Node> loadModel(const Settings& s, vsg::ref_ptr<vsg::Options> options) const;
    std::string resolveModel(const std::string& modelPath, const std::string& type) const;
    const Model& modelFor(const std::string& key);

    Settings settings_;
    vsg::ref_ptr<vsg::Options> options_;
    Compiler compiler_;
    Model default_;
    std::map<std::string, Model> library_; ///< by resolved path; an empty Model = failed to load
    /// Each model file as read, by its path: a piece of an aircraft (the same file, hung from another point) shares
    /// its aircraft's geometry instead of reading and compiling the file again as it breaks off
    mutable std::map<std::string, vsg::ref_ptr<vsg::Node>> files_;
    std::map<std::string, StandIn> standIns_; ///< stock types drawn with a design's model (models.txt)
    std::vector<std::string> slotModel_;
    std::vector<const Model*> slotModels_; ///< what each slot draws (its shape)
    std::vector<std::vector<std::string>> sectionsGone_; ///< per slot: the breakup sections not drawn (as its nodes name them)
    std::vector<std::string> sectionOnly_;               ///< per slot: a piece's section, the only one drawn (empty: all)
    std::vector<Shape> pieceShapes_;                     ///< per slot: a piece's shape - its size, no engine or wing of its own

    std::unique_ptr<Exhaust> exhaust_;
    std::unique_ptr<TireShaderLibrary> tireShaders_;
    std::unique_ptr<TacviewEntityShaderLibrary> tacviewShaders_;
    bool exhaustOn_ = false;
    bool suppressStaticExhaust_ = false;
    bool tacviewEnabled_ = false;
    TacviewCamera tacviewCamera_{};
    std::vector<TacviewForce> slotForce_;
    std::vector<double> slotVisualScale_;
    std::vector<vsg::ref_ptr<vsg::StateGroup>> slotTacviewState_;
    std::vector<vsg::ref_ptr<vsg::vec4Array>> slotTacviewUbo_;
    std::vector<ShownFlame> shownFlames_;
    std::vector<vsg::dmat4> liveInModelScratch_;
    float daylight_ = 1.0f;
    vsg::dvec3 sunDirEcef_{0.0, 0.0, 1.0};
    GroundQuery groundQuery_;
    GroundQuery carrierDeckQuery_;
    vsg::ref_ptr<vsg::EllipsoidModel> ellipsoid_;
    std::vector<unsigned char> flameCompiled_; ///< per slot and engine: compiled by compiler_
    /// per slot: the stores drawn on its stations (a switch over them, masked as the vehicle is), what they are, and
    /// the stations whose carriage shows
    std::vector<vsg::ref_ptr<vsg::Switch>> storeSwitch_;
    std::vector<std::vector<Carried>> carried_;
    std::vector<std::vector<int>> stationsShown_;
    std::vector<std::map<int, double>> bayOpen_; ///< per slot: each bay's doors' opening
    std::vector<double> tailhookPos_;            ///< per slot: arrester tailhook deployed fraction (0 stowed .. 1 deployed)
    std::vector<unsigned char> refuelBoomActive_; ///< per slot: 1 while live flying boom deploys (hides fsim:stowed_boom)

    vsg::ref_ptr<vsg::Group> root_;
    std::vector<vsg::ref_ptr<vsg::MatrixTransform>> transforms_;
    std::vector<vsg::ref_ptr<vsg::Switch>> highlight_;
    int selected_ = -1;
    std::vector<unsigned char> visible_;
    std::vector<unsigned char> hullRetired_;
    struct DeformState {
        float overallDamage = 0.0f;
        float scorchIntensity = 0.0f;
        std::array<float, 5> sectionDamage{}; ///< 0=nose, 1=centre, 2=left-wing, 3=right-wing, 4=tail
        std::uint32_t seed = 0;
        bool meshDeformed = false;
        float appliedDeform = 0.0f;
    };
    std::vector<DeformState> deform_;
    std::vector<double> cgGroundOffsetM_;
    std::vector<unsigned char> cgGroundHasOffset_;
    std::vector<double> cgGroundLastSimTimeS_;
    void applyPlasticMeshDeformation(std::size_t index);
    std::vector<std::map<std::uint32_t,double>> finAngles_;
    struct FinFrame {
        double clock=0;
        std::uint32_t entity=0;
        std::uint64_t generation=0;
        std::map<std::uint32_t,double> angles;
    };
    std::vector<std::deque<FinFrame>> finHistory_;
    double finRenderClock_=std::numeric_limits<double>::quiet_NaN();
    bool finInterpolate_=true;
    void rememberWeaponControls(const ms::WeaponControlSnapshotV1& sample,double clock);
    void sampleWeaponControls(std::size_t slot,double clock);
    std::vector<vsg::Mask> onMask_;
    vsg::Animations animations_;
    void applySwitch(std::size_t index);
    void updateFlameSwitches();
    void updateTacviewUbo(std::size_t index);
    void buildSlotTacviewNode(std::size_t index, const Model& m);

    // Segmentation copy: one transform per slot mirroring transforms_, each
    // holding a Switch over a StateGroup that paints the slot's id colour.
    vsg::ref_ptr<vsg::Group> segRoot_;
    std::vector<vsg::ref_ptr<vsg::MatrixTransform>> segTransforms_;
    std::vector<vsg::ref_ptr<vsg::Switch>> segSwitch_;
    std::vector<vsg::ref_ptr<vsg::StateGroup>> segState_;

    // 4-frame deferred GPU retirement ring: replaced vehicle subgraphs, store groups, wheel UBOs,
    // and deformed meshes stay alive for 4 complete frames (> 3-frame swapchain/command-buffer depth)
    // so live VkBuffer/VkDescriptorSet handles are never destroyed or recycled while still in flight.
    static constexpr std::size_t kRetireFrames = 4u;
    std::array<std::vector<vsg::ref_ptr<vsg::Object>>, kRetireFrames> retireRing_{};
    std::size_t retireSlot_ = 0u;
    void retireObject(vsg::ref_ptr<vsg::Object> obj);
    void advanceRetireRing();
};

} // namespace fsim::world
