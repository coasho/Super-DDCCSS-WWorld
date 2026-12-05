#pragma once

#include "foundation/core/Span.h"
#include "fsim/VehicleState.h"

#include <vsg/all.h>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

namespace fsim::world {

/// Color-mapping schemes for Tacview-style 3-D flight ribbons and altitude curtains.
enum class TacviewColorMode : int {
    Faction = 0,  ///< Blue/Red force affiliation + weapon gold
    Mach = 1,     ///< Speed gradient by Mach number (0.3 .. 2.2+)
    Altitude = 2, ///< Altitude MSL gradient (0 .. 20 km)
    LoadG = 3,    ///< Normal load factor gradient (1G .. 9G)
};

/// Affiliation / entity role palette for Tacview-style ribbons.
enum class TacviewSide : std::uint8_t {
    Neutral = 0,
    Blue = 1,
    Red = 2,
    Weapon = 3,
};

/// Tacview-style 3-D tactical trajectory renderer:
/// - Roll-banked semi-transparent attitude flight ribbons (wing-span strip showing bank/pitch history)
/// - Crisp trajectory centerline spine readable at 40+ km BVR distances
/// - Vertical altitude curtain & periodic drop-lines to ground/MSL datum with ground footprint marker
/// - Adaptive high-contrast 3-D tactical ground reference grid & concentric range rings
///
/// Always records lightweight history samples while live so toggling into Tacview mode mid-flight
/// immediately reveals the recent trajectory, while keeping GPU draw/upload cost at 0 ms when hidden.
class TacviewRibbon {
public:
    TacviewRibbon(std::size_t vehicles,
                  std::size_t maxSamples = 900,
                  double sampleIntervalS = 0.20,
                  vsg::ref_ptr<const vsg::Options> options = {});

    vsg::ref_ptr<vsg::Node> node() const { return root_; }

    /// Master visibility switch (when false, GPU switch is OFF -> 0 ms render cost).
    void setVisible(bool on) noexcept;
    bool visible() const noexcept { return visible_; }

    void setShowRibbon(bool on) noexcept;
    bool showRibbon() const noexcept { return showRibbon_; }

    void setShowCurtain(bool on) noexcept;
    bool showCurtain() const noexcept { return showCurtain_; }

    void setShowGrid(bool on) noexcept;
    bool showGrid() const noexcept { return showGrid_; }

    void setColorMode(TacviewColorMode mode) noexcept;
    TacviewColorMode colorMode() const noexcept { return colorMode_; }

    void setHistorySeconds(double seconds) noexcept;
    double historySeconds() const noexcept { return historySeconds_; }

    void setSelected(int index) noexcept { selected_ = index; }
    int selected() const noexcept { return selected_; }

    void setSlotSide(std::size_t index, TacviewSide side) noexcept;
    void setSlotWingspan(std::size_t index, double wingspanM) noexcept;
    using GroundQuery = std::function<std::optional<double>(double latRad, double lonRad)>;
    void setGroundQuery(GroundQuery query) {
        groundQuery_ = std::move(query);
        gridDirty_ = true;
    }
    /// Toggle display of a single slot without discarding its history (Fog-of-War isolation).
    void setSlotVisible(std::size_t index, bool visible) noexcept;
    /// Enable/disable a slot (disabling clears its history).
    void setEnabled(std::size_t index, bool enabled);
    /// Discard all ribbon samples and clocks (call on replay seek, loop, or world reset).
    void clear();

    /// Ingest latest vehicle states and rebuild visible GPU geometry when visible().
    void update(Span<const sim::VehicleState> states,
                double simTime,
                const vsg::dvec3& eyeEcef,
                const vsg::dvec3& focusEcef,
                double groundDatumM = 0.0,
                const vsg::EllipsoidModel* ellipsoid = nullptr);

    /// Pure deterministic RGBA color mapping (linear/sRGB-safe 0..1 floats) for tests & shaders.
    static vsg::vec4 evaluateColor(TacviewColorMode mode,
                                   TacviewSide side,
                                   float mach,
                                   float altitudeMslM,
                                   float loadFactorG,
                                   bool selected) noexcept;

    // Read-only inspection helpers for CPU-only unit tests (no Vulkan device needed).
    std::size_t sampleCount(std::size_t index) const noexcept;
    std::uint32_t ribbonVertexCount(std::size_t index) const noexcept;
    std::uint32_t spineVertexCount(std::size_t index) const noexcept;
    std::uint32_t curtainVertexCount(std::size_t index) const noexcept;
    std::uint32_t dropLineVertexCount(std::size_t index) const noexcept;
    std::uint32_t gridLineVertexCount() const noexcept;
    double activeGridSpacingM() const noexcept { return activeGridSpacingM_; }
    vsg::ref_ptr<const vsg::vec3Array> ribbonVertices(std::size_t index) const noexcept;
    vsg::ref_ptr<const vsg::vec4Array> ribbonColors(std::size_t index) const noexcept;
    vsg::ref_ptr<const vsg::vec3Array> dropLineVertices(std::size_t index) const noexcept;
    vsg::dvec3 origin(std::size_t index) const noexcept;

private:
    struct Sample {
        vsg::dvec3 posEcef{0.0, 0.0, 0.0};
        vsg::dvec3 rightEcef{1.0, 0.0, 0.0};
        vsg::dvec3 groundEcef{0.0, 0.0, 0.0};
        double simTime = 0.0;
        float mach = 0.0f;
        float altitudeMslM = 0.0f;
        float loadFactorG = 1.0f;
    };

    struct Slot {
        vsg::ref_ptr<vsg::Switch> slotSwitch;
        vsg::ref_ptr<vsg::MatrixTransform> transform;
        vsg::ref_ptr<vsg::Switch> ribbonSwitch;
        vsg::ref_ptr<vsg::Switch> curtainSwitch;

        vsg::ref_ptr<vsg::vec3Array> ribbonVerts;
        vsg::ref_ptr<vsg::vec4Array> ribbonCols;
        vsg::ref_ptr<vsg::VertexDraw> ribbonDraw;

        vsg::ref_ptr<vsg::vec3Array> spineVerts;
        vsg::ref_ptr<vsg::vec4Array> spineCols;
        vsg::ref_ptr<vsg::VertexDraw> spineDraw;

        vsg::ref_ptr<vsg::vec3Array> curtainVerts;
        vsg::ref_ptr<vsg::vec4Array> curtainCols;
        vsg::ref_ptr<vsg::VertexDraw> curtainDraw;

        vsg::ref_ptr<vsg::vec3Array> dropVerts;
        vsg::ref_ptr<vsg::vec4Array> dropCols;
        vsg::ref_ptr<vsg::VertexDraw> dropDraw;

        std::vector<Sample> ring;
        std::size_t head = 0;
        std::size_t count = 0;
        Sample liveHead{};
        bool hasLiveHead = false;
        vsg::dvec3 origin{0.0, 0.0, 0.0};
        bool originSet = false;
        vsg::dvec3 lastCommitDir{0.0, 0.0, 0.0};
        vsg::dvec3 lastCommitRight{0.0, 0.0, 0.0};
        double lastCommitTime = -1.0;

        TacviewSide side = TacviewSide::Neutral;
        double wingspanM = 14.0;
        double lastEyeDist = -1.0;
        bool enabled = true;
        bool slotVisible = true;
        bool dirtyGeom = true;
    };

    void clearSlot(Slot& s) noexcept;
    void rewriteSlot(Slot& s, double simTime, const vsg::dvec3& eyeEcef, bool selected);
    void rebuildGrid(const vsg::dvec3& eyeEcef, const vsg::dvec3& focusEcef,
                     double groundDatumM, const vsg::EllipsoidModel* ellipsoid);

    vsg::ref_ptr<vsg::Switch> root_;
    vsg::ref_ptr<vsg::Group> slotsGroup_;
    vsg::ref_ptr<vsg::Switch> gridSwitch_;
    vsg::ref_ptr<vsg::MatrixTransform> gridTransform_;
    vsg::ref_ptr<vsg::vec3Array> gridFloorVerts_;
    vsg::ref_ptr<vsg::vec4Array> gridFloorCols_;
    vsg::ref_ptr<vsg::VertexDraw> gridFloorDraw_;
    vsg::ref_ptr<vsg::vec3Array> gridLineVerts_;
    vsg::ref_ptr<vsg::vec4Array> gridLineCols_;
    vsg::ref_ptr<vsg::VertexDraw> gridLineDraw_;

    std::vector<Slot> slots_;
    std::vector<Sample> scratch_;
    std::size_t maxSamples_ = 900;
    std::size_t maxRibbonVerts_ = 0;
    std::size_t maxSpineVerts_ = 0;
    std::size_t maxCurtainVerts_ = 0;
    std::size_t maxDropVerts_ = 0;
    double interval_ = 0.20;
    double historySeconds_ = 60.0;
    double lastSampleTime_ = -1.0;
    int selected_ = -1;
    int lastSelected_ = -1;
    TacviewColorMode colorMode_ = TacviewColorMode::Faction;
    bool visible_ = false;
    bool showRibbon_ = true;
    bool showCurtain_ = true;
    bool showGrid_ = true;
    bool gridDirty_ = true;
    vsg::dvec3 lastGridAnchor_{0.0, 0.0, 0.0};
    double activeGridSpacingM_ = 10000.0;
    GroundQuery groundQuery_;
};

} // namespace fsim::world
