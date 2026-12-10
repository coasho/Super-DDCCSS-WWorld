#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

namespace fsim::ui {

/// Identifiers for every real-telemetry widget in the modular Right Dock Widget Library.
/// Every widget is backed strictly by genuine live SDK / IPC / simulation telemetry.
enum class RightWidgetId : int {
    Hsd = 0,            ///< Heading-up HSD tactical situation scope (Link 16 / fused / passive IRST)
    Radar = 1,          ///< Airborne AESA/rotodome B-Scope/PPI or focused missile seeker head
    RangeDoppler = 2,   ///< Native signal-level Range-Doppler CRT phosphor spectrum
    RwrEw = 3,          ///< Own-platform EA/DIRCM + 360° polar RWR threat ring & intercepts
    Pfd = 4,            ///< Cockpit Primary Flight Display (horizon, tapes, AoA, G, VSI)
    PropulsionFuel = 5, ///< Multi-engine N2/AB/nozzle or rotor RPM, thrust, fuel flow & live CG (B-33)
    AirframeGear = 6,   ///< Live 2-D control-surface schematic, rates, gear/tailhook & damage state
    WeaponsSms = 7,     ///< 5-D weapon DLZ/NEZ, LCOS/CCIP, SMS stores, gun magazine & active ordnance
    DatalinkC2 = 8,     ///< Link 16/DMS, C2 consent queue, Mode 5 IFF, GNSS/PNT & fused track table
    CarrierDeck = 9,    ///< Carrier 6-DOF hydrodynamics, sea state, true WOD, catapults & arresting wires
    AerialRefuel = 10,  ///< Live boom / probe-and-drogue refueling rigs, latch state & transfer rate
    EnvTerrain = 11,      ///< Atmosphere (OAT/pressure/wind/clouds/sun) + DEM terrain clearance / TAWS
    TelemetryCurves = 12, ///< Real-time & replay multi-series curves (Mach/Alt/G, target range/CPA, SNR/fuel)
    Count = 13,
};

inline constexpr int kRightWidgetCount = static_cast<int>(RightWidgetId::Count);
inline constexpr float kMinRightWidgetHeightPx = 130.0f;
inline constexpr float kMaxRightWidgetHeightPx = 640.0f;

struct RightWidgetMeta {
    RightWidgetId id = RightWidgetId::Hsd;
    const char* key = "";
    const char* titleZh = "";
    const char* categoryZh = "";
    const char* descZh = "";
    float defaultHeightPx = 240.0f;
    float minHeightPx = 150.0f;
};

inline const std::array<RightWidgetMeta, static_cast<std::size_t>(kRightWidgetCount)>& rightWidgetCatalog() noexcept {
    static constexpr std::array<RightWidgetMeta, static_cast<std::size_t>(kRightWidgetCount)> kCatalog{{
        {RightWidgetId::Hsd, "hsd", "HSD 战术态势图", "态势与感知",
         "航向向上战术态势、Link 16 友机、融合航迹协方差与被动 IRST 方位线", 285.0f, 180.0f},
        {RightWidgetId::Radar, "radar", "机载雷达 / 导引头", "态势与感知",
         "AESA/旋转雷达 B 显/PPI 或聚焦导弹导引头回波、干扰方位条与烧穿距离", 270.0f, 175.0f},
        {RightWidgetId::RangeDoppler, "range_doppler", "信号级距离-多普勒谱", "态势与感知",
         "原生信号级 R-D 荧光图、CFAR 检测峰与主瓣/高度杂波凹口", 240.0f, 170.0f},
        {RightWidgetId::RwrEw, "rwr_ew", "360° RWR 与电子战", "态势与感知",
         "本机 EA/DRFM/DIRCM 状态、360° 极坐标 RWR 威胁环与实时截获列表", 265.0f, 185.0f},
        {RightWidgetId::Pfd, "pfd", "主飞行仪表 (PFD)", "飞控与动力",
         "人工地平线、俯仰梯、滚转角、侧滑球与空速/马赫/迎角/过载/高度/升降率带", 235.0f, 170.0f},
        {RightWidgetId::PropulsionFuel, "propulsion_fuel", "动力推力与燃油质心", "飞控与动力",
         "多发 N2/加力/尾喷口或旋翼转速、总推力、燃油流量、留空时间与实时质心偏移", 225.0f, 160.0f},
        {RightWidgetId::AirframeGear, "airframe_gear", "舵面姿态与机体状态", "飞控与动力",
         "2-D 舵面偏转图、副翼/升降/方向/襟翼实测角、三轴角速率、起落架与战损状态", 225.0f, 165.0f},
        {RightWidgetId::WeaponsSms, "weapons_sms", "武器挂载与火控包线", "武器与链路",
         "5-D 导弹 DLZ/NEZ 射程条、机炮 LCOS / 炸弹 CCIP、弹舱挂点与机炮余弹", 245.0f, 165.0f},
        {RightWidgetId::DatalinkC2, "datalink_c2", "数据链与协同指控", "武器与链路",
         "Link 16/DMS、C2 武器释放待授权告警、Mode 5 IFF、GNSS 漂移与融合航迹表", 215.0f, 155.0f},
        {RightWidgetId::CarrierDeck, "carrier_deck", "航母水动力与甲板作业", "舰载与环境",
         "航母 6-DOF 水动力姿态、舵角/横倾、实时甲板风 (WOD)、弹射槽与阻拦索状态", 265.0f, 180.0f},
        {RightWidgetId::AerialRefuel, "aerial_refuel", "空中加油实时遥测", "舰载与环境",
         "硬管/软管加油编队对接状态、管长/偏角、实时输油率、累计输油量与相对间距", 220.0f, 155.0f},
        {RightWidgetId::EnvTerrain, "env_terrain", "大气环境与地形余度", "舰载与环境",
         "海平面/本地大气温压密、风速风向、云况太阳角与 DEM 地形高度/AGL 近地余度", 210.0f, 155.0f},
        {RightWidgetId::TelemetryCurves, "telemetry_curves", "遥测曲线分析", "态势与感知",
         "实时与回放多通道物理曲线：马赫数/高度/过载、目标斜距/接近率/脱靶量与雷达信噪比/燃油", 300.0f, 200.0f},
    }};
    return kCatalog;
}

inline const RightWidgetMeta& rightWidgetMeta(RightWidgetId id) noexcept {
    const auto& cat = rightWidgetCatalog();
    const int idx = std::clamp(static_cast<int>(id), 0, kRightWidgetCount - 1);
    return cat[static_cast<std::size_t>(idx)];
}

inline bool rightWidgetIdFromKey(std::string_view key, RightWidgetId& out) noexcept {
    for (const auto& m : rightWidgetCatalog()) {
        if (key == m.key) {
            out = m.id;
            return true;
        }
    }
    return false;
}

struct RightDockWidgetItem {
    RightWidgetId id = RightWidgetId::Hsd;
    float heightPx = 240.0f;

    bool operator==(const RightDockWidgetItem& o) const noexcept {
        return id == o.id && std::abs(heightPx - o.heightPx) <= 0.5f;
    }
    bool operator!=(const RightDockWidgetItem& o) const noexcept { return !(*this == o); }
};

struct RightDockTabConfig {
    std::string title;
    std::vector<RightDockWidgetItem> widgets;

    bool hasWidget(RightWidgetId id) const noexcept {
        for (const auto& w : widgets) {
            if (w.id == id) return true;
        }
        return false;
    }

    bool operator==(const RightDockTabConfig& o) const noexcept {
        return title == o.title && widgets == o.widgets;
    }
    bool operator!=(const RightDockTabConfig& o) const noexcept { return !(*this == o); }
};

struct RightDockLayout {
    std::vector<RightDockTabConfig> tabs;
    int activeTab = 0;

    bool operator==(const RightDockLayout& o) const noexcept {
        return activeTab == o.activeTab && tabs == o.tabs;
    }
    bool operator!=(const RightDockLayout& o) const noexcept { return !(*this == o); }
};

inline RightDockLayout defaultRightDockLayout() {
    RightDockLayout layout;
    layout.activeTab = 0;
    layout.tabs = {
        {"态势",
         {
             {RightWidgetId::Hsd, rightWidgetMeta(RightWidgetId::Hsd).defaultHeightPx},
             {RightWidgetId::Radar, rightWidgetMeta(RightWidgetId::Radar).defaultHeightPx},
             {RightWidgetId::RwrEw, rightWidgetMeta(RightWidgetId::RwrEw).defaultHeightPx},
         }},
        {"飞控",
         {
             {RightWidgetId::Pfd, rightWidgetMeta(RightWidgetId::Pfd).defaultHeightPx},
             {RightWidgetId::PropulsionFuel, rightWidgetMeta(RightWidgetId::PropulsionFuel).defaultHeightPx},
             {RightWidgetId::AirframeGear, rightWidgetMeta(RightWidgetId::AirframeGear).defaultHeightPx},
         }},
        {"火控",
         {
             {RightWidgetId::WeaponsSms, rightWidgetMeta(RightWidgetId::WeaponsSms).defaultHeightPx},
             {RightWidgetId::RangeDoppler, rightWidgetMeta(RightWidgetId::RangeDoppler).defaultHeightPx},
             {RightWidgetId::DatalinkC2, rightWidgetMeta(RightWidgetId::DatalinkC2).defaultHeightPx},
         }},
        {"舰载",
         {
             {RightWidgetId::CarrierDeck, rightWidgetMeta(RightWidgetId::CarrierDeck).defaultHeightPx},
             {RightWidgetId::AerialRefuel, rightWidgetMeta(RightWidgetId::AerialRefuel).defaultHeightPx},
             {RightWidgetId::EnvTerrain, rightWidgetMeta(RightWidgetId::EnvTerrain).defaultHeightPx},
         }},
        {"曲线",
         {
             {RightWidgetId::TelemetryCurves, rightWidgetMeta(RightWidgetId::TelemetryCurves).defaultHeightPx},
             {RightWidgetId::Pfd, rightWidgetMeta(RightWidgetId::Pfd).defaultHeightPx},
         }},
    };
    return layout;
}

inline RightDockLayout sanitizeRightDockLayout(RightDockLayout layout) {
    if (layout.tabs.empty()) {
        return defaultRightDockLayout();
    }
    if (layout.tabs.size() > 16u) {
        layout.tabs.resize(16u);
    }
    for (std::size_t ti = 0; ti < layout.tabs.size(); ++ti) {
        auto& tab = layout.tabs[ti];
        if (tab.title.empty()) {
            tab.title = "标签页 " + std::to_string(ti + 1u);
        }
        std::vector<RightDockWidgetItem> clean;
        clean.reserve(tab.widgets.size());
        std::array<bool, static_cast<std::size_t>(kRightWidgetCount)> seen{};
        for (const auto& w : tab.widgets) {
            const int wi = static_cast<int>(w.id);
            if (wi < 0 || wi >= kRightWidgetCount) continue;
            if (seen[static_cast<std::size_t>(wi)]) continue;
            seen[static_cast<std::size_t>(wi)] = true;
            const auto& meta = rightWidgetMeta(w.id);
            const float h = std::isfinite(w.heightPx)
                ? std::clamp(w.heightPx, std::max(kMinRightWidgetHeightPx, meta.minHeightPx), kMaxRightWidgetHeightPx)
                : meta.defaultHeightPx;
            clean.push_back(RightDockWidgetItem{w.id, h});
        }
        tab.widgets = std::move(clean);
    }
    layout.activeTab = std::clamp(layout.activeTab, 0, static_cast<int>(layout.tabs.size()) - 1);
    return layout;
}

} // namespace fsim::ui
