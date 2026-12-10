#include "visualization/ui/ViewerPrefs.h"

#include "foundation/core/Json.h"
#include "foundation/core/Log.h"
#include "visualization/scene/CameraController.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>

namespace fsim::ui {

namespace {

bool nearlyEqual(double a, double b, double eps) noexcept {
    return std::abs(a - b) <= eps;
}

std::string jsonEscape(std::string_view s) {
    std::string out;
    out.reserve(s.size() + 8u);
    for (char rawCh : s) {
        const unsigned char ch = static_cast<unsigned char>(rawCh);
        switch (ch) {
        case '"':  out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
            if (ch < 0x20u) {
                char hex[8];
                std::snprintf(hex, sizeof hex, "\\u%04x", static_cast<unsigned>(ch));
                out += hex;
            } else {
                out.push_back(static_cast<char>(ch));
            }
            break;
        }
    }
    return out;
}

} // namespace

bool ViewerPrefs::operator==(const ViewerPrefs& o) const noexcept {
    return cameraMode == o.cameraMode &&
           alignCameraWithNose == o.alignCameraWithNose &&
           followLaunchedWeapon == o.followLaunchedWeapon &&
           tacticalOverlayMask == o.tacticalOverlayMask &&
           clearCloudsAboveEntities == o.clearCloudsAboveEntities &&
           workspacePreset == o.workspacePreset &&
           customPanelMask == o.customPanelMask &&
           nearlyEqual(panelScale, o.panelScale, 1e-3) &&
           nearlyEqual(rightDockWidthPx, o.rightDockWidthPx, 0.25) &&
           nearlyEqual(bottomTrayHeightPx, o.bottomTrayHeightPx, 0.25) &&
           nearlyEqual(bottomSplitFrac, o.bottomSplitFrac, 1e-3) &&
           nearlyEqual(solarLocalHours, o.solarLocalHours, 1e-3) &&
           fogOfWarMode == o.fogOfWarMode &&
           eoirBlackHot == o.eoirBlackHot &&
           engineeringOverlayMask == o.engineeringOverlayMask &&
           renderResolution == o.renderResolution &&
           viewMode == o.viewMode &&
           tacviewFlags == o.tacviewFlags &&
           ribbonColorMode == o.ribbonColorMode &&
           nearlyEqual(ribbonLengthSeconds, o.ribbonLengthSeconds, 0.25) &&
           manualStripClouds == o.manualStripClouds &&
           manualStripSmoke == o.manualStripSmoke &&
           manualFlightRibbons == o.manualFlightRibbons &&
           rightDockLayout == o.rightDockLayout &&
           nearlyEqual(audioVolume, o.audioVolume, 1e-3) &&
           audioMuted == o.audioMuted &&
           audioRwrEnabled == o.audioRwrEnabled &&
           externalEditorPath == o.externalEditorPath &&
           externalEditorArgs == o.externalEditorArgs;
}

ViewerPrefs sanitizeViewerPrefs(ViewerPrefs p) noexcept {
    p.cameraMode = std::clamp(p.cameraMode, 0, world::CameraController::kModeCount - 1);
    p.tacticalOverlayMask &= kOverlayAll;
    p.workspacePreset = std::clamp(p.workspacePreset, 0, kWorkspacePresetCount - 1);
    p.customPanelMask = normalizePanelMask(p.customPanelMask);
    p.panelScale = std::isfinite(p.panelScale) ? std::clamp(p.panelScale, 0.75f, 1.35f) : 1.0f;
    p.rightDockWidthPx = std::isfinite(p.rightDockWidthPx) ? std::clamp(p.rightDockWidthPx, 280.0f, 640.0f) : 380.0f;
    p.bottomTrayHeightPx = std::isfinite(p.bottomTrayHeightPx) ? std::clamp(p.bottomTrayHeightPx, 130.0f, 440.0f) : 220.0f;
    p.bottomSplitFrac = std::isfinite(p.bottomSplitFrac) ? std::clamp(p.bottomSplitFrac, 0.32f, 0.84f) : 0.62f;
    p.fogOfWarMode = std::clamp(p.fogOfWarMode, 0, kFogOfWarModeCount - 1);
    p.engineeringOverlayMask &= kEngAll;
    p.renderResolution = std::clamp(p.renderResolution, 0, kRenderResolutionPresetCount - 1);
    p.viewMode = std::clamp(p.viewMode, 0, kViewModeCount - 1);
    p.tacviewFlags &= kTacviewAllFlags;
    p.ribbonColorMode = std::clamp(p.ribbonColorMode, 0, kRibbonColorModeCount - 1);
    p.ribbonLengthSeconds = std::isfinite(p.ribbonLengthSeconds) ? std::clamp(p.ribbonLengthSeconds, 5.0f, 240.0f) : 60.0f;
    p.audioVolume = std::isfinite(p.audioVolume) ? std::clamp(p.audioVolume, 0.0f, 1.0f) : 0.70f;
    if (!std::isfinite(p.solarLocalHours)) {
        p.solarLocalHours = 13.5;
    } else if (p.solarLocalHours < 0.0) {
        p.solarLocalHours = -1.0; // real-time UTC
    } else {
        p.solarLocalHours = std::fmod(p.solarLocalHours, 24.0);
        if (p.solarLocalHours < 0.0) p.solarLocalHours += 24.0;
    }
    try {
        p.rightDockLayout = sanitizeRightDockLayout(std::move(p.rightDockLayout));
    } catch (...) {
    }
    auto trimCap = [](std::string& str, std::size_t maxLen) {
        std::size_t a = 0;
        while (a < str.size() && (str[a] == ' ' || str[a] == '\t' || str[a] == '\r' || str[a] == '\n')) ++a;
        std::size_t b = str.size();
        while (b > a && (str[b - 1] == ' ' || str[b - 1] == '\t' || str[b - 1] == '\r' || str[b - 1] == '\n')) --b;
        str = str.substr(a, std::min(maxLen, b - a));
    };
    try {
        trimCap(p.externalEditorPath, 1024u);
        trimCap(p.externalEditorArgs, 512u);
    } catch (...) {
    }
    return p;
}

ViewerPrefs captureViewerPrefs(const ViewerControls& controls, double fallbackSolarHours) noexcept {
    ViewerPrefs p;
    p.cameraMode = controls.cameraMode.load(std::memory_order_relaxed);
    p.alignCameraWithNose = controls.alignCameraWithNose.load(std::memory_order_relaxed);
    p.followLaunchedWeapon = controls.followLaunchedWeapon.load(std::memory_order_relaxed);
    p.tacticalOverlayMask = controls.tacticalOverlayMask.load(std::memory_order_relaxed);
    p.clearCloudsAboveEntities = controls.clearCloudsAboveEntities.load(std::memory_order_relaxed);
    p.workspacePreset = controls.workspacePreset.load(std::memory_order_relaxed);
    p.customPanelMask = controls.customPanelMask.load(std::memory_order_relaxed);
    p.panelScale = controls.panelScale.load(std::memory_order_relaxed);
    p.rightDockWidthPx = controls.rightDockWidthPx.load(std::memory_order_relaxed);
    p.bottomTrayHeightPx = controls.bottomTrayHeightPx.load(std::memory_order_relaxed);
    p.bottomSplitFrac = controls.bottomSplitFrac.load(std::memory_order_relaxed);
    p.fogOfWarMode = controls.fogOfWarMode.load(std::memory_order_relaxed);
    p.eoirBlackHot = controls.eoirBlackHot.load(std::memory_order_relaxed);
    p.engineeringOverlayMask = controls.engineeringOverlayMask.load(std::memory_order_relaxed);
    p.renderResolution = controls.renderResolution.load(std::memory_order_relaxed);
    p.viewMode = controls.viewMode.load(std::memory_order_relaxed);
    p.tacviewFlags = controls.tacviewFlags.load(std::memory_order_relaxed);
    p.ribbonColorMode = controls.ribbonColorMode.load(std::memory_order_relaxed);
    p.ribbonLengthSeconds = controls.ribbonLengthSeconds.load(std::memory_order_relaxed);
    p.manualStripClouds = controls.manualStripClouds.load(std::memory_order_relaxed);
    p.manualStripSmoke = controls.manualStripSmoke.load(std::memory_order_relaxed);
    p.manualFlightRibbons = controls.manualFlightRibbons.load(std::memory_order_relaxed);
    p.audioVolume = controls.audioVolume.load(std::memory_order_relaxed);
    p.audioMuted = controls.audioMuted.load(std::memory_order_relaxed);
    p.audioRwrEnabled = controls.audioRwrEnabled.load(std::memory_order_relaxed);
    const double rawSolar = controls.solarLocalHours.load(std::memory_order_relaxed);
    p.solarLocalHours = (rawSolar <= -1.5) ? fallbackSolarHours : rawSolar;
    return sanitizeViewerPrefs(p);
}

void applyViewerPrefs(const ViewerPrefs& prefs, ViewerControls& controls) noexcept {
    const ViewerPrefs s = sanitizeViewerPrefs(prefs);
    controls.cameraMode.store(s.cameraMode, std::memory_order_relaxed);
    controls.alignCameraWithNose.store(s.alignCameraWithNose, std::memory_order_relaxed);
    controls.followLaunchedWeapon.store(s.followLaunchedWeapon, std::memory_order_relaxed);
    controls.tacticalOverlayMask.store(s.tacticalOverlayMask, std::memory_order_relaxed);
    controls.clearCloudsAboveEntities.store(s.clearCloudsAboveEntities, std::memory_order_relaxed);
    controls.workspacePreset.store(s.workspacePreset, std::memory_order_relaxed);
    controls.customPanelMask.store(s.customPanelMask, std::memory_order_relaxed);
    controls.panelScale.store(s.panelScale, std::memory_order_relaxed);
    controls.rightDockWidthPx.store(s.rightDockWidthPx, std::memory_order_relaxed);
    controls.bottomTrayHeightPx.store(s.bottomTrayHeightPx, std::memory_order_relaxed);
    controls.bottomSplitFrac.store(s.bottomSplitFrac, std::memory_order_relaxed);
    controls.fogOfWarMode.store(s.fogOfWarMode, std::memory_order_relaxed);
    controls.eoirBlackHot.store(s.eoirBlackHot, std::memory_order_relaxed);
    controls.engineeringOverlayMask.store(s.engineeringOverlayMask, std::memory_order_relaxed);
    controls.renderResolution.store(s.renderResolution, std::memory_order_relaxed);
    controls.viewMode.store(s.viewMode, std::memory_order_relaxed);
    controls.tacviewFlags.store(s.tacviewFlags, std::memory_order_relaxed);
    controls.ribbonColorMode.store(s.ribbonColorMode, std::memory_order_relaxed);
    controls.ribbonLengthSeconds.store(s.ribbonLengthSeconds, std::memory_order_relaxed);
    controls.manualStripClouds.store(s.manualStripClouds, std::memory_order_relaxed);
    controls.manualStripSmoke.store(s.manualStripSmoke, std::memory_order_relaxed);
    controls.manualFlightRibbons.store(s.manualFlightRibbons, std::memory_order_relaxed);
    controls.audioVolume.store(s.audioVolume, std::memory_order_relaxed);
    controls.audioMuted.store(s.audioMuted, std::memory_order_relaxed);
    controls.audioRwrEnabled.store(s.audioRwrEnabled, std::memory_order_relaxed);
    controls.solarLocalHours.store(s.solarLocalHours, std::memory_order_relaxed);
}

bool loadViewerPrefs(const std::filesystem::path& path, ViewerPrefs& out) noexcept {
    try {
        std::error_code ec;
        if (path.empty() || !std::filesystem::exists(path, ec)) return false;
        std::ifstream in(path, std::ios::binary);
        if (!in) return false;
        const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
        const core::Json doc = core::Json::parse(text, path.string());
        if (!doc.isObject()) return false;

        ViewerPrefs p = out;
        if (doc.has("cameraMode")) p.cameraMode = static_cast<int>(std::llround(doc.number("cameraMode", p.cameraMode)));
        if (doc.has("alignCameraWithNose")) p.alignCameraWithNose = doc.boolean("alignCameraWithNose", p.alignCameraWithNose);
        if (doc.has("followLaunchedWeapon")) p.followLaunchedWeapon = doc.boolean("followLaunchedWeapon", p.followLaunchedWeapon);
        if (doc.has("tacticalOverlayMask")) {
            const double v = doc.number("tacticalOverlayMask", static_cast<double>(p.tacticalOverlayMask));
            if (std::isfinite(v) && v >= 0.0) p.tacticalOverlayMask = static_cast<std::uint32_t>(std::llround(v));
        }
        if (doc.has("clearCloudsAboveEntities")) {
            p.clearCloudsAboveEntities = doc.boolean("clearCloudsAboveEntities", p.clearCloudsAboveEntities);
        }
        if (doc.has("workspacePreset")) {
            p.workspacePreset = static_cast<int>(std::llround(doc.number("workspacePreset", p.workspacePreset)));
        }
        if (doc.has("customPanelMask")) {
            const double v = doc.number("customPanelMask", static_cast<double>(p.customPanelMask));
            if (std::isfinite(v) && v >= 0.0) p.customPanelMask = static_cast<std::uint32_t>(std::llround(v));
        }
        if (doc.has("panelScale")) p.panelScale = static_cast<float>(doc.number("panelScale", p.panelScale));
        if (doc.has("rightDockWidthPx")) {
            p.rightDockWidthPx = static_cast<float>(doc.number("rightDockWidthPx", p.rightDockWidthPx));
        }
        if (doc.has("bottomTrayHeightPx")) {
            p.bottomTrayHeightPx = static_cast<float>(doc.number("bottomTrayHeightPx", p.bottomTrayHeightPx));
        }
        if (doc.has("bottomSplitFrac")) {
            p.bottomSplitFrac = static_cast<float>(doc.number("bottomSplitFrac", p.bottomSplitFrac));
        }
        if (doc.has("rightDockLayout") && doc.child("rightDockLayout").isObject()) {
            const auto& rdl = doc.child("rightDockLayout");
            RightDockLayout parsed;
            parsed.activeTab = static_cast<int>(std::llround(rdl.number("activeTab", 0)));
            if (rdl.has("tabs") && rdl.child("tabs").isArray()) {
                for (const auto& tNode : rdl.child("tabs").asArray()) {
                    if (!tNode.isObject()) continue;
                    RightDockTabConfig tab;
                    tab.title = tNode.string("title", "");
                    if (tNode.has("widgets") && tNode.child("widgets").isArray()) {
                        for (const auto& wNode : tNode.child("widgets").asArray()) {
                            if (!wNode.isObject()) continue;
                            const std::string key = wNode.string("id", "");
                            RightWidgetId wid = RightWidgetId::Hsd;
                            if (!rightWidgetIdFromKey(key, wid)) continue;
                            const float h = static_cast<float>(
                                wNode.number("heightPx", rightWidgetMeta(wid).defaultHeightPx));
                            tab.widgets.push_back(RightDockWidgetItem{wid, h});
                        }
                    }
                    parsed.tabs.push_back(std::move(tab));
                }
            }
            if (!parsed.tabs.empty()) {
                p.rightDockLayout = sanitizeRightDockLayout(std::move(parsed));
            }
        }
        if (doc.has("solarLocalHours")) p.solarLocalHours = doc.number("solarLocalHours", p.solarLocalHours);
        if (doc.has("fogOfWarMode")) p.fogOfWarMode = static_cast<int>(std::llround(doc.number("fogOfWarMode", p.fogOfWarMode)));
        if (doc.has("eoirBlackHot")) p.eoirBlackHot = doc.boolean("eoirBlackHot", p.eoirBlackHot);
        if (doc.has("engineeringOverlayMask")) {
            const double v = doc.number("engineeringOverlayMask", static_cast<double>(p.engineeringOverlayMask));
            if (std::isfinite(v) && v >= 0.0) p.engineeringOverlayMask = static_cast<std::uint32_t>(std::llround(v));
        }
        if (doc.has("renderResolution")) {
            p.renderResolution = static_cast<int>(std::llround(doc.number("renderResolution", p.renderResolution)));
        }
        if (doc.has("viewMode")) {
            p.viewMode = static_cast<int>(std::llround(doc.number("viewMode", p.viewMode)));
        }
        if (doc.has("tacviewFlags")) {
            const double v = doc.number("tacviewFlags", static_cast<double>(p.tacviewFlags));
            if (std::isfinite(v) && v >= 0.0) p.tacviewFlags = static_cast<std::uint32_t>(std::llround(v));
        }
        if (doc.has("ribbonColorMode")) {
            p.ribbonColorMode = static_cast<int>(std::llround(doc.number("ribbonColorMode", p.ribbonColorMode)));
        }
        if (doc.has("ribbonLengthSeconds")) {
            p.ribbonLengthSeconds = static_cast<float>(doc.number("ribbonLengthSeconds", p.ribbonLengthSeconds));
        }
        if (doc.has("manualStripClouds")) {
            p.manualStripClouds = doc.boolean("manualStripClouds", p.manualStripClouds);
        }
        if (doc.has("manualStripSmoke")) {
            p.manualStripSmoke = doc.boolean("manualStripSmoke", p.manualStripSmoke);
        }
        if (doc.has("manualFlightRibbons")) {
            p.manualFlightRibbons = doc.boolean("manualFlightRibbons", p.manualFlightRibbons);
        }
        if (doc.has("audioVolume")) {
            p.audioVolume = static_cast<float>(doc.number("audioVolume", p.audioVolume));
        }
        if (doc.has("audioMuted")) {
            p.audioMuted = doc.boolean("audioMuted", p.audioMuted);
        }
        if (doc.has("audioRwrEnabled")) {
            p.audioRwrEnabled = doc.boolean("audioRwrEnabled", p.audioRwrEnabled);
        }
        if (doc.has("externalEditorPath")) {
            p.externalEditorPath = doc.string("externalEditorPath", p.externalEditorPath);
        }
        if (doc.has("externalEditorArgs")) {
            p.externalEditorArgs = doc.string("externalEditorArgs", p.externalEditorArgs);
        }

        out = sanitizeViewerPrefs(p);
        return true;
    } catch (const std::exception& e) {
        LOG_WARN("ui") << "ignoring viewer prefs " << path.string() << ": " << e.what();
        return false;
    } catch (...) {
        return false;
    }
}

bool saveViewerPrefs(const std::filesystem::path& path, const ViewerPrefs& prefs) noexcept {
    try {
        if (path.empty()) return false;
        const ViewerPrefs s = sanitizeViewerPrefs(prefs);
        std::error_code ec;
        if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path(), ec);

        char buf[1600];
        const int n = std::snprintf(
            buf, sizeof buf,
            "{\n"
            "  \"version\": 2,\n"
            "  \"cameraMode\": %d,\n"
            "  \"alignCameraWithNose\": %s,\n"
            "  \"followLaunchedWeapon\": %s,\n"
            "  \"tacticalOverlayMask\": %u,\n"
            "  \"clearCloudsAboveEntities\": %s,\n"
            "  \"workspacePreset\": %d,\n"
            "  \"customPanelMask\": %u,\n"
            "  \"panelScale\": %.3f,\n"
            "  \"rightDockWidthPx\": %.1f,\n"
            "  \"bottomTrayHeightPx\": %.1f,\n"
            "  \"bottomSplitFrac\": %.3f,\n"
            "  \"solarLocalHours\": %.3f,\n"
            "  \"fogOfWarMode\": %d,\n"
            "  \"eoirBlackHot\": %s,\n"
            "  \"engineeringOverlayMask\": %u,\n"
            "  \"renderResolution\": %d,\n"
            "  \"viewMode\": %d,\n"
            "  \"tacviewFlags\": %u,\n"
            "  \"ribbonColorMode\": %d,\n"
            "  \"ribbonLengthSeconds\": %.1f,\n"
            "  \"manualStripClouds\": %s,\n"
            "  \"manualStripSmoke\": %s,\n"
            "  \"manualFlightRibbons\": %s,\n"
            "  \"rightDockLayout\": {\n"
            "    \"activeTab\": %d,\n"
            "    \"tabs\": [\n",
            s.cameraMode,
            s.alignCameraWithNose ? "true" : "false",
            s.followLaunchedWeapon ? "true" : "false",
            static_cast<unsigned>(s.tacticalOverlayMask),
            s.clearCloudsAboveEntities ? "true" : "false",
            s.workspacePreset,
            static_cast<unsigned>(s.customPanelMask),
            static_cast<double>(s.panelScale),
            static_cast<double>(s.rightDockWidthPx),
            static_cast<double>(s.bottomTrayHeightPx),
            static_cast<double>(s.bottomSplitFrac),
            s.solarLocalHours,
            s.fogOfWarMode,
            s.eoirBlackHot ? "true" : "false",
            static_cast<unsigned>(s.engineeringOverlayMask),
            s.renderResolution,
            s.viewMode,
            static_cast<unsigned>(s.tacviewFlags),
            s.ribbonColorMode,
            static_cast<double>(s.ribbonLengthSeconds),
            s.manualStripClouds ? "true" : "false",
            s.manualStripSmoke ? "true" : "false",
            s.manualFlightRibbons ? "true" : "false",
            s.rightDockLayout.activeTab);
        if (n <= 0 || static_cast<std::size_t>(n) >= sizeof buf) return false;
        std::string payload(buf, static_cast<std::size_t>(n));
        for (std::size_t ti = 0; ti < s.rightDockLayout.tabs.size(); ++ti) {
            const auto& tab = s.rightDockLayout.tabs[ti];
            payload += "      {\"title\": \"" + jsonEscape(tab.title) + "\", \"widgets\": [";
            for (std::size_t wi = 0; wi < tab.widgets.size(); ++wi) {
                const auto& w = tab.widgets[wi];
                char wBuf[96];
                std::snprintf(wBuf, sizeof wBuf, "{\"id\": \"%s\", \"heightPx\": %.1f}",
                              rightWidgetMeta(w.id).key, static_cast<double>(w.heightPx));
                if (wi > 0u) payload += ", ";
                payload += wBuf;
            }
            payload += (ti + 1u < s.rightDockLayout.tabs.size()) ? "]},\n" : "]}\n";
        }
        payload += "    ]\n  },\n";
        {
            char audioBuf[160];
            std::snprintf(audioBuf, sizeof audioBuf,
                          "  \"audioVolume\": %.3f,\n"
                          "  \"audioMuted\": %s,\n"
                          "  \"audioRwrEnabled\": %s,\n",
                          static_cast<double>(s.audioVolume),
                          s.audioMuted ? "true" : "false",
                          s.audioRwrEnabled ? "true" : "false");
            payload += audioBuf;
        }
        payload += "  \"externalEditorPath\": \"" + jsonEscape(s.externalEditorPath) + "\",\n";
        payload += "  \"externalEditorArgs\": \"" + jsonEscape(s.externalEditorArgs) + "\"\n";
        payload += "}\n";

        std::filesystem::path tmp = path;
        tmp += ".tmp";
        {
            std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
            if (!out) return false;
            out.write(payload.data(), static_cast<std::streamsize>(payload.size()));
            out.flush();
            if (!out.good()) return false;
        }
        std::filesystem::rename(tmp, path, ec);
        if (ec) {
            // On Windows, rename fails if target exists in some std::filesystem implementations; replace explicitly.
            std::error_code ecRm;
            std::filesystem::remove(path, ecRm);
            ec.clear();
            std::filesystem::rename(tmp, path, ec);
            if (ec) {
                std::filesystem::remove(tmp, ecRm);
                return false;
            }
        }
        return true;
    } catch (...) {
        return false;
    }
}

} // namespace fsim::ui
