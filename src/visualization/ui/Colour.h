#pragma once

// Colours for the ImGui layers, given as sRGB - as everyone picks them - and made what the render target takes.

#include <vsgImGui/imgui.h>

#include <algorithm>
#include <cmath>

namespace fsim::ui {

/// Effective UI layout scale factor: stays consistent whether the viewer rasterized a native
/// high-DPI TrueType font (FontGlobalScale == 1, FontSize ~ 21*dpi) or a headless test scaled
/// the default 13 px bitmap font via FontGlobalScale.
inline float uiScale() noexcept {
    const float byFont = ImGui::GetFontSize() / 16.0f;
    const float byGlobal = ImGui::GetIO().FontGlobalScale;
    return std::max({byFont, byGlobal, 0.75f});
}

/// Whether the ImGui renderer writes to an sRGB target, its style's colours made linear for it (the dark style's window
/// background, 0.06, is then some 0.005): colours given here are sRGB, and made linear likewise.
inline bool linearTarget() { return ImGui::GetStyle().Colors[ImGuiCol_WindowBg].x < 0.03f; }

inline float toLinear(float c) { return c <= 0.04045f ? c / 12.92f : std::pow((c + 0.055f) / 1.055f, 2.4f); }

inline ImVec4 tint(float r, float g, float b, float a = 1.0f) {
    if (!linearTarget()) return ImVec4(r, g, b, a);
    return ImVec4(toLinear(r), toLinear(g), toLinear(b), a);
}

inline ImU32 colour(int r, int g, int b, int a = 255) {
    return ImGui::ColorConvertFloat4ToU32(tint(static_cast<float>(r) / 255.0f, static_cast<float>(g) / 255.0f, static_cast<float>(b) / 255.0f,
                                               static_cast<float>(a) / 255.0f));
}

/// A caution's amber and a warning's red, as text: a state that wants watching, and one that wants acting on.
inline ImVec4 cautionText() { return tint(1.0f, 0.78f, 0.25f); }
inline ImVec4 warningText() { return tint(1.0f, 0.38f, 0.32f); }

/// Aerospace Command Center design tokens (sRGB converted cleanly for linear swapchains).
namespace palette {
inline ImU32 backdropScrim(int a = 194) { return colour(5, 9, 16, a); }
inline ImU32 surfaceObsidian(int a = 248) { return colour(11, 17, 30, a); }
inline ImU32 surfaceElevated(int a = 244) { return colour(17, 27, 46, a); }
inline ImU32 surfaceHover(int a = 248) { return colour(24, 38, 64, a); }
inline ImU32 surfaceInset(int a = 245) { return colour(8, 14, 25, a); }
inline ImU32 editorBg(int a = 255) { return colour(7, 11, 18, a); }
inline ImU32 editorGutter(int a = 255) { return colour(10, 15, 25, a); }
inline ImU32 editorConsoleBg(int a = 255) { return colour(6, 9, 15, a); }
inline ImU32 hairline(int a = 255) { return colour(34, 50, 76, a); }
inline ImU32 hairlineBright(int a = 220) { return colour(58, 92, 134, a); }
inline ImU32 accentCyan(int a = 255) { return colour(56, 189, 248, a); }
inline ImU32 accentCyanSoft(int a = 60) { return colour(56, 189, 248, a); }
inline ImU32 accentGold(int a = 255) { return colour(245, 185, 66, a); }
inline ImU32 accentAmber(int a = 255) { return colour(245, 179, 52, a); }
inline ImU32 accentEmerald(int a = 255) { return colour(52, 211, 153, a); }
inline ImU32 liveEmeraldBg(int a = 228) { return colour(12, 54, 42, a); }
inline ImU32 replayAmberBg(int a = 228) { return colour(64, 42, 12, a); }
inline ImU32 dangerRed(int a = 255) { return colour(244, 86, 92, a); }
inline ImU32 forceBlue(int a = 255) { return colour(56, 182, 255, a); }
inline ImU32 forceRed(int a = 255) { return colour(255, 94, 98, a); }
inline ImU32 textPrimary(int a = 255) { return colour(242, 247, 255, a); }
inline ImU32 textSecondary(int a = 255) { return colour(158, 178, 204, a); }
inline ImU32 textMuted(int a = 255) { return colour(112, 134, 162, a); }
} // namespace palette

} // namespace fsim::ui
