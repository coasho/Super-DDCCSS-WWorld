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

/// Pre-composite a foreground sRGB color over a background sRGB color in perceptual sRGB space and
/// convert the resulting opaque color cleanly for linear sRGB swapchains. Avoids Vulkan B8G8R8A8_SRGB
/// linear-blend wash-out where low-alpha white or cyan overlays lift dramatically brighter than intended.
inline ImU32 srgbMix(int bgR, int bgG, int bgB, int fgR, int fgG, int fgB, float t, int a = 255) {
    const float u = std::clamp(t, 0.0f, 1.0f);
    const int r = static_cast<int>(std::lround(static_cast<float>(bgR) + (static_cast<float>(fgR) - static_cast<float>(bgR)) * u));
    const int g = static_cast<int>(std::lround(static_cast<float>(bgG) + (static_cast<float>(fgG) - static_cast<float>(bgG)) * u));
    const int b = static_cast<int>(std::lround(static_cast<float>(bgB) + (static_cast<float>(fgB) - static_cast<float>(bgB)) * u));
    return colour(std::clamp(r, 0, 255), std::clamp(g, 0, 255), std::clamp(b, 0, 255), std::clamp(a, 0, 255));
}

inline ImVec4 srgbMixV4(int bgR, int bgG, int bgB, int fgR, int fgG, int fgB, float t, float a = 1.0f) {
    const float u = std::clamp(t, 0.0f, 1.0f);
    const float r = (static_cast<float>(bgR) + (static_cast<float>(fgR) - static_cast<float>(bgR)) * u) / 255.0f;
    const float g = (static_cast<float>(bgG) + (static_cast<float>(fgG) - static_cast<float>(bgG)) * u) / 255.0f;
    const float b = (static_cast<float>(bgB) + (static_cast<float>(fgB) - static_cast<float>(bgB)) * u) / 255.0f;
    return tint(std::clamp(r, 0.0f, 1.0f), std::clamp(g, 0.0f, 1.0f), std::clamp(b, 0.0f, 1.0f), std::clamp(a, 0.0f, 1.0f));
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

// Plan-2 opaque sRGB obsidian design tokens (alpha = 255 to avoid Vulkan sRGB linear-blend wash-out).
inline ImU32 p2TopBar() { return colour(9, 12, 18, 255); }               // #090c12
inline ImU32 p2Base() { return colour(11, 15, 23, 255); }                // #0b0f17
inline ImU32 p2Dock() { return colour(14, 19, 29, 255); }                // #0e131d
inline ImU32 p2SubHeader() { return colour(11, 16, 24, 255); }           // #0b1018
inline ImU32 p2Card() { return colour(17, 23, 34, 255); }                // #111722
inline ImU32 p2CardHover() { return colour(21, 29, 44, 255); }           // #151d2c
inline ImU32 p2CardSelected() { return colour(19, 32, 51, 255); }        // #132033
inline ImU32 p2CardSelectedBorder() { return colour(43, 90, 138, 255); } // #2b5a8a
inline ImU32 p2Divider() { return colour(28, 38, 56, 255); }             // #1c2638
inline ImU32 p2DividerStrong() { return colour(40, 55, 80, 255); }       // #283750
inline ImU32 p2ChipBg() { return colour(22, 30, 45, 255); }              // #161e2d
inline ImU32 p2ChipHover() { return colour(29, 40, 59, 255); }           // #1d283b
inline ImU32 p2ChipBorder() { return colour(35, 48, 70, 255); }          // #233046
inline ImU32 p2PillActiveBg() { return colour(21, 40, 61, 255); }        // #15283d
inline ImU32 p2PillActiveHover() { return colour(28, 53, 81, 255); }     // #1c3551
inline ImU32 p2PillActiveBorder() { return colour(44, 91, 130, 255); }   // #2c5b82
inline ImU32 p2PillActiveText() { return colour(125, 211, 252, 255); }   // #7dd3fc
inline ImU32 p2PrimaryCta() { return colour(2, 132, 199, 255); }         // #0284c7
inline ImU32 p2PrimaryCtaHover() { return colour(14, 165, 233, 255); }   // #0ea5e9
inline ImU32 p2NeutralBtn() { return colour(24, 35, 52, 255); }          // #182334
inline ImU32 p2NeutralBtnHover() { return colour(35, 52, 77, 255); }     // #23344d
inline ImU32 p2NeutralBtnBorder() { return colour(45, 66, 96, 255); }    // #2d4260
inline ImVec4 p2TopBarV4() { return tint(9.0f / 255.0f, 12.0f / 255.0f, 18.0f / 255.0f, 1.0f); }
inline ImVec4 p2BaseV4() { return tint(11.0f / 255.0f, 15.0f / 255.0f, 23.0f / 255.0f, 1.0f); }
inline ImVec4 p2DockV4() { return tint(14.0f / 255.0f, 19.0f / 255.0f, 29.0f / 255.0f, 1.0f); }
inline ImVec4 p2SubHeaderV4() { return tint(11.0f / 255.0f, 16.0f / 255.0f, 24.0f / 255.0f, 1.0f); }
} // namespace palette

} // namespace fsim::ui
