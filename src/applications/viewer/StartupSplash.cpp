#include "applications/viewer/StartupSplash.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cwchar>
#include <mutex>
#include <string>
#include <thread>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <objidl.h>
#include <gdiplus.h>
#endif

namespace fsim::app {

namespace {

#ifdef _WIN32
std::wstring utf8ToWide(const std::string& s) {
    if (s.empty()) return {};
    const int n = ::MultiByteToWideChar(CP_UTF8, 0, s.c_str(), static_cast<int>(s.size()), nullptr, 0);
    if (n <= 0) return {};
    std::wstring out(static_cast<std::size_t>(n), L'\0');
    ::MultiByteToWideChar(CP_UTF8, 0, s.c_str(), static_cast<int>(s.size()), out.data(), n);
    return out;
}

void addRoundedRectPath(Gdiplus::GraphicsPath& path, float x, float y, float w, float h, float r) {
    const float d = std::min({r * 2.0f, w, h});
    if (d <= 0.5f) {
        path.AddRectangle(Gdiplus::RectF(x, y, w, h));
        return;
    }
    path.AddArc(x, y, d, d, 180.0f, 90.0f);
    path.AddArc(x + w - d, y, d, d, 270.0f, 90.0f);
    path.AddArc(x + w - d, y + h - d, d, d, 0.0f, 90.0f);
    path.AddArc(x, y + h - d, d, d, 90.0f, 90.0f);
    path.CloseFigure();
}

float queryPrimaryDpiScale() {
    HMODULE user32 = ::GetModuleHandleW(L"user32.dll");
    if (user32) {
        using GetDpiForSystemFn = UINT(WINAPI*)();
        const FARPROC proc = ::GetProcAddress(user32, "GetDpiForSystem");
        if (proc) {
            GetDpiForSystemFn fn = nullptr;
            std::memcpy(&fn, &proc, sizeof(fn));
            const UINT dpi = fn();
            if (dpi >= 96u) {
                return std::clamp(static_cast<float>(dpi) / 96.0f, 1.0f, 2.25f);
            }
        }
    }
    HDC screenDc = ::GetDC(nullptr);
    float scale = 1.0f;
    if (screenDc) {
        const int logPixels = ::GetDeviceCaps(screenDc, LOGPIXELSX);
        ::ReleaseDC(nullptr, screenDc);
        if (logPixels >= 96) scale = std::clamp(static_cast<float>(logPixels) / 96.0f, 1.0f, 2.25f);
    }
    return scale;
}
#endif

} // namespace

struct StartupSplash::Impl {
    std::atomic<bool> running{false};
    std::atomic<bool> viewerReady{false};
    std::atomic<bool> forceQuit{false};
    std::atomic<float> targetProgress{0.08f};
    double minDisplaySeconds = 1.5;

    std::mutex textMutex;
    std::string versionText = "v1.1.0";
    std::string stageText = "正在启动多域航空仿真引擎...";

    std::thread uiThread;

#ifdef _WIN32
    static constexpr UINT_PTR kAnimTimerId = 1u;
    static constexpr double kFadeOutSeconds = 0.28;

    void runWin32Loop() {
        Gdiplus::GdiplusStartupInput gdiIn{};
        ULONG_PTR gdiToken = 0;
        if (Gdiplus::GdiplusStartup(&gdiToken, &gdiIn, nullptr) != Gdiplus::Ok) {
            running.store(false, std::memory_order_release);
            return;
        }

        const float dpi = queryPrimaryDpiScale();
        const int pad = static_cast<int>(std::lround(26.0f * dpi));
        const int cardW = static_cast<int>(std::lround(640.0f * dpi));
        const int cardH = static_cast<int>(std::lround(360.0f * dpi));
        const int winW = cardW + pad * 2;
        const int winH = cardH + pad * 2;

        const int screenW = ::GetSystemMetrics(SM_CXSCREEN);
        const int screenH = ::GetSystemMetrics(SM_CYSCREEN);
        const int winX = (screenW - winW) / 2;
        const int winY = (screenH - winH) / 2;

        static const wchar_t* kClassName = L"FsimAerospaceStartupSplashClass";
        WNDCLASSEXW wc{};
        wc.cbSize = sizeof(wc);
        wc.lpfnWndProc = [](HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) -> LRESULT {
            if (msg == WM_ERASEBKGND) return 1;
            return ::DefWindowProcW(hwnd, msg, wp, lp);
        };
        wc.hInstance = ::GetModuleHandleW(nullptr);
        wc.hCursor = ::LoadCursorW(nullptr, MAKEINTRESOURCEW(32512));
        wc.lpszClassName = kClassName;
        ::RegisterClassExW(&wc);

        HWND hwnd = ::CreateWindowExW(
            WS_EX_LAYERED | WS_EX_TOPMOST | WS_EX_TOOLWINDOW | WS_EX_NOACTIVATE,
            kClassName,
            L"Super-DDCCSS-WWorld",
            WS_POPUP,
            winX, winY, winW, winH,
            nullptr, nullptr, wc.hInstance, nullptr);

        if (!hwnd) {
            Gdiplus::GdiplusShutdown(gdiToken);
            running.store(false, std::memory_order_release);
            return;
        }

        HDC screenDc = ::GetDC(nullptr);
        HDC memDc = ::CreateCompatibleDC(screenDc);
        BITMAPINFO bmi{};
        bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
        bmi.bmiHeader.biWidth = winW;
        bmi.bmiHeader.biHeight = -winH; // top-down DIB
        bmi.bmiHeader.biPlanes = 1;
        bmi.bmiHeader.biBitCount = 32;
        bmi.bmiHeader.biCompression = BI_RGB;
        void* dibBits = nullptr;
        HBITMAP dib = ::CreateDIBSection(screenDc, &bmi, DIB_RGB_COLORS, &dibBits, nullptr, 0);
        HGDIOBJ oldBmp = dib ? ::SelectObject(memDc, dib) : nullptr;

        const auto startClock = std::chrono::steady_clock::now();
        double fadeStartS = -1.0;
        float shownProgress = 0.04f;

        auto paintFrame = [&](double elapsedS, BYTE globalAlpha) {
            if (!dib || !dibBits) return;
            std::memset(dibBits, 0, static_cast<std::size_t>(winW) * static_cast<std::size_t>(winH) * 4u);

            Gdiplus::Graphics g(memDc);
            g.SetSmoothingMode(Gdiplus::SmoothingModeHighQuality);
            g.SetPixelOffsetMode(Gdiplus::PixelOffsetModeHighQuality);
            g.SetTextRenderingHint(Gdiplus::TextRenderingHintAntiAliasGridFit);

            const float cx0 = static_cast<float>(pad);
            const float cy0 = static_cast<float>(pad);
            const float cw = static_cast<float>(cardW);
            const float ch = static_cast<float>(cardH);
            const float rad = 18.0f * dpi;

            // 1. Multi-layer soft ambient drop shadow
            for (int si = 5; si >= 1; --si) {
                const float expand = static_cast<float>(si) * 3.8f * dpi;
                const float dy = static_cast<float>(si) * 1.6f * dpi;
                Gdiplus::GraphicsPath sp;
                addRoundedRectPath(sp, cx0 - expand * 0.55f, cy0 - expand * 0.35f + dy,
                                   cw + expand * 1.1f, ch + expand * 0.9f, rad + expand * 0.35f);
                const BYTE a = static_cast<BYTE>(std::clamp(22 - si * 3, 4, 24));
                Gdiplus::SolidBrush sb(Gdiplus::Color(a, 2, 6, 14));
                g.FillPath(&sb, &sp);
            }

            // 2. Main aerospace obsidian-navy glass card with deep vertical gradient
            Gdiplus::GraphicsPath cardPath;
            addRoundedRectPath(cardPath, cx0, cy0, cw, ch, rad);
            {
                Gdiplus::LinearGradientBrush bgBrush(
                    Gdiplus::PointF(cx0, cy0), Gdiplus::PointF(cx0, cy0 + ch),
                    Gdiplus::Color(250, 10, 16, 28),
                    Gdiplus::Color(252, 6, 10, 19));
                g.FillPath(&bgBrush, &cardPath);
            }

            // Clip inner atmospheric & HUD graphics cleanly inside cardPath
            const Gdiplus::GraphicsState saved = g.Save();
            g.SetClip(&cardPath);

            // Subtle radial sky-cyan ambient glow behind the emblem
            const float emCx = cx0 + 132.0f * dpi;
            const float emCy = cy0 + 148.0f * dpi;
            {
                const float glowR = 165.0f * dpi;
                Gdiplus::GraphicsPath gp;
                gp.AddEllipse(emCx - glowR, emCy - glowR, glowR * 2.0f, glowR * 2.0f);
                Gdiplus::PathGradientBrush pgb(&gp);
                pgb.SetCenterColor(Gdiplus::Color(58, 38, 172, 244));
                int cnt = 1;
                Gdiplus::Color surr(0, 10, 16, 28);
                pgb.SetSurroundColors(&surr, &cnt);
                g.FillPath(&pgb, &gp);
            }
            // Secondary subtle emerald horizon glow on bottom-right
            {
                const float gx = cx0 + cw - 90.0f * dpi;
                const float gy = cy0 + ch - 40.0f * dpi;
                const float gr = 180.0f * dpi;
                Gdiplus::GraphicsPath gp;
                gp.AddEllipse(gx - gr, gy - gr, gr * 2.0f, gr * 2.0f);
                Gdiplus::PathGradientBrush pgb(&gp);
                pgb.SetCenterColor(Gdiplus::Color(28, 45, 212, 191));
                int cnt = 1;
                Gdiplus::Color surr(0, 6, 10, 19);
                pgb.SetSurroundColors(&surr, &cnt);
                g.FillPath(&pgb, &gp);
            }

            // Subtle tactical telemetry grid lines in background
            {
                Gdiplus::Pen gridPen(Gdiplus::Color(16, 125, 211, 252), 1.0f);
                const float step = 36.0f * dpi;
                for (float gx = cx0 + step; gx < cx0 + cw; gx += step) {
                    g.DrawLine(&gridPen, gx, cy0, gx, cy0 + ch);
                }
                for (float gy = cy0 + step; gy < cy0 + ch; gy += step) {
                    g.DrawLine(&gridPen, cx0, gy, cx0 + cw, gy);
                }
            }

            // Top luminous edge hairline highlight
            {
                Gdiplus::LinearGradientBrush topLineBrush(
                    Gdiplus::PointF(cx0, cy0), Gdiplus::PointF(cx0 + cw, cy0),
                    Gdiplus::Color(18, 56, 189, 248),
                    Gdiplus::Color(115, 56, 189, 248));
                Gdiplus::Color colors[3] = {
                    Gdiplus::Color(18, 56, 189, 248),
                    Gdiplus::Color(150, 125, 211, 252),
                    Gdiplus::Color(18, 45, 212, 191),
                };
                Gdiplus::REAL pos[3] = {0.0f, 0.35f, 1.0f};
                topLineBrush.SetInterpolationColors(colors, pos, 3);
                Gdiplus::Pen topPen(&topLineBrush, std::max(1.5f, 1.6f * dpi));
                g.DrawLine(&topPen, cx0 + rad, cy0 + 0.8f * dpi, cx0 + cw - rad, cy0 + 0.8f * dpi);
            }

            // 3. Animated Aerospace Brand Emblem (harmonized with app_icon.png)
            {
                const float boxR = 68.0f * dpi;
                Gdiplus::GraphicsPath emblemBox;
                addRoundedRectPath(emblemBox, emCx - boxR, emCy - boxR, boxR * 2.0f, boxR * 2.0f, 26.0f * dpi);
                Gdiplus::LinearGradientBrush ebBg(
                    Gdiplus::PointF(emCx - boxR, emCy - boxR), Gdiplus::PointF(emCx + boxR, emCy + boxR),
                    Gdiplus::Color(255, 13, 27, 50), Gdiplus::Color(255, 6, 13, 26));
                g.FillPath(&ebBg, &emblemBox);

                Gdiplus::Pen ebBorder(Gdiplus::Color(225, 48, 136, 196), 2.4f * dpi);
                g.DrawPath(&ebBorder, &emblemBox);

                // Radar scope concentric rings + cardinal ticks
                const float rOuter = 50.0f * dpi;
                const float rInner = 27.0f * dpi;
                Gdiplus::Pen ringOuterPen(Gdiplus::Color(165, 56, 152, 206), 1.7f * dpi);
                Gdiplus::Pen ringInnerPen(Gdiplus::Color(85, 56, 152, 206), 1.1f * dpi);
                g.DrawEllipse(&ringOuterPen, emCx - rOuter, emCy - rOuter, rOuter * 2.0f, rOuter * 2.0f);
                g.DrawEllipse(&ringInnerPen, emCx - rInner, emCy - rInner, rInner * 2.0f, rInner * 2.0f);

                const float tk = 5.0f * dpi;
                g.DrawLine(&ringOuterPen, emCx, emCy - rOuter - tk, emCx, emCy - rOuter + tk);
                g.DrawLine(&ringOuterPen, emCx, emCy + rOuter - tk, emCx, emCy + rOuter + tk);
                g.DrawLine(&ringOuterPen, emCx - rOuter - tk, emCy, emCx - rOuter + tk, emCy);
                g.DrawLine(&ringOuterPen, emCx + rOuter - tk, emCy, emCx + rOuter + tk, emCy);

                // Animated rotating emerald radar sweep arc
                const float sweepAngle = static_cast<float>(std::fmod(elapsedS * 110.0, 360.0)) - 95.0f;
                {
                    Gdiplus::Pen sweepPen(Gdiplus::Color(225, 52, 211, 153), 3.0f * dpi);
                    sweepPen.SetStartCap(Gdiplus::LineCapRound);
                    sweepPen.SetEndCap(Gdiplus::LineCapRound);
                    g.DrawArc(&sweepPen, emCx - rOuter, emCy - rOuter, rOuter * 2.0f, rOuter * 2.0f,
                              sweepAngle, 78.0f);
                }
                // Subtle translucent sweep wedge
                {
                    Gdiplus::GraphicsPath wedge;
                    wedge.AddPie(emCx - rOuter, emCy - rOuter, rOuter * 2.0f, rOuter * 2.0f, sweepAngle + 28.0f, 50.0f);
                    Gdiplus::SolidBrush wb(Gdiplus::Color(32, 52, 211, 153));
                    g.FillPath(&wb, &wedge);
                }

                // Pulsing emerald lock blip on upper-left quadrant
                const float blipPulse = 0.55f + 0.45f * std::sin(static_cast<float>(elapsedS * 5.2));
                const float bx = emCx - 29.0f * dpi;
                const float by = emCy - 33.0f * dpi;
                const float br = (5.0f + 2.2f * blipPulse) * dpi;
                Gdiplus::Pen blipRing(Gdiplus::Color(static_cast<BYTE>(120 + 95 * blipPulse), 52, 211, 153), 1.4f * dpi);
                g.DrawEllipse(&blipRing, bx - br, by - br, br * 2.0f, br * 2.0f);
                Gdiplus::SolidBrush blipDot(Gdiplus::Color(240, 52, 211, 153));
                g.FillEllipse(&blipDot, bx - 3.0f * dpi, by - 3.0f * dpi, 6.0f * dpi, 6.0f * dpi);

                // Afterburner exhaust streak (cyan + warm amber core)
                {
                    const auto savedJ = g.Save();
                    g.TranslateTransform(emCx, emCy);
                    g.RotateTransform(-45.0f);
                    const float flick = 0.90f + 0.10f * std::sin(static_cast<float>(elapsedS * 16.0));
                    Gdiplus::LinearGradientBrush abBlue(
                        Gdiplus::PointF(-20.0f * dpi, 0.0f), Gdiplus::PointF(-54.0f * dpi * flick, 0.0f),
                        Gdiplus::Color(235, 56, 189, 248), Gdiplus::Color(0, 56, 189, 248));
                    g.FillRectangle(&abBlue, -54.0f * dpi * flick, -4.8f * dpi, 34.0f * dpi * flick, 4.8f * dpi);

                    Gdiplus::LinearGradientBrush abGold(
                        Gdiplus::PointF(-18.0f * dpi, 0.0f), Gdiplus::PointF(-47.0f * dpi * flick, 0.0f),
                        Gdiplus::Color(245, 251, 191, 36), Gdiplus::Color(0, 245, 158, 11));
                    g.FillRectangle(&abGold, -47.0f * dpi * flick, 0.0f, 29.0f * dpi * flick, 4.8f * dpi);

                    // Faceted stealth fighter upper (bright ice) & lower (aerospace sky) halves
                    Gdiplus::PointF upperHalf[7] = {
                        { 45.0f * dpi,  0.0f},
                        { 12.0f * dpi, -10.5f * dpi},
                        { -9.0f * dpi, -37.0f * dpi},
                        {-23.0f * dpi, -28.0f * dpi},
                        {-16.0f * dpi, -11.0f * dpi},
                        {-32.0f * dpi, -15.5f * dpi},
                        {-28.0f * dpi,  0.0f},
                    };
                    Gdiplus::PointF lowerHalf[7] = {
                        { 45.0f * dpi,  0.0f},
                        { 12.0f * dpi,  10.5f * dpi},
                        { -9.0f * dpi,  37.0f * dpi},
                        {-23.0f * dpi,  28.0f * dpi},
                        {-16.0f * dpi,  11.0f * dpi},
                        {-32.0f * dpi,  15.5f * dpi},
                        {-28.0f * dpi,  0.0f},
                    };
                    Gdiplus::SolidBrush jetTop(Gdiplus::Color(255, 236, 245, 255));
                    Gdiplus::SolidBrush jetBot(Gdiplus::Color(255, 162, 206, 244));
                    g.FillPolygon(&jetTop, upperHalf, 7);
                    g.FillPolygon(&jetBot, lowerHalf, 7);

                    // Sleek dark canopy
                    Gdiplus::PointF canopy[4] = {
                        { 24.0f * dpi,  0.0f},
                        { 11.0f * dpi, -4.4f * dpi},
                        {  1.0f * dpi,  0.0f},
                        { 11.0f * dpi,  4.4f * dpi},
                    };
                    Gdiplus::SolidBrush canopyBrush(Gdiplus::Color(255, 15, 36, 68));
                    Gdiplus::Pen canopyRim(Gdiplus::Color(220, 125, 211, 252), 1.2f * dpi);
                    g.FillPolygon(&canopyBrush, canopy, 4);
                    g.DrawPolygon(&canopyRim, canopy, 4);

                    g.Restore(savedJ);
                }
            }

            // 4. Right-Side Brand Typography & Telemetry Pills
            std::string verCopy;
            std::string stageCopy;
            {
                std::lock_guard<std::mutex> lk(textMutex);
                verCopy = versionText;
                stageCopy = stageText;
            }
            const float textX = cx0 + 232.0f * dpi;
            const float textMaxW = (cx0 + cw - 34.0f * dpi) - textX;

            Gdiplus::FontFamily yahei(L"Microsoft YaHei UI");
            Gdiplus::FontFamily segoe(L"Segoe UI");
            const Gdiplus::FontFamily& uiFam = (yahei.GetLastStatus() == Gdiplus::Ok) ? yahei : segoe;
            const Gdiplus::FontFamily& latinFam = (segoe.GetLastStatus() == Gdiplus::Ok) ? segoe : uiFam;

            // Eyebrow tag: AEROSPACE COMBAT & FLIGHT SIMULATION
            {
                Gdiplus::Font eyebrowFont(&latinFam, 9.2f * dpi, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
                Gdiplus::SolidBrush eyebrowBrush(Gdiplus::Color(220, 56, 189, 248));
                g.DrawString(L"AEROSPACE FLIGHT & TACTICAL SIMULATION", -1, &eyebrowFont,
                             Gdiplus::PointF(textX, cy0 + 82.0f * dpi), &eyebrowBrush);
            }
            // Main Brand Title
            {
                Gdiplus::Font titleFont(&latinFam, 28.0f * dpi, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
                Gdiplus::SolidBrush titleBrush(Gdiplus::Color(255, 244, 248, 255));
                g.DrawString(L"Super-DDCCSS-WWorld", -1, &titleFont,
                             Gdiplus::PointF(textX - 1.5f * dpi, cy0 + 100.0f * dpi), &titleBrush);
            }
            // Chinese Product Subtitle
            {
                Gdiplus::Font subFont(&uiFam, 15.5f * dpi, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
                Gdiplus::SolidBrush subBrush(Gdiplus::Color(235, 168, 194, 224));
                g.DrawString(L"多域航空物理仿真与实战推演平台", -1, &subFont,
                             Gdiplus::PointF(textX, cy0 + 142.0f * dpi), &subBrush);
            }
            // Engine capability pill badges
            {
                const std::wstring verW = utf8ToWide(verCopy.empty() ? "v1.1.0" : verCopy);
                const std::wstring pills[3] = {
                    verW,
                    L"Vulkan 3-D",
                    L"JSBSim 6-DOF",
                };
                Gdiplus::Font pillFont(&latinFam, 11.0f * dpi, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
                float px = textX;
                const float py = cy0 + 178.0f * dpi;
                const float ph = 24.0f * dpi;
                for (int pi = 0; pi < 3; ++pi) {
                    Gdiplus::RectF bounds;
                    g.MeasureString(pills[pi].c_str(), -1, &pillFont, Gdiplus::PointF(0, 0), &bounds);
                    const float pw = bounds.Width + 16.0f * dpi;
                    if (px + pw > textX + textMaxW + 8.0f * dpi) break;
                    Gdiplus::GraphicsPath pp;
                    addRoundedRectPath(pp, px, py, pw, ph, ph * 0.5f);
                    Gdiplus::SolidBrush pBg(pi == 0 ? Gdiplus::Color(215, 16, 48, 76)
                                                    : Gdiplus::Color(185, 20, 30, 48));
                    Gdiplus::Pen pBdr(pi == 0 ? Gdiplus::Color(200, 56, 189, 248)
                                              : Gdiplus::Color(145, 56, 78, 112), 1.0f * dpi);
                    g.FillPath(&pBg, &pp);
                    g.DrawPath(&pBdr, &pp);
                    Gdiplus::SolidBrush pTxt(pi == 0 ? Gdiplus::Color(255, 125, 211, 252)
                                                     : Gdiplus::Color(235, 188, 206, 228));
                    g.DrawString(pills[pi].c_str(), -1, &pillFont,
                                 Gdiplus::PointF(px + 8.0f * dpi, py + (ph - bounds.Height) * 0.5f), &pTxt);
                    px += pw + 8.0f * dpi;
                }
            }

            // 5. Bottom Progress Track, Animated Sheen & Live Stage Label
            const float barX = cx0 + 40.0f * dpi;
            const float barW = cw - 80.0f * dpi;
            const float barY = cy0 + ch - 56.0f * dpi;
            const float barH = 6.5f * dpi;
            {
                // Stage text (left) & numeric percentage (right)
                Gdiplus::Font stFont(&uiFam, 12.5f * dpi, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
                Gdiplus::SolidBrush stBrush(Gdiplus::Color(230, 174, 198, 224));
                const std::wstring stageW = utf8ToWide(stageCopy);
                g.DrawString(stageW.c_str(), -1, &stFont, Gdiplus::PointF(barX, barY - 24.0f * dpi), &stBrush);

                const int pct = std::clamp(static_cast<int>(std::lround(shownProgress * 100.0f)), 0, 100);
                wchar_t pctBuf[16];
                swprintf(pctBuf, 16, L"%d%%", pct);
                Gdiplus::Font pctFont(&latinFam, 12.0f * dpi, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
                Gdiplus::RectF pb;
                g.MeasureString(pctBuf, -1, &pctFont, Gdiplus::PointF(0, 0), &pb);
                Gdiplus::SolidBrush pctBrush(Gdiplus::Color(240, 125, 211, 252));
                g.DrawString(pctBuf, -1, &pctFont, Gdiplus::PointF(barX + barW - pb.Width, barY - 23.0f * dpi), &pctBrush);

                // Track background
                Gdiplus::GraphicsPath trackPath;
                addRoundedRectPath(trackPath, barX, barY, barW, barH, barH * 0.5f);
                Gdiplus::SolidBrush trBg(Gdiplus::Color(220, 20, 30, 48));
                g.FillPath(&trBg, &trackPath);

                // Luminous progress fill
                const float fillW = std::max(barH, barW * std::clamp(shownProgress, 0.02f, 1.0f));
                Gdiplus::GraphicsPath fillPath;
                addRoundedRectPath(fillPath, barX, barY, fillW, barH, barH * 0.5f);
                Gdiplus::LinearGradientBrush fillBrush(
                    Gdiplus::PointF(barX, barY), Gdiplus::PointF(barX + barW, barY),
                    Gdiplus::Color(255, 14, 165, 233),
                    Gdiplus::Color(255, 52, 211, 153));
                g.FillPath(&fillBrush, &fillPath);

                // Moving bright sheen pulse along active fill
                const float pulsePos = static_cast<float>(std::fmod(elapsedS * 0.72, 1.35)) - 0.2f;
                const float sheenX = barX + pulsePos * fillW;
                const float sheenW = 48.0f * dpi;
                if (fillW > 20.0f * dpi) {
                    const auto savedBar = g.Save();
                    g.SetClip(&fillPath);
                    Gdiplus::LinearGradientBrush shBrush(
                        Gdiplus::PointF(sheenX - sheenW, barY), Gdiplus::PointF(sheenX + sheenW, barY),
                        Gdiplus::Color(0, 255, 255, 255), Gdiplus::Color(0, 255, 255, 255));
                    Gdiplus::Color shCols[3] = {
                        Gdiplus::Color(0, 255, 255, 255),
                        Gdiplus::Color(150, 255, 255, 255),
                        Gdiplus::Color(0, 255, 255, 255),
                    };
                    Gdiplus::REAL shPos[3] = {0.0f, 0.5f, 1.0f};
                    shBrush.SetInterpolationColors(shCols, shPos, 3);
                    g.FillRectangle(&shBrush, sheenX - sheenW, barY, sheenW * 2.0f, barH);
                    g.Restore(savedBar);
                }
            }

            // Subtle bottom footer line
            {
                Gdiplus::Font footFont(&uiFam, 10.5f * dpi, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
                Gdiplus::SolidBrush footBrush(Gdiplus::Color(150, 120, 142, 174));
                g.DrawString(L"实时 6-DOF 飞行力学 · 机载传感器与导弹物理引擎 · 舰载与多域协同", -1, &footFont,
                             Gdiplus::PointF(barX, cy0 + ch - 30.0f * dpi), &footBrush);
            }

            g.Restore(saved);

            // Outer crisp glass rim stroke
            {
                Gdiplus::Pen rimPen(Gdiplus::Color(190, 48, 72, 106), std::max(1.0f, 1.2f * dpi));
                g.DrawPath(&rimPen, &cardPath);
            }

            POINT dstPt{winX, winY};
            SIZE dstSz{winW, winH};
            POINT srcPt{0, 0};
            BLENDFUNCTION bf{};
            bf.BlendOp = AC_SRC_OVER;
            bf.SourceConstantAlpha = globalAlpha;
            bf.AlphaFormat = AC_SRC_ALPHA;
            ::UpdateLayeredWindow(hwnd, screenDc, &dstPt, &dstSz, memDc, &srcPt, 0, &bf, ULW_ALPHA);
        };

        // Paint and present the first frame IMMEDIATELY (< 25 ms from launch)
        paintFrame(0.0, 255);
        ::ShowWindow(hwnd, SW_SHOWNOACTIVATE);
        ::SetWindowPos(hwnd, HWND_TOPMOST, winX, winY, winW, winH, SWP_NOACTIVATE | SWP_SHOWWINDOW);
        ::SetTimer(hwnd, kAnimTimerId, 16u, nullptr);

        MSG msg{};
        while (!forceQuit.load(std::memory_order_acquire)) {
            if (::PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
                if (msg.message == WM_QUIT) break;
                ::TranslateMessage(&msg);
                ::DispatchMessageW(&msg);
            } else {
                ::WaitMessage();
            }

            const double elapsedS = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - startClock).count();
            const bool ready = viewerReady.load(std::memory_order_acquire);

            // Smoothly ease progress bar toward target (and gently creep while waiting so it feels alive)
            float tgt = std::clamp(targetProgress.load(std::memory_order_relaxed), 0.05f, 1.0f);
            if (ready && elapsedS >= minDisplaySeconds - 0.12) {
                tgt = 1.0f;
            } else {
                const float timeFloor = static_cast<float>(std::min(0.88, 0.08 + elapsedS * 0.22));
                if (tgt < timeFloor && !ready) tgt = std::min(tgt + 0.14f, timeFloor);
            }
            shownProgress += (tgt - shownProgress) * 0.18f;
            if (ready && std::abs(1.0f - shownProgress) < 0.008f) shownProgress = 1.0f;

            BYTE alpha = 255;
            if (ready && elapsedS >= minDisplaySeconds) {
                if (fadeStartS < 0.0) {
                    fadeStartS = elapsedS;
                    shownProgress = 1.0f;
                    std::lock_guard<std::mutex> lk(textMutex);
                    stageText = "系统就绪，正在进入工作台...";
                }
                const double fadeT = std::clamp((elapsedS - fadeStartS) / kFadeOutSeconds, 0.0, 1.0);
                const double eased = 1.0 - std::pow(1.0 - fadeT, 3.0);
                alpha = static_cast<BYTE>(std::clamp(std::lround((1.0 - eased) * 255.0), 0l, 255l));
                if (fadeT >= 1.0) {
                    paintFrame(elapsedS, 0);
                    break;
                }
            }
            paintFrame(elapsedS, alpha);
        }

        ::KillTimer(hwnd, kAnimTimerId);
        ::DestroyWindow(hwnd);
        if (oldBmp) ::SelectObject(memDc, oldBmp);
        if (dib) ::DeleteObject(dib);
        if (memDc) ::DeleteDC(memDc);
        if (screenDc) ::ReleaseDC(nullptr, screenDc);
        Gdiplus::GdiplusShutdown(gdiToken);
        running.store(false, std::memory_order_release);
    }
#endif
};

StartupSplash::StartupSplash() : impl_(std::make_unique<Impl>()) {}

StartupSplash::~StartupSplash() {
    forceClose();
}

void StartupSplash::start(const std::string& versionText, double minDisplaySeconds) {
#ifdef _WIN32
    if (impl_->running.exchange(true, std::memory_order_acq_rel)) return;
    impl_->viewerReady.store(false, std::memory_order_release);
    impl_->forceQuit.store(false, std::memory_order_release);
    impl_->targetProgress.store(0.08f, std::memory_order_release);
    impl_->minDisplaySeconds = std::clamp(minDisplaySeconds, 0.0, 10.0);
    {
        std::lock_guard<std::mutex> lk(impl_->textMutex);
        impl_->versionText = versionText;
        impl_->stageText = "正在初始化 Vulkan 图形引擎...";
    }
    impl_->uiThread = std::thread([implPtr = impl_.get()]() {
        implPtr->runWin32Loop();
    });
#else
    (void)versionText;
    (void)minDisplaySeconds;
#endif
}

void StartupSplash::setProgress(float progress01, const std::string& stageTextUtf8) {
    if (!impl_) return;
    impl_->targetProgress.store(std::clamp(progress01, 0.0f, 1.0f), std::memory_order_relaxed);
    if (!stageTextUtf8.empty()) {
        std::lock_guard<std::mutex> lk(impl_->textMutex);
        impl_->stageText = stageTextUtf8;
    }
}

void StartupSplash::markViewerReady() {
    if (!impl_) return;
    impl_->targetProgress.store(1.0f, std::memory_order_relaxed);
    impl_->viewerReady.store(true, std::memory_order_release);
}

void StartupSplash::forceClose() {
    if (!impl_) return;
    impl_->forceQuit.store(true, std::memory_order_release);
    if (impl_->uiThread.joinable()) {
        impl_->uiThread.join();
    }
    impl_->running.store(false, std::memory_order_release);
}

bool StartupSplash::active() const noexcept {
    return impl_ && impl_->running.load(std::memory_order_acquire);
}

} // namespace fsim::app
