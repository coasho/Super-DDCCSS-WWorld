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
        const int pad = static_cast<int>(std::lround(22.0f * dpi));
        const int cardW = static_cast<int>(std::lround(672.0f * dpi));
        const int cardH = static_cast<int>(std::lround(356.0f * dpi));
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

            // Unified Scenario-List Achromatic Carbon Hardware palette (CMO / Sea Power / TACTICAL OS)
            const Gdiplus::Color colChassis(255, 27, 30, 36);    // #1b1e24 elevated right briefing chassis
            const Gdiplus::Color colLeftWell(255, 15, 17, 21);   // #0f1115 deep matte left tactical well
            const Gdiplus::Color colHdrBg(255, 18, 20, 25);      // #121419 quiet top header strip
            const Gdiplus::Color colRecess(255, 20, 23, 28);     // #14171c recessed telemetry well
            const Gdiplus::Color colLand(255, 26, 31, 38);       // #1a1f26 matte landmass
            const Gdiplus::Color colCoast(255, 58, 73, 92);      // #3a495c 1px coastline
            const Gdiplus::Color colRuleMain(255, 48, 53, 64);   // #303540 1px structural divider
            const Gdiplus::Color colRuleBox(255, 56, 62, 74);    // #383e4a 1px hardware border
            const Gdiplus::Color colInkHero(255, 242, 245, 248); // #f2f5f8 crisp tactical off-white
            const Gdiplus::Color colInkTitle(255, 222, 227, 234);
            const Gdiplus::Color colInkBody(255, 156, 164, 176); // #9ca4b0 neutral cool silver
            const Gdiplus::Color colInkDim(255, 112, 120, 132);  // #707884 quiet graphite
            const Gdiplus::Color colTacOrg(255, 216, 108, 32);   // #d86c20 tactical amber-orange
            const Gdiplus::Color colTacOrgHi(255, 234, 124, 44);
            const Gdiplus::Color colBlue(255, 56, 182, 255);     // #38b6ff MIL-STD-2525 friendly cyan-blue
            const Gdiplus::Color colRed(255, 240, 78, 84);       // #f04e54 MIL-STD-2525 hostile crimson
            const Gdiplus::Color colReady(255, 47, 179, 121);    // #2fb379 readiness emerald

            // 1. Subtle matte architectural drop shadow (sharp 0px geometry, zero neon aura)
            for (int si = 4; si >= 1; --si) {
                const float expand = static_cast<float>(si) * 3.2f * dpi;
                const float dy = static_cast<float>(si) * 1.8f * dpi;
                const BYTE a = static_cast<BYTE>(std::clamp(26 - si * 5, 5, 24));
                Gdiplus::SolidBrush sb(Gdiplus::Color(a, 0, 0, 0));
                g.FillRectangle(&sb, cx0 - expand * 0.45f, cy0 - expand * 0.25f + dy,
                                cw + expand * 0.90f, ch + expand * 0.80f);
            }

            // 2. Two-plane Achromatic Carbon Frame: Top Header + Left 36% Recessed Tactical Well + Right 64% Briefing Chassis
            const float hdrH = std::round(38.0f * dpi);
            const float leftW = std::round(cw * 0.36f);
            const float bodyY = cy0 + hdrH;
            const float bodyH = ch - hdrH;
            const float seamX = cx0 + leftW;

            const Gdiplus::GraphicsState saved = g.Save();
            g.SetClip(Gdiplus::RectF(cx0, cy0, cw, ch));

            {
                Gdiplus::SolidBrush hdrBr(colHdrBg);
                Gdiplus::SolidBrush leftBr(colLeftWell);
                Gdiplus::SolidBrush rightBr(colChassis);
                g.FillRectangle(&hdrBr, cx0, cy0, cw, hdrH);
                g.FillRectangle(&leftBr, cx0, bodyY, leftW, bodyH);
                g.FillRectangle(&rightBr, seamX, bodyY, cw - leftW, bodyH);
            }

            // Snapshot text state once per frame
            std::string verCopy;
            std::string stageCopy;
            {
                std::lock_guard<std::mutex> lk(textMutex);
                verCopy = versionText;
                stageCopy = stageText;
            }
            const std::wstring verW = utf8ToWide(verCopy.empty() ? "v1.1.4" : verCopy);

            Gdiplus::FontFamily yahei(L"Microsoft YaHei UI");
            Gdiplus::FontFamily segoe(L"Segoe UI");
            Gdiplus::FontFamily consolas(L"Consolas");
            const Gdiplus::FontFamily& uiFam = (yahei.GetLastStatus() == Gdiplus::Ok) ? yahei : segoe;
            const Gdiplus::FontFamily& latinFam = (segoe.GetLastStatus() == Gdiplus::Ok) ? segoe : uiFam;
            const Gdiplus::FontFamily& monoFam = (consolas.GetLastStatus() == Gdiplus::Ok) ? consolas : latinFam;

            // 3. Top Header Bar (matches Scenario List left header bar)
            {
                Gdiplus::SolidBrush accentBr(colTacOrg);
                g.FillRectangle(&accentBr, cx0 + 18.0f * dpi, cy0 + 11.0f * dpi, 2.5f * dpi, hdrH - 22.0f * dpi);

                Gdiplus::Font hdrMono(&monoFam, 11.0f * dpi, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
                Gdiplus::Font hdrZh(&uiFam, 11.5f * dpi, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
                Gdiplus::SolidBrush heroBr(colInkHero);
                Gdiplus::SolidBrush dimBr(colInkDim);
                Gdiplus::SolidBrush bodyBr(colInkBody);

                Gdiplus::RectF bootBnd;
                g.MeasureString(L"SYSTEM BOOT", -1, &hdrMono, Gdiplus::PointF(0, 0), &bootBnd);
                g.DrawString(L"SYSTEM BOOT", -1, &hdrMono, Gdiplus::PointF(cx0 + 28.0f * dpi, cy0 + 12.5f * dpi), &heroBr);
                g.DrawString(L"·  系统冷启动与引擎初始化", -1, &hdrZh,
                             Gdiplus::PointF(cx0 + 28.0f * dpi + bootBnd.Width + 6.0f * dpi, cy0 + 11.5f * dpi), &dimBr);

                // Right header: pulsing readiness indicator + version
                const bool ready = viewerReady.load(std::memory_order_acquire);
                const float pulseA = 0.55f + 0.45f * std::sin(static_cast<float>(elapsedS * 3.4));
                const std::wstring rightMeta = ready ? (L"READY  ·  " + verW) : (L"INIT  ·  " + verW);
                Gdiplus::RectF rBnd;
                g.MeasureString(rightMeta.c_str(), -1, &hdrMono, Gdiplus::PointF(0, 0), &rBnd);
                const float rx = cx0 + cw - 18.0f * dpi - rBnd.Width;
                g.DrawString(rightMeta.c_str(), -1, &hdrMono, Gdiplus::PointF(rx, cy0 + 12.5f * dpi), ready ? &heroBr : &bodyBr);
                Gdiplus::SolidBrush dotBr(ready
                    ? colReady
                    : Gdiplus::Color(static_cast<BYTE>(std::lround(pulseA * 240.0f)), 216, 108, 32));
                g.FillEllipse(&dotBr, rx - 12.0f * dpi, cy0 + hdrH * 0.5f - 2.8f * dpi, 5.6f * dpi, 5.6f * dpi);
            }

            // 4. Left 36% Recessed Tactical Geospatial Scope (echoes Scenario List's live MIL-STD-2525D chart)
            {
                const Gdiplus::GraphicsState leftClip = g.Save();
                g.SetClip(Gdiplus::RectF(cx0, bodyY, leftW, bodyH));

                // Subtle landmass polygon along the right coastline edge
                Gdiplus::PointF coastPoly[6] = {
                    {seamX - 62.0f * dpi, bodyY},
                    {seamX,               bodyY},
                    {seamX,               bodyY + bodyH},
                    {seamX - 24.0f * dpi, bodyY + bodyH},
                    {seamX - 36.0f * dpi, bodyY + bodyH * 0.62f},
                    {seamX - 48.0f * dpi, bodyY + bodyH * 0.30f},
                };
                Gdiplus::SolidBrush landBr(colLand);
                g.FillPolygon(&landBr, coastPoly, 6);
                Gdiplus::Pen coastPen(colCoast, 1.0f);
                g.DrawLines(&coastPen, coastPoly, 6);

                // Cartographic graticule grid
                Gdiplus::Pen gridPen(Gdiplus::Color(15, 168, 192, 218), 1.0f);
                const float gStep = 40.0f * dpi;
                for (float gx = cx0 + gStep; gx < seamX; gx += gStep) {
                    g.DrawLine(&gridPen, gx, bodyY, gx, bodyY + bodyH);
                }
                for (float gy = bodyY + gStep; gy < bodyY + bodyH; gy += gStep) {
                    g.DrawLine(&gridPen, cx0, gy, seamX, gy);
                }

                // Concentric 1px CMO range rings + cardinal ticks
                const float emCx = cx0 + leftW * 0.50f;
                const float emCy = bodyY + bodyH * 0.48f;
                const float rOuter = 82.0f * dpi;
                const float rInner = 44.0f * dpi;
                Gdiplus::Pen ringPen1(Gdiplus::Color(44, 156, 178, 204), 1.0f);
                Gdiplus::Pen ringPen2(Gdiplus::Color(30, 156, 178, 204), 1.0f);
                ringPen2.SetDashStyle(Gdiplus::DashStyleDash);
                g.DrawEllipse(&ringPen1, emCx - rInner, emCy - rInner, rInner * 2.0f, rInner * 2.0f);
                g.DrawEllipse(&ringPen2, emCx - rOuter, emCy - rOuter, rOuter * 2.0f, rOuter * 2.0f);

                // Crosshair axis hairlines + North orange marker
                Gdiplus::Pen axisPen(Gdiplus::Color(24, 156, 178, 204), 1.0f);
                g.DrawLine(&axisPen, emCx - rOuter - 8.0f * dpi, emCy, emCx + rOuter + 8.0f * dpi, emCy);
                g.DrawLine(&axisPen, emCx, emCy - rOuter - 8.0f * dpi, emCx, emCy + rOuter + 8.0f * dpi);
                Gdiplus::Font microMono(&monoFam, 9.5f * dpi, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
                Gdiplus::SolidBrush orgBr(colTacOrg);
                Gdiplus::SolidBrush dimBr(colInkDim);
                g.DrawString(L"N", -1, &microMono, Gdiplus::PointF(emCx - 3.5f * dpi, emCy - rOuter - 20.0f * dpi), &orgBr);

                // Clinical 1px rotating radar sweep ray + 6-slice subtle trailing fade
                const float sweepDeg = static_cast<float>(std::fmod(elapsedS * 68.0, 360.0)) - 90.0f;
                const float sweepRad = sweepDeg * 0.01745329252f;
                for (int si = 0; si < 6; ++si) {
                    const float a0 = sweepDeg - 28.0f * (static_cast<float>(si) / 6.0f);
                    const float da = -28.0f / 6.0f;
                    const BYTE aAlpha = static_cast<BYTE>(std::lround((1.0f - static_cast<float>(si) / 6.0f) * 20.0f));
                    Gdiplus::GraphicsPath w;
                    w.AddPie(emCx - rOuter, emCy - rOuter, rOuter * 2.0f, rOuter * 2.0f, a0, da);
                    Gdiplus::SolidBrush wb(Gdiplus::Color(aAlpha, 56, 182, 255));
                    g.FillPath(&wb, &w);
                }
                Gdiplus::Pen rayPen(Gdiplus::Color(165, 96, 198, 255), std::max(1.0f, 1.15f * dpi));
                g.DrawLine(&rayPen, emCx, emCy, emCx + std::cos(sweepRad) * rOuter, emCy + std::sin(sweepRad) * rOuter);

                // Center MIL-STD-2525D Friendly Arch + Clean Matte Fighter Silhouette
                {
                    const float archR = 15.0f * dpi;
                    Gdiplus::Pen archPen(colBlue, std::max(1.3f, 1.5f * dpi));
                    g.DrawArc(&archPen, emCx - archR, emCy - archR, archR * 2.0f, archR * 2.0f, 180.0f, 180.0f);
                    g.DrawLine(&archPen, emCx - archR, emCy, emCx - archR, emCy + 6.5f * dpi);
                    g.DrawLine(&archPen, emCx + archR, emCy, emCx + archR, emCy + 6.5f * dpi);

                    const auto savedJ = g.Save();
                    g.TranslateTransform(emCx, emCy + 1.0f * dpi);
                    g.RotateTransform(-45.0f);
                    const float sc = 0.34f * dpi;
                    Gdiplus::PointF jetPts[12] = {
                        { 34.0f * sc,   0.0f},
                        {  9.0f * sc,  -7.5f * sc},
                        { -7.0f * sc, -26.0f * sc},
                        {-17.0f * sc, -19.5f * sc},
                        {-12.0f * sc,  -7.5f * sc},
                        {-24.0f * sc, -11.0f * sc},
                        {-20.0f * sc,   0.0f},
                        {-24.0f * sc,  11.0f * sc},
                        {-12.0f * sc,   7.5f * sc},
                        {-17.0f * sc,  19.5f * sc},
                        { -7.0f * sc,  26.0f * sc},
                        {  9.0f * sc,   7.5f * sc},
                    };
                    Gdiplus::SolidBrush jetBr(colInkHero);
                    g.FillPolygon(&jetBr, jetPts, 12);
                    g.Restore(savedJ);
                }

                // Distant MIL-STD-2525D Hostile rooftop contact (upper-right quadrant) + subtle range line
                {
                    const float hx = emCx + 42.0f * dpi;
                    const float hy = emCy - 36.0f * dpi;
                    Gdiplus::Pen rngPen(Gdiplus::Color(48, 255, 255, 255), 1.0f);
                    rngPen.SetDashStyle(Gdiplus::DashStyleDash);
                    g.DrawLine(&rngPen, emCx + 15.0f * dpi, emCy - 13.0f * dpi, hx - 8.0f * dpi, hy + 7.0f * dpi);

                    const float hr = 7.5f * dpi;
                    Gdiplus::PointF roof[4] = {
                        {hx - hr, hy + 2.0f * dpi},
                        {hx - hr, hy - 1.5f * dpi},
                        {hx,      hy - hr},
                        {hx + hr, hy - 1.5f * dpi},
                    };
                    Gdiplus::Pen hostPen(colRed, std::max(1.2f, 1.35f * dpi));
                    g.DrawLines(&hostPen, roof, 4);
                    g.DrawLine(&hostPen, hx + hr, hy - 1.5f * dpi, hx + hr, hy + 2.0f * dpi);
                    Gdiplus::SolidBrush hostDot(colRed);
                    g.FillEllipse(&hostDot, hx - 2.0f * dpi, hy - 2.0f * dpi, 4.0f * dpi, 4.0f * dpi);
                }

                // Bottom-left quiet geospatial telemetry line
                Gdiplus::Font capMono(&monoFam, 9.5f * dpi, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
                g.DrawString(L"MIL-STD-2525D  ·  WGS-84", -1, &capMono,
                             Gdiplus::PointF(cx0 + 14.0f * dpi, cy0 + ch - 22.0f * dpi), &dimBr);

                g.Restore(leftClip);
            }

            // Continuous 1px structural dividers (top header rule + left/right tonal seam)
            {
                Gdiplus::Pen rulePen(colRuleMain, 1.0f);
                g.DrawLine(&rulePen, cx0, bodyY, cx0 + cw, bodyY);
                g.DrawLine(&rulePen, seamX, bodyY, seamX, cy0 + ch);
            }

            // 5. Right 64% Elevated Carbon Briefing & Telemetry Chassis
            const float padX = 24.0f * dpi;
            const float rx0 = seamX + padX;
            const float rcw = (cw - leftW) - padX * 2.0f;

            // Eyebrow line
            {
                Gdiplus::Font eyeMono(&monoFam, 10.5f * dpi, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
                Gdiplus::Font eyeZh(&uiFam, 10.5f * dpi, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
                Gdiplus::SolidBrush orgBr(colTacOrg);
                Gdiplus::SolidBrush dimBr(colInkDim);
                Gdiplus::RectF eyeBnd;
                g.MeasureString(L"TACTICAL SIMULATION", -1, &eyeMono, Gdiplus::PointF(0, 0), &eyeBnd);
                g.DrawString(L"TACTICAL SIMULATION", -1, &eyeMono, Gdiplus::PointF(rx0, bodyY + 22.0f * dpi), &orgBr);
                g.DrawString(L"·  多域联合仿真工作台", -1, &eyeZh,
                             Gdiplus::PointF(rx0 + eyeBnd.Width + 6.0f * dpi, bodyY + 21.0f * dpi), &dimBr);
            }

            // Bold Brand Title with 3px Tactical Amber-Orange left prefix bar (exact match to Scenario List!)
            {
                const float ty = bodyY + 46.0f * dpi;
                Gdiplus::SolidBrush barBr(colTacOrg);
                g.FillRectangle(&barBr, rx0, ty + 3.0f * dpi, 3.0f * dpi, 24.0f * dpi);

                Gdiplus::Font titleFont(&latinFam, 24.5f * dpi, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
                Gdiplus::SolidBrush heroBr(colInkHero);
                g.DrawString(L"Super-DDCCSS-WWorld", -1, &titleFont, Gdiplus::PointF(rx0 + 11.0f * dpi, ty), &heroBr);

                Gdiplus::Font subFont(&uiFam, 13.5f * dpi, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
                Gdiplus::SolidBrush bodyBr(colInkBody);
                g.DrawString(L"多域航空物理仿真与实战推演平台", -1, &subFont,
                             Gdiplus::PointF(rx0, ty + 35.0f * dpi), &bodyBr);
            }

            // Recessed 0px 3-Column Hardware Spec Block (exact twin of Scenario List 4-col telemetry well!)
            {
                const float sy = bodyY + 114.0f * dpi;
                const float sh = 52.0f * dpi;
                Gdiplus::SolidBrush wellBr(colRecess);
                Gdiplus::Pen wellPen(colRuleBox, 1.0f);
                g.FillRectangle(&wellBr, rx0, sy, rcw, sh);
                g.DrawRectangle(&wellPen, rx0, sy, rcw, sh);

                const wchar_t* lbls[3] = {L"图形管线", L"飞行力学", L"当前版本"};
                const std::wstring vals[3] = {L"Vulkan 3-D", L"JSBSim 6-DOF", verW};
                Gdiplus::Font lFont(&uiFam, 10.5f * dpi, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
                Gdiplus::Font vFont(&monoFam, 12.5f * dpi, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
                Gdiplus::SolidBrush dimBr(colInkDim);
                Gdiplus::SolidBrush valBr(colInkTitle);

                const float colW = rcw / 3.0f;
                for (int ci = 0; ci < 3; ++ci) {
                    const float xCell = rx0 + static_cast<float>(ci) * colW;
                    if (ci > 0) {
                        Gdiplus::Pen sepPen(Gdiplus::Color(255, 42, 47, 56), 1.0f);
                        g.DrawLine(&sepPen, xCell, sy + 10.0f * dpi, xCell, sy + sh - 10.0f * dpi);
                    }
                    g.DrawString(lbls[ci], -1, &lFont, Gdiplus::PointF(xCell + 12.0f * dpi, sy + 9.0f * dpi), &dimBr);
                    g.DrawString(vals[ci].c_str(), -1, &vFont, Gdiplus::PointF(xCell + 12.0f * dpi, sy + 27.0f * dpi), &valBr);
                }
            }

            // 6. Bottom Progress Track (Sharp 0px Recessed Track + Tactical Amber-Orange Fill)
            {
                const float barY = cy0 + ch - 62.0f * dpi;
                const float barH = 8.0f * dpi;

                Gdiplus::Font stFont(&uiFam, 12.0f * dpi, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
                Gdiplus::SolidBrush stBrush(colInkBody);
                const std::wstring stageW = utf8ToWide(stageCopy);
                g.DrawString(stageW.c_str(), -1, &stFont, Gdiplus::PointF(rx0, barY - 22.0f * dpi), &stBrush);

                const int pct = std::clamp(static_cast<int>(std::lround(shownProgress * 100.0f)), 0, 100);
                wchar_t pctBuf[16];
                swprintf(pctBuf, 16, L"%d%%", pct);
                Gdiplus::Font pctFont(&monoFam, 12.5f * dpi, Gdiplus::FontStyleBold, Gdiplus::UnitPixel);
                Gdiplus::RectF pb;
                g.MeasureString(pctBuf, -1, &pctFont, Gdiplus::PointF(0, 0), &pb);
                Gdiplus::SolidBrush pctBrush(colTacOrg);
                g.DrawString(pctBuf, -1, &pctFont, Gdiplus::PointF(rx0 + rcw - pb.Width, barY - 22.0f * dpi), &pctBrush);

                // Sharp 0px track background
                Gdiplus::SolidBrush trBg(colLeftWell);
                Gdiplus::Pen trBdr(colRuleBox, 1.0f);
                g.FillRectangle(&trBg, rx0, barY, rcw, barH);
                g.DrawRectangle(&trBdr, rx0, barY, rcw, barH);

                // Tactical Amber-Orange progress bar with chamfered leading edge
                const float fillW = std::max(6.0f * dpi, (rcw - 2.0f) * std::clamp(shownProgress, 0.02f, 1.0f));
                Gdiplus::SolidBrush fillBr(colTacOrg);
                g.FillRectangle(&fillBr, rx0 + 1.0f, barY + 1.0f, fillW, barH - 2.0f);

                // Subtle moving amber highlight sweep along filled bar
                const float pulsePos = static_cast<float>(std::fmod(elapsedS * 0.68, 1.35)) - 0.2f;
                const float sheenX = rx0 + 1.0f + pulsePos * fillW;
                const float sheenW = 36.0f * dpi;
                if (fillW > 18.0f * dpi) {
                    const auto savedBar = g.Save();
                    g.SetClip(Gdiplus::RectF(rx0 + 1.0f, barY + 1.0f, fillW, barH - 2.0f));
                    Gdiplus::LinearGradientBrush shBrush(
                        Gdiplus::PointF(sheenX - sheenW, barY), Gdiplus::PointF(sheenX + sheenW, barY),
                        Gdiplus::Color(0, 255, 210, 160), Gdiplus::Color(0, 255, 210, 160));
                    Gdiplus::Color shCols[3] = {
                        Gdiplus::Color(0, 255, 210, 160),
                        Gdiplus::Color(115, 255, 210, 160),
                        Gdiplus::Color(0, 255, 210, 160),
                    };
                    Gdiplus::REAL shPos[3] = {0.0f, 0.5f, 1.0f};
                    shBrush.SetInterpolationColors(shCols, shPos, 3);
                    g.FillRectangle(&shBrush, sheenX - sheenW, barY + 1.0f, sheenW * 2.0f, barH - 2.0f);
                    g.Restore(savedBar);
                }

                // Bright leading tick on active fill edge
                Gdiplus::SolidBrush leadBr(colTacOrgHi);
                g.FillRectangle(&leadBr, rx0 + 1.0f + std::max(0.0f, fillW - 3.0f * dpi), barY + 1.0f, 3.0f * dpi, barH - 2.0f);
            }

            // Quiet footer line
            {
                Gdiplus::Font footFont(&uiFam, 10.5f * dpi, Gdiplus::FontStyleRegular, Gdiplus::UnitPixel);
                Gdiplus::SolidBrush footBrush(colInkDim);
                g.DrawString(L"实时 6-DOF 飞行力学 · 机载传感器与导弹物理引擎 · 舰载与多域协同", -1, &footFont,
                             Gdiplus::PointF(rx0, cy0 + ch - 28.0f * dpi), &footBrush);
            }

            g.Restore(saved);

            // Outer crisp 1px sharp hardware perimeter
            {
                Gdiplus::Pen rimPen(colRuleMain, 1.0f);
                g.DrawRectangle(&rimPen, cx0, cy0, cw, ch);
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
