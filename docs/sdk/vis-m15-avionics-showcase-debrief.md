# VIS-M15: Physical-Fidelity Showcase — Live Sensor MFDs, Fog-of-War Split-View & X-Ray/Debrief

**Delivered:** 2026-11-29 (`main`, base `0371b6ef`)
**Scope:** Fighter Avionics MFD Suite (Live + Replay parity), Dual-Reality Referee Truth vs. Strict Agent Fog-of-War (`truth == 0`), 3-D Engineering Showcase Overlays (`B-37` RCS Polar Shell, Airframe X-Ray Cutaway, `FragmentFieldV1`/Kingery-Bulmash/THOR Terminal Kill-Cam), and Tacview-Grade `.fsrec` Debrief Timeline with Replay-Only Slow-Motion.

---

## 1. Architecture & ABI-Preservation Contract

The Viewer remains strictly a read-only presentation client: zero RF link-budget, jamming, Doppler clutter, optical/IR/LRF radiometry, SAR/weather backscatter, `B-33` mass/CG, `B-37` RCS, `FragmentFieldV1`, Kingery-Bulmash, or Project THOR equations are duplicated in visualization or UI code. Every displayed metric originates inside `fsim::session::World`.

- **Frozen Contracts Preserved Byte-for-Byte:** `WorldLayout v9`, `VehicleState`, `VehicleSample`, `fsrec v8`, `DebrisLayoutV1`, `CombatVfxLayoutV1`, `TacticalOverlayLayoutV1`, `FusionFrameV1`, `WeaponDiagnosticsV1`, `FlightModel` vtable, and all public C++, C99, and Python ABIs are untouched.
- **Additive Wire Layout (`src/contracts/world_stream/AvionicsShowcaseLayoutV1.h`):** Eight frozen `alignas(8)` trivially copyable wire records with strict finite, bounds, reserved-zero, and passive-LRF invariants (`lrfRangeM == 0` and `lrfClosureMs == 0` whenever `kAvOptLrfActive == 0`):
  - `AvionicsOpticalContactWireV1` (`128 B`): own-sensor EO/IR/EOTS/IRST/DAS gimbal bearing, local track ID (never truth ID), aerodynamic $T_{\text{skin}}$, in-band contrast radiant intensity (`W/sr`), SNR, passband, flare/plume flags, and gated active LRF slant range & closure.
  - `AvionicsRadarContextWireV1` (`160 B`): own-radar receiver vertical EA jammer azimuth strobes (up to 8), Doppler notch centre/half-width, ground clutter floor, ambient jamming noise elevation, and tentative/confirmed/false-alarm track counts.
  - `AvionicsSmsCgWireV1` (`128 B`): station/bay store counts, live gun rounds remaining/capacity, live vs. dry mass & fuel playtime, live vs. dry 3-D CG offset (`B-33`), and pending C2 `ROLE_QB` consent banner.
  - `AvionicsSwathDetailWireV1` (`256 B`): 16×8 SAR spotlight backscatter + NESZ + resolution + jamming degradation, 16×8 Weather radar `dBZ` sweep grid, and 16-bin AGL terrain clearance profile.
  - `AvionicsRcsPolarWireV1` (`1408 B`): 36×9 (`324`-sample) centi-`dBsm` 3-D RCS polar grid for both Clean airframe and Loaded Stores (`B-37`), nose/beam summaries, and external-store average delta (`dB`).
  - `AvionicsComponentStateWireV1` (`64 B`): vulnerable internal airframe component health, fuel tank fill fraction, core thermal temperature, burning/leaking/destroyed flags, and fragment hole area.
  - `AvionicsTerminalKillWireV1` (`1824 B`): detonation burst ECEF, closest victim origin & miss distance, proximity-fuze radius, TNT equivalent, Kingery-Bulmash `50 kPa` & `20 kPa` overpressure radii, `FragmentFieldV1` thrown/striking counts + up to 32 fragment trajectory rays, and up to 16 Project THOR skin-entry/internal component hits.
  - `AvionicsRangeDopplerWireV1` (`8320 B`): native signal-level `128×64` quantized Range-Doppler map, PRF, ambiguous range/rate, main-beam clutter & notch speeds, and up to 16 CFAR detection peaks — providing full Live + Replay parity.
- **Wait-Free Triple-Buffered IPC & Lazy Replay Sidecar (`src/foundation/transport/AvionicsShowcaseSegmentV1.{h,cpp}`):**
  - Triple-buffered seqlock shared memory `fsim.m15.v1.<world>` published alongside `WorldPublisher` / `WorldMirror`.
  - Lazy `<recordPath>.m15` (`FSM151`) companion recorder & replay reader wired uniformly across `SessionSnapshot`, `LiveMirrorSessionSource`, `ReplaySessionSource`, and `DemoSessionSource` so Live Mirror and `.fsrec` Replay render from the exact same `AvionicsShowcaseFrameV1` contract.
- **Native Collector (`src/simulation/runtime/world/WorldAvionicsShowcase.cpp`):**
  - `World::collectAvionicsShowcaseFrame()` populates all eight wire arrays directly from native sensors, radar maps, `B-33` flight mass/CG, `B-37` RCS, internal airframe damage state, and C2 queues.
  - `World::captureAvionicsFragmentKillV1()` and `World::captureAvionicsImpactKillV1()` capture terminal forensic snapshots inside `WorldWeaponEffectsDiagnostics.cpp`, retaining the closest victim record so far-field blast evaluations never overwrite direct-hit forensic telemetry.

---

## 2. Fighter Avionics MFD Suite (`AvionicsMfdGui` & `MissionGui`)

- **FCR B-Scope & Native Range-Doppler Parity (`src/visualization/ui/MissionGui.{h,cpp}`):**
  - Renders vertical EA jammer azimuth strobe bars (`JAM`), Doppler notch footer (`NOTCH` + clutter/noise elevation), and tentative vs. confirmed track counts on the FCR B-Scope.
  - Renders the native `128×64` green-phosphor Range-Doppler map (`drawNativeRangeDopplerWire`) identically in both **Live Mirror** and **`.fsrec` + `.m15` Replay** with live CFAR target lock peaks.
- **Full 360° Polar RWR / EW Threat Ring (`MissionGui::drawEwPanel`):**
  - Driven strictly by own-platform RWR/ESM intercepts, plotting emitter priority glyphs (`S`/`T`/`L`/`M`/`J`/`D`) and bearing-only strobe vectors without ever exposing truth slant range.
- **Four Dockable MFD Windows (`src/visualization/ui/AvionicsMfdGui.{h,cpp}`, `0.000 ms` when unchecked):**
  - **EO/IR / EOTS / IRST Targeting Pod FLIR (`kPanelEoir`):** White-Hot / Black-Hot toggle, physical aerodynamic $T_{\text{skin}}$ & contrast radiant intensity (`W/sr`) thermal target rendering, flare/plume bloom, and strict `PASSIVE · NO RNG` vs. active `LRF` slant range & closure readout.
  - **Live Missile Seeker-Head Terminal PiP (`kPanelSeekerPip`):** Compact MFD view consuming native `WeaponDiagnosticsV1` thermal focal-plane / RF range-Doppler gate data with clean native `TacticalRadarVolumeWireV1` seeker-cone fallback.
  - **SAR Spotlight & Weather / Terrain Clearance (`kPanelSarWx`):** 16×8 SAR spotlight backscatter map (showing NESZ and RF jamming noise-floor degradation), 16×8 green/yellow/red/magenta `dBZ` weather fan sweep, and 16-bin AGL terrain-clearance elevation profile.
  - **HSD & SMS / Gun / Live Mass & CG (`kPanelHsdSms`):** Top-down HSD (Link 16 peers, `FusionRecordV1` fused tracks + covariance ellipses, playtime ring, pending C2 `ROLE_QB` consent banner) paired with SMS store/bay inventory, live gun magazine counter, and real-time `B-33` CG shift gauge.
- **Workspace & Controls:** Accessible via `--workspace avionics` (`WorkspacePreset::Avionics`) or individual toggles in the panel dropdown (`kPanelAll = 0x7FFu`, persisted in `ViewerPrefs`; Viewer UI labels are rendered in Simplified Chinese per project UI policy).

---

## 3. Dual-Reality Referee Truth vs. Strict Agent Fog-of-War (`FogOfWarView`)

- Implemented in `src/visualization/ui/FogOfWarView.{h,cpp}`, cycled via `[F]`, top-bar Fog-of-War selector, 3-D Layers menu, or `--fog-of-war truth|agent|split`:
  - **`RefereeTruth` (Mode 0):** Standard omniscient referee view (`0.000 ms` overhead).
  - **`AgentFogOfWar` (Mode 1, strict `truth == 0`):** `computeAgentVisibleSlots()` hides hostile/unperceived truth vehicles across the 3-D scene (`VehicleVisuals` + trails), 3-D HUD callsigns, **and** the bottom-left vehicle list (`MonitorGui::setAgentVisibleMask`). Renders the Agent-scoped HUD ribbon, pending C2 `ROLE_QB` consent banner, fused-track covariance rings, and bearing-only RWR/EO-IR strobes — guaranteeing zero truth target IDs or unperceived enemies leak into Agent views.
  - **`SplitComparison` (Mode 2):** Synchronized side-by-side `REFEREE TRUTH | AGENT FOG-OF-WAR (truth=0)` tactical comparison canvas with adaptive range scaling (`>= 10 km`) and vertical label de-overlap, adding zero duplicate cloud or scene raymarch passes.

---

## 4. 3-D Engineering Showcase Overlays (`EngineeringOverlay`)

- Implemented in `src/visualization/vfx/effects/EngineeringOverlay.{h,cpp}` and `assets/clouds/shaders/engineering_overlay.{vert,frag}` (`glslangValidator -V` clean), drawn in `overPass` with floating-origin eye-relative vertices and reverse-Z `sceneDepthTex` occlusion (`projection[2][2]` / `projection[3][2]`):
  - **3-D RCS Polar Lobe Shell (`kEngRcsLoaded`, `kEngRcsClean`, `--engineering rcs|rcs-clean|rcs-delta`):** Renders the loaded-stores 3-D spectral RCS lobe shell around the selected aircraft alongside the cyan Clean-airframe reference wireframe cage, visually exposing `B-37` external-store / open-bay RCS deltas (`dBsm`).
  - **Airframe Internal X-Ray Cutaway (`kEngXRay`, `--engineering xray`):** Renders internal fuel tanks (live fill level, leaking/burning state), engine thermal cores, cockpit crew, control actuators, live golden 3-D CG (`B-33`) vs. dry CG marker, and live control-surface deflection vectors.
  - **Terminal Kill-Cam (`kEngKillCam`, `--engineering killcam`):** Draws proximity-fuze initiation geometry, Kingery-Bulmash `50 kPa` and `20 kPa` blast overpressure spheres, dashed `FragmentFieldV1` fragment trajectory rays, and crimson Project THOR skin-entry / struck internal component markers, paired with a native forensic telemetry legend in `MonitorGui`.
- Costs **`0.000 ms`** CPU & GPU when disabled.

---

## 5. Tacview-Grade `.fsrec` Debrief Timeline & Replay-Only Slow-Motion (`DebriefTimeline`)

- Implemented in `src/visualization/ui/DebriefTimeline.{h,cpp}`, `ReplaySessionSource.{h,cpp}`, and `MonitorGui::drawReplayBar()`:
  - Scans `.fsrec` and companion `.vfx` / `.tact` / `.m15` / `.debris` sidecars into a chronological `DebriefEvent` index (Detect, Lock, Jam, C2 Consent, Launch, Chaff/Flare, Gun Burst, Proximity Fuze, Component Kill, Catastrophic Breakup).
  - Plots color-coded event pins directly along the replay scrubber with hover tooltips, click-to-jump-and-focus onto the involved vehicle, and an expandable chronological event popover.
  - Exposes replay-only playback speed selection (`0.05×`, `0.1×`, `0.2×`, `0.5×`, `1.0×`, `2.0×`, `--replay-speed`) clamped via `clampReplaySpeed()`. Live runs unconditionally lock `timeFactor = 1.0` (1× real time).

---

## 6. Verification Evidence (2026-11-29)

### Dual-Preset Builds & Automated Verification (`0` `-Werror` warnings, `glslangValidator` clean)
- **`ucrt64-release`:**
  - Targeted CTest suite: **15/15 PASSED** (`30.21 s`): `contracts`, `include_view_{contracts,ipc,render,scene,ui,viewer}`, `mandatory_presentation`, `vis_m14_ui` (incl. `B-43` `1600×900 @ 150% DPI`), `combat_vfx`, `tactical_overlays`, `viewer_session`, `vis_m15_transport` (**4/4 cases, 75 assertions**, `1.22 s`), `vis_m15_ui` (**4/4 cases, 46 assertions**, `0.02 s`), `sdk_boundary` (`3.05 s`).
  - `fsim_render_tests "~[gpu]"`: **76/76 test cases PASSED (6,002 assertions)**.
  - Note: `include_view_session` remains a pre-existing unrelated failure in `build/ucrt64-release` caused by empty Jolt generator-expression defines (`;;;`).
- **`ucrt64-headless`:**
  - Targeted & ABI CTest suite: **9/9 PASSED** (`29.58 s`): `contracts`, `simulation_api_link`, `training_link`, `world_adapter_compatibility`, `c_abi` (`23.39 s`), `combat_vfx` (`0.73 s`), `tactical_overlays` (`1.59 s`), `vis_m15_transport` (`1.21 s`), `sdk_boundary` (`2.49 s`).

### Native 4K Fullscreen Visual Acceptance (`3840×2160`, RTX 5070 Ti, `WinSta0\Default` via `desktop-gui` MCP)
All visual runs executed fullscreen at primary display resolution `3840×2160` with full Earth imagery, terrain, clouds, ocean, sunlight, aircraft shadows, exhaust, contrails, NVIDIA Flow volumetric fire/smoke, and GPU particles enabled on a 4-ship live-combat recording (`vis_m15_showcase.fsrec` + `.m15` / `.tact` / `.debris` / `.vfx`, `AIM-120C` launch + `1.0 m` proximity detonation against `red-flanker-1` at `t = 12.12 s`):

| Verified View | Configuration | Steady 4K FPS | Visual Checks Verified |
| --- | --- | --- | --- |
| Avionics MFD + Strict Agent Fog-of-War | `--workspace avionics --fog-of-war agent` | **159–160 FPS** | Full MFD suite (FCR vertical `JAM` strobe + `18.5 km` burn-through readout, native `128×64` green-phosphor `AN/APG-68(V)9` R-D in Replay, 360° Polar RWR with `T`/`M` threat glyphs & bearing-only strobes, EO/IR FLIR, HSD/SMS/gun `500/500`/CG gauge); strict `truth == 0` hides enemy slots in 3-D scene, HUD tags, and bottom-left vehicle list |
| Dual-Reality Split Comparison | `--workspace avionics --fog-of-war split` | **160 FPS** | Synchronized `REFEREE TRUTH \| AGENT FOG-OF-WAR (truth=0)` side-by-side canvas with adaptive 12 km scaling, de-overlapped labels, and zero duplicate cloud raymarch cost |
| 3-D RCS Polar Shell (`B-37`) + Airframe X-Ray | `--engineering rcs-delta,xray` | **160 FPS** | Sculpted translucent Loaded-Stores 3-D RCS lobe shell + cyan Clean-airframe reference wireframe cage (`+7.2 dB` delta for `4 ext AIM-120C-7 AMRAAM`) + F-16C internal fuel tanks, engine core, crew, and golden live 3-D CG (`B-33`) |
| Replay-Only `0.1×` Slow-Mo + Terminal Kill-Cam & Debrief Timeline | `--engineering killcam,xray --replay-speed 0.1` | **160 FPS** | 15-event Tacview debrief bar with color-coded scrubber pins, hover tooltips, click-to-jump-and-focus, native R-D CFAR lock peak, and `red-flanker-1` forensic overlay (`miss 1.0 m`, `50 kPa = 8.8 m / 20 kPa = 15.1 m`, `1425/1688` fragments, `THOR = 7`: 7 crimson THOR hit markers + dashed `FragmentFieldV1` rays + destroyed twin AL-31F engines + volumetric Flow fireball) |
