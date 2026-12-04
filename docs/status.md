# Current capabilities and milestone status

> **v1.0.0 & Post-Release Engineering Hardening (Non-MA Delivery; SIM-M03 OEM Calibration & Open Boundaries Tracked Separately):** Phase 1 (**SIM-M04 → SIM-M10**, `f3d7f6f`), Phase 2 sprints (**VIS-M12 + VIS-M12b**, **VIS-M11 + VIS-M11 v2 + VIS-M11b**, **VIS-M13**, **SIM-M11**, **VIS-M14**, the **24-AAM Calibration Program**, **VIS-M15**, and **SIM-M12**), the **v1.0.0** closure tracks (`SIM-M02` rotorcraft closure, multi-turret DIRCM + additive C99/Python DRFM deception API, released-munition ground/water cratering, manned pilot ejection, Flow 6-lobe recalibration, and dual-preset `Platform M5` packaging), and the post-`v1.0.0` engineering hardening pass (full 35-aircraft Hangar producer-epoch parity + 44/44 GPU `rcs.bin` refresh, dedicated `TacticalDircmBeamWireV1` & `DebrisArchetypeV1` ejection wire contracts, data-driven `ejection_seat` flag, presentation-side crater `PoolFire`, CI/packaging hygiene, and dual-preset verification) are delivered on `main`. Equipment calibration (`SIM-M03` / `B-36`, `B-50`, `B-66`), owner fixed-equipment disposition (`B-38`), upstream NVIDIA Flow single-device interop (`B-61`), and formal upper-layer MA runtime / DRL training remain explicitly open. See [v1.0.0 Release Acceptance](sdk/v1-release-acceptance.md) and [Phase 2 Roadmap](superpowers/plans/2026-11-26-phase2-vfx-destruction-performance-roadmap.md).

<!-- V1-RELEASE 2026-12-03 delivery begin -->
v1.0.0 Release Closure & Post-Release Hardening (Legacy Baseline & SIM-M02 Rotorcraft Closure, Multi-Turret DIRCM + DRFM Deception API, Munition Craters, Pilot Ejection, Dual-Preset Platform M5 & 35-Aircraft Hangar/RCS Parity, 2026-12-03, `main` chain `d6b54d75` → `b4bc16b6` → `2fe1bc1b` → `d05de371` (`v1.0.0`) → post-`v1.0.0` hardening, closes **SIM-M02** deferred rotorcraft, **B-59** crater/residual-fire follow-up, and **VIS-M11** pilot ejection optional deliverable):
- **Track 1 — Legacy Baseline & `SIM-M02` Deferred Rotorcraft Closure (`d6b54d75`, hardened post-`v1.0.0`)**:
  - Cleared all 4 legacy baseline test failures: `architecture_boundary` & `architecture_configured` (`0` violations), `fsim_tests "[damage]"` (`mig29a` left-wing break test probing the left-wing CG region directly with unfiltered `Role::Debris` counting), `mission_episode` (`aim120c`), and all 4 formerly deferred rotorcraft populations (`cf2`, `iris`, `uh1h`, `uh60`), closing all **28/28** formerly deferred `SIM-M02` native CTest cases, all **4/4** deferred Python rotorcraft methods, and `liquid_population_native.{cf2,iris,uh1h,uh60}` while preserving the immutable 2026-11-01 historical deferral ledger (`docs/data/sim-m02-deferred-rotor-issues-20261101.json`) byte-identical.
- **Track 2 — Multi-Turret DIRCM, Additive C99/Python DRFM API, Munition Craters, Pilot Ejection & Flow Recalibration (`b4bc16b6`, `2fe1bc1b`, hardened post-`v1.0.0`)**:
  - **2A (DIRCM & DRFM)**: Extended DIRCM up to `kMaxTurrets = 4` independent gimballed laser turrets (with single-turret immediate closer-threat handover); added additive C99 & Python DRFM deception APIs (`fsim_vehicle_ea_deception` / `fsim_ea_deception_command` at `ABI 1.78`, `Vehicle.jam_deception`, `Agent.jam_deception`, keeping `Agent` `truth == 0` and all existing ABIs frozen; re-rendered `docs/sdk/boundary.md` with `--vision-dll` to **`2,068` entry points (`794` C++, `573` C, `701` Python; `0` errors)**); separated optical DIRCM transport into dedicated `TacticalDircmBeamWireV1` (`80 B`, `alignas(8)`) over shm and `.tact` `'D'` chunks while keeping `TacticalJammerLobeWireV1` (`96 B`) RF-only; added 3-D emerald-cyan own-slot DIRCM laser beams, translucent magenta-cyan DRFM deception lobes, and FCR/HSD/RWR MFD false-target & active-EW readouts (with DRFM classification markers strictly gated off under `AgentFogOfWar`).
  - **2B (Munition Ground/Water Cratering — closes `B-59` follow-up)**: Added `DebrisField::spawnMunitionCrater()` wired on both causal live-released weapon impact (`if (causal)`) and direct `World::detonate()` in `WorldDamage.cpp` using a unified `World::detectImpactSurfaceAt()` surface classifier and warhead-scaled AGL gate, producing 5 crater layers (`ScorchMark`, `DustPlume`, `VoronoiShard` ejecta, `BurningChunk` cores, `SparkEmber`) with presentation-side ground-colliding NVIDIA Flow `PoolFire` derived directly in `FlowVolumes` from grounded burning crater cores (`0` synthetic `EngagementKind::Fire` records), and hydrodynamic geyser + `FoamWake` with zero scorch/fire on water.
  - **2C (Manned Pilot Ejection — `VIS-M11` optional deliverable)**: Added dedicated `DebrisArchetypeV1::{EjectionCanopy,EjectionSeat,EjectionParachute}` (preserving frozen `104 B` `DebrisBodyWireV1`) driven by an explicit data-driven `"ejection_seat"` boolean in Hangar-generated `*.damage.json` (zero hard-coded airframe name lists, deducting `232 kg` ejected mass from residual wreck mass), spawning a jettisoned bubble canopy, `0.65 s` solid-rocket ACES-II ejection seat with white smoke trail, and clear-air rocket climb into a smooth 24-gore matte ripstop `C-9` international-orange/white parachute with 12 suspension shroud lines and pilot figure descending steadily at `~5.5 m/s`.
  - **Flow Recalibration & Camera Director/Controller Retention**: Recalibrated 6-lobe `FlowFires::detonation()` (`flightsim-flow-calibrate check` **`12/12` PASS, `0` outside tolerance**); fixed `CameraDirector` and `CameraController::update()` so detached `Mode::Free` / `--view` cameras strictly retain their configured focus and altitude when tracked vehicles are destroyed, re-attach cleanly on `Free -> Chase`, and exclude ejection archetypes from wreck-centroid glide.
  - **4K Fullscreen Visual & `--stats` GPU Acceptance (NVIDIA GeForce RTX 5070 Ti, `3840×2160`, 1× real time, `--sun-utc 19`, complete scene enabled via `desktop-gui` MCP)**:
    - `UH-60A` runway touchdown & `UH-1H` hover (`rotor_uh60_land.fsrec`): **`158.5–160.1 fps`** (`runways 0.020 ms`, `vehicles+exhaust 0.006–0.008 ms`, total 4K GPU **`4.24–4.54 ms`**), zero tire penetration, full rotor shadows & downwash.
    - `KC-46A` DIRCM laser + `EA-18G` DRFM 3-D lobe + `F-16C` FCR DRFM false-target counter & Range-Doppler (`ew_dircm_drfm.fsrec`): locked **`159.9–160.3 fps`** (`tactical 3d 0.003–0.006 ms`, total 4K GPU **`4.68–4.99 ms`**).
    - Dual live-released `Mk 82` ground craters & residual `PoolFire` (`mk82_crater.fsrec`): **`158.7–160.4 fps`** at detonation/early burn (total 4K GPU **`1.41–2.98 ms`**) and **`146.9–151.6 fps`** at full-viewport 4,096-leaf close-up (`debris solid 0.004 ms`).
    - `F-16C` midair kill & `C-9` pilot parachute descent (`pilot_ejection.fsrec`): **`155.8–162 fps`** (`debris solid 0.002–0.012 ms`, total 4K GPU **`4.44–5.39 ms`**).
- **Track 3 — Dual-Preset Verification, Platform M5 Packaging & 35-Aircraft Hangar/RCS Parity (`v1.0.0` + post-release hardening)**:
  - Removed compiled-in source-tree `runways.bin` fallback from `RunwayCatalog` (packaging `share/flightsim/config/runways.bin` once across build trees, Python wheels, SDK and Viewer `dist` trees, verified by SHA-256 in `RunPackageConsumer.cmake` and `TestDistComponents.cmake`); enforced `--require-all-aircraft` in `check_rcs.py` and added fast sub-second `hangar_producer_epoch` CTest/CI gate (`tools/validation/resources/check_hangar_epoch.py`).
  - Rebuilt all 35 aircraft Hangar models (`31` fixed-wing + `4` rotorcraft, including B-57/B-59 generator-owned `exhaust_k` & turboprop/rotorcraft manifests) and refreshed all stale GPU `rcs.bin` tables on RTX 5070 Ti (**`35/35` Hangar producer-epoch parity**, **`44/44` `resource_rcs_binding` PASS**, verified byte-identical `c172` rebuild parity).
  - Full dual-preset CTest totals, `dist` + installed consumer receipts, and post-hardening 4K visual spot-check evidence are recorded in [v1.0.0 Release Acceptance](sdk/v1-release-acceptance.md). Honest OEM/owner/upstream boundaries remain open under `B-36`, `B-38`, `B-50`, `B-61`, and `B-66`.
<!-- V1-RELEASE 2026-12-03 delivery end -->

<!-- SIM-M12 2026-12-02 delivery begin -->
SIM-M12 (Whole-Program Closure, Dual-Preset Verification, Platform M5 Packaging & 4K Fullscreen Visual Acceptance, 2026-12-02, `main` chain `cf0fffec` → `c04a6d8c` → `6394baed` → `556b270d` → `4bb783d4` → `1508dd1f` → SIM-M12, closes **B-20..B-27**, **B-29**, **B-31**, **B-32**, **B-34**, **B-37**, **B-39**, **B-44**, **B-45**, **B-48**, **B-49**, **B-64**, **B-65**, **B-67**):
- **Tracks A–D Delivered on `main`**:
  - **Track A (`cf0fffec`, B-65)**: Fixed `.github/workflows/ci.yml` headless JoltPhysics dependency, `include_view_session`, and dual-pulse/ramjet store burn checks.
  - **Track B1 (`c04a6d8c`, B-20..B-25, B-44, B-45)**: Closed B-52H/Mirage 2000/Typhoon post-launch swings, inertia-scheduled loaded-fighter roll (`F-16C`/`F-22A`), U-2S low-speed Dutch-roll damper, velocity anti-windup / recovery `DEVIATING`, thrust-limited speed-floor pitch-for-speed descent (`C172`), and dual-load (`spawn` + `full`) **70/70** stability tracking.
  - **Track B2 (`6394baed`, B-26, B-27, B-29, B-64)**: Added loaded-weight performance table rows (`kBeyondHeaviest`), departure-checked `alpha_max` (`RQ-4B`/`E-7A`), 35/35 service-ceiling grid agreement, and `Su-25` MIL-F-8785C Level 1 short-period damping.
  - **Track C1 (`556b270d`, B-31, B-32, B-39, B-48)**: Closed `EA-18G` ventral main gear doors; added rotorcraft carriage/manifest pipeline + `UH-60` 4-station ESSS stub wings & `uh60-tank-230gal` ERFS tank; authored `AN/ALQ-99` 4-blade nose RAT & pod profiles; established budgeted AAM visual meshes (`13,158–36,584` tris across all 24 AAMs).
  - **Track C2 (`4bb783d4`, B-34, B-49, B-37)**: Added configurable cargo mass (`fsim_vehicle_load_store_mass` / `load_store(..., mass_kg)`) + staged drogue/main parachute drag (`463l-pallet`, `cds-a22`), realistic store inertias + 3-bay distributed tank fuel CG shift, and 8 GPU-baked store `rcs.bin` tables.
  - **Track D (`1508dd1f`, B-67)**: Authored explicit engagement-mode parameters & provenance across all 17/17 `air_radar` cards and synced payload contract parity.
- **Track E Closure & Regression Resolution**: Resolved all 13 actionable dual-preset headless regressions (`sdk_boundary` 2,063 entries / 0 errors; `launch_zone` 24/24 AAM DLZs; `control_alloc` 0 steady-state heap allocs via `EngagementMatterSlot` pool; `showcase_native` causal multi-step fragment arrival; `sim_m09_encounters` default 2-bar TWS; `weapon_quality_authored_fits`, `weapon_quality_external_tanks`, `testing_scope_checker`, `component_reference_native`, `python_sdk` 70/70, `test_stores`, `test_mass_change`, and RTX 5070 Ti GPU verification/rebake of all 36 stale `rcs.bin` + `cj10a` -> **44/44** `resource_rcs_binding` PASS on both presets); fixed `.github/workflows/ci.yml` `:(exclude)aircraft/*/out/*` glob; calibrated multi-lobe spill expansion in `FlowFires.cpp` (**12/12** `flightsim-flow-calibrate check` PASS); added ABI-safe unique prefix store mesh resolution in `VehicleVisuals::resolveModel()` for frozen 15-char `WorldLayout v9` `MissionStore::store[16]` IDs (`uh60-tank-230gal`, `gripen-tank-1100l`, `typhoon-tank-1000l`). Zero ABI breaks (`WorldLayout v9`, `VehicleState`, `fsrec v8`, C++/C99/Python, `Agent` `truth == 0`) and zero `-Werror` warnings on both presets.
- **Verified Dual-Preset Suites, Platform M5 Packaging & 4K Fullscreen Acceptance (RTX 5070 Ti, `3840×2160`, 1× real time via `desktop-gui` MCP)**:
  - Dual-preset targeted core + all 13 fixed suites: **17/17 PASS** on `ucrt64-headless` (`224.83 s`) & **17/17 PASS** on `ucrt64-release` (`222.54 s`), `fsim_tests "[stores]"` + `"[mass]"` **53/53 PASS (12,610 assertions)** each, and full `python_sdk` **70/70 PASS** on both presets (7 documented pre-existing baseline failures unchanged, 0 new Track A–E regressions).
  - `Platform M5` dual-preset `dist` + installed consumers (`-L "package|launcher"`): **8/8 PASS** on `ucrt64-headless` (`210.92 s`) and **8/8 PASS** on `ucrt64-release` (`211.44 s`, `fsim-0.1.0-cp311-abi3-win_amd64.whl` 1,429 files); CI Hangar parity (`hangar stores` 54/54, `hangar effects` 89/89, `rebuild_all --only c172` 167 s) passed with **zero drift**.
  - `ucrt64-release` render/UI/viewer/vision/RCS/Flow: `fsim_render_tests "~[gpu]"` **77/77 PASS (6,013 assertions)**, `-L "render|ui|viewer" -E "viewer_screenshot"` **95/95 PASS (`47.99 s`)**, `rcs`/`vision`/`vision_c_abi`/`ui`/`viewer`/25× `include_view_*` **32/32 PASS (`78.05 s`)**, `flightsim-flow-calibrate check` **12/12 PASS**.
  - Native 4K fullscreen (`3840×2160`, complete scene enabled) verified at locked **`160 FPS`** across `EA-18G` (`B-31`/`B-39`/`B-48`), `UH-60` 4× ERFS (`B-32`), `C-130J` cargo airdrop (`B-34`), and 1v1 combat + `--overlays all --workspace avionics --stats 10` (**`159.9–160.1 fps`**, `p99 7.15–7.35 ms`, `0 late`, total 4K GPU **`2.578–2.624 ms`**). Honest OEM/owner/upstream boundaries remain open under `B-36`, `B-38`, `B-50`, `B-61`, and `B-66`. See [SIM-M12 Whole-Program Acceptance](sdk/sim-m12-program-acceptance.md).
<!-- SIM-M12 2026-12-02 delivery end -->

<!-- VIS-M15 2026-11-29 delivery begin -->
VIS-M15 (Physical-Fidelity Showcase: Live Sensor MFDs, Fog-of-War Split-View, 3-D Engineering Overlays & Tacview Debrief, 2026-11-29, `main` base `0371b6ef`):
- **Additive Avionics Showcase Wire, Wait-Free IPC & `.m15` Sidecar (`src/contracts/world_stream/AvionicsShowcaseLayoutV1.h`, `src/foundation/transport/AvionicsShowcaseSegmentV1.{h,cpp}`, `WorldPublisher.{h,cpp}`, `WorldMirror.{h,cpp}`, `src/simulation/runtime/world/WorldAvionicsShowcase.cpp`, `World.{h,cpp}`, `WorldWeaponEffectsDiagnostics.cpp`, `SessionSnapshot.h`, `LiveMirrorSessionSource.{h,cpp}`, `ReplaySessionSource.{h,cpp}`, `DemoSessionSource.{h,cpp}`)**: Frozen `alignas(8)` wire structs (`128/160/128/256/1408/64/1824/8320 B`) over triple-buffered seqlock shared memory (`fsim.m15.v1.<world>`) and lazy `<recordPath>.m15` (`FSM151`) companion sidecars, delivering 100% Live + Replay parity for own-sensor EO/IR/EOTS/IRST/LRF radiometry (strict `lrfRangeM == 0` when passive), own-radar jammer strobes/Doppler notch/track counts, SMS/gun/C2/live `B-33` CG, 16×8 SAR/Weather `dBZ` + 16-bin terrain clearance, 36×9 Clean vs. Loaded `B-37` 3-D RCS polar grids, internal component damage/thermal state, closest-victim `FragmentFieldV1` + Kingery-Bulmash + Project THOR terminal kill-cam snapshots, and native `128×64` signal-level Range-Doppler maps. Preserves `WorldLayout v9`, `VehicleState`, `fsrec v8`, `DebrisLayoutV1`, `CombatVfxLayoutV1`, `TacticalOverlayLayoutV1`, `FusionFrameV1`, `WeaponDiagnosticsV1`, and all public C++/C99/Python ABIs byte-for-byte frozen.
- **Fighter Avionics MFD Suite & Dual-Reality Fog-of-War (`src/visualization/ui/{AvionicsMfdGui.{h,cpp},FogOfWarView.{h,cpp},MissionGui.{h,cpp},MonitorGui.{h,cpp},ViewerControls.h,ViewerPrefs.{h,cpp},KeyHandler.cpp}`)**: Upgraded FCR B-Scope with vertical EA `JAM` azimuth strobes, Doppler notch footer, and full Live + Replay native `128×64` green-phosphor Range-Doppler parity; added full 360° Polar RWR threat ring (`S`/`T`/`L`/`M`/`J`/`D`, bearing-only strobes, zero truth range leak); added 4 dockable MFD windows (`kPanelEoir` White-Hot/Black-Hot FLIR + `PASSIVE · NO RNG` vs. active `LRF`, `kPanelSeekerPip` terminal missile seeker view, `kPanelSarWx` SAR/Weather/Terrain profile, `kPanelHsdSms` Link 16/fusion HSD + SMS/gun/C2/`B-33` CG gauge) under `--workspace avionics` (`0.000 ms` when unchecked). Implemented 3-mode Fog-of-War (`[F]` / `--fog-of-war truth|agent|split`): `AgentFogOfWar` strictly enforces `truth == 0` by masking hostile truth entities across the 3-D scene, trails, HUD tags, and bottom-left vehicle list (`MonitorGui::setAgentVisibleMask`), while `SplitComparison` renders a synchronized side-by-side `REFEREE TRUTH | AGENT FOG-OF-WAR (truth=0)` comparison canvas without duplicating cloud raymarch passes.
- **3-D Engineering Showcase Overlays & Tacview Debrief Timeline (`src/visualization/vfx/effects/EngineeringOverlay.{h,cpp}`, `assets/clouds/shaders/engineering_overlay.{vert,frag}`, `src/visualization/ui/DebriefTimeline.{h,cpp}`, `src/applications/viewer/main.cpp`)**: Reverse-Z depth-tested 3-D Vulkan overlays (`--engineering rcs|rcs-clean|rcs-delta|xray|killcam|all`, `0.000 ms` OFF) drawing translucent Loaded-Stores 3-D RCS polar shells + cyan Clean-airframe reference wireframes (`B-37`), translucent airframe internal X-Ray cutaways (fuel tanks, engine cores, crew, actuators, golden live 3-D `B-33` CG), and Terminal Kill-Cam overlays (proximity-fuze ring, Kingery-Bulmash `50 kPa`/`20 kPa` blast spheres, dashed `FragmentFieldV1` rays, and crimson Project THOR struck component markers). Added Tacview-grade `.fsrec` chronological debrief extraction with color-coded scrubber pins, hover tooltips, click-to-jump-and-focus, expandable chronological events popover, and strictly replay-only slow-motion (`0.05×–2.0×`, `--replay-speed`; live runs remain locked to `1×` real time).
- **Verified Dual-Preset Tests & 4K Fullscreen Acceptance (RTX 5070 Ti, `3840×2160`, `WinSta0\Default` via `desktop-gui` MCP)**: Zero `-Werror` warnings on both presets and `glslangValidator` clean; `ucrt64-release` targeted CTest **15/15 PASS** (`30.21 s`: `contracts`, `include_view_{contracts,ipc,render,scene,ui,viewer}`, `mandatory_presentation`, `vis_m14_ui`, `combat_vfx`, `tactical_overlays`, `viewer_session`, `vis_m15_transport` 4/4 / 75 assertions, `vis_m15_ui` 4/4 / 46 assertions, `sdk_boundary`) + `fsim_render_tests "~[gpu]"` **76/76 PASS (6,002 assertions)**; `ucrt64-headless` **9/9 PASS** (`29.58 s`: `contracts`, `simulation_api_link`, `training_link`, `world_adapter_compatibility`, `c_abi`, `combat_vfx`, `tactical_overlays`, `vis_m15_transport`, `sdk_boundary`). Native 4K fullscreen (`3840×2160`, complete scene enabled) verified at **`159–160 FPS`** across Avionics MFD + Agent Fog-of-War (`truth == 0`), Split Comparison, 3-D RCS (`+7.2 dB` `4 ext AIM-120C-7`) + X-Ray Cutaway, and `0.1×` Replay Terminal Kill-Cam (`red-flanker-1` `1.0 m` miss, `50 kPa = 8.8 m / 20 kPa = 15.1 m`, `1425/1688` fragments, `THOR = 7`, 15-event Tacview debrief bar). See [VIS-M15 Avionics Showcase, Fog-of-War, X-Ray & Debrief](sdk/vis-m15-avionics-showcase-debrief.md).
<!-- VIS-M15 2026-11-29 delivery end -->

<!-- AAM-24-CALIBRATION 2026-11-28 delivery begin -->
24-AAM Physical Calibration, Bug-Fix & Envelope Acceptance Program (2026-11-28, `main` base `9342bf9f`):
- **Seeker, Guidance & Reticle Physics Fixes (`src/simulation/mission_systems/components/implementations/seeker/{RadioReceiverV1.{h,cpp},ThermalReticleReceiverV1.cpp,MovingRadiatorInverseV2.cpp,MovingConicMomentsV4.h}`, `src/simulation/mission_systems/components/implementations/guidance/MeasuredPnGuidanceV2.{h,cpp}`, `tools/models/dlz/dlz_generator.cpp`)**:
  - Added receiver-internal monostatic ARH terminal short-pulse switching (`< 2,500 m` / hysteresis release `> 3,200 m`) in `RadioReceiverV1`, eliminating close-range eclipse blinding (`arh_blind: 5/8 -> 0/8`) with zero target truth access.
  - Added capped/tapered midcourse loft and bounded decaying bearing-only transient coast (`<= 0.18 s` on drop, `<= 0.35 s` on same-track coarse reticle dwell, cleared on `resetGuidanceStateV1()`) in `MeasuredPnGuidanceV2`.
  - Fixed `MovingConicMomentsV4` x87 precision under CPython (`ScopedX87ExtendedPrecision`, `0` fallbacks), accelerated `ThermalReticleReceiverV1` / `MovingRadiatorInverseV2` (`tryFastDeltaPhase`, hopeless-basin trust cap, deferred Jacobian `prepare()` until `crossingCutsInTile >= 2`, and `0.5%` structural shape margin strictly at ultra-high SNR `nullResidual > 400 * residualBound` curing rear-aspect two-patch fuselage+exhaust blinding while preserving flare refusal and cutting `thermal_reticle_receiver` to **`39.09 s`** for 57/57 cases, 325,642/325,642 assertions).
  - Raised `dlz_generator.cpp` flyout aimpoint floor (`max(publishedRangeKm * 3000, 120000)` clamped `[120, 500] km`) preventing premature aimpoint truncation on `r-27t` and `super-530d`.
- **Aerodynamics, Airframe Stability, Propulsion & Differentiated Seekers (`tools/models/hangar/hangar/{aero/mach.py,aero/tables.py,missiles.py}`, `aircraft/<24 AAMs>/*.{toml,glb,glb.manifest}`, `aircraft/stores/<24 AAMs>/*.{xml,dlz-v1.json}`, `assets/stores/<24 AAMs>.json`)**:
  - Fixed low-aspect-ratio supersonic lift-slope overprediction in `hangar/aero/mach.py` (`2*AR` for `AR*beta < 1`) and `control_grid()` float deduplication in `hangar/aero/tables.py`.
  - Stabilized and calibrated all 24 AAM airframes (notably `r73` `cg_frac = 0.43` statically stable `cm-alpha = -7.74, cn-beta = +5.31` with `1.67 m` TVC arm; `r77m` cropped-delta tail fins; `r37m` `cal = 3.6` radome; `meteor` lifting strake; `aim9x`/`irist`/`pl10`), rebuilt all 20 modified solid `.glb` meshes with `hangar_meshkit.dll` + `manifold3d` (`88/88` designs with `0` missing effects/nozzle anchors), and calibrated propulsion/dual-pulse/ramjet profiles, battery lifetimes, and Nyquist-safe (`<= 2.6 rad/s` on `64×64` IIR FPA) differentiated seekers.
  - All authored parameters retain explicit `basis: "assumed"` / `"derived"` / `"simulated"`, `equipment_calibrated: false`, and nonzero screening uncertainties; zero OEM hardware calibration is claimed.
- **Verified 24-AAM Live 6-DOF Acceptance (`tools/validation/aam_envelope_acceptance.py`), Regenerated DLZ Tables, Regressions & 4K Visual Check**:
  - **Live 6-DOF 24-AAM Suite (`OVERALL: PASS`)**: `headon_5km` **`24/24` HIT** (up from `15/24`), `nom70_env` **`21/24` HIT** (up from `14/24`, gate `>= 20/24`), `evade_7g` **`20/24` HIT** (up from `8/24`, gate `>= 20/24`), `evade_cm` **`12/24` HIT (`50.0%`)** (non-degenerate CM realism), `hobs_3km` **`6/6` HOBS-capable HIT** (up from `0/6`: `aim-9x`, `iris-t`, `asraam`, `pl-10`, `mica-ir`, `r-73`), `departures = 0`, `arh_blind = 0`, `reticle_stl = 0`, `mach_band = 0 outliers` (down from `6`).
  - **All 24 `.dlz-v1.json` Tables & Comparison Reports**: Regenerated via `fsim-dlz-generator.exe --jobs 16` (`2,408.0 s`) into `aircraft/stores/*/*.dlz-v1.json` and [dlz-published-comparison.md](research/sim-m04/dlz-published-comparison.md); updated [open-source-alignment.md](research/sim-m04/open-source-alignment.md).
  - **CTest, Hangar & Python SDK Verification (`ucrt64-release`, 0 `-Werror` warnings)**: `launch_zone` (7/7, 606 assertions, `7.67 s`), `thermal_reticle_receiver` (57/57, 325,642 assertions, `39.09 s`), `sensor_native` (**96/96** across all 24 AAMs × frameSkip 1/2/4 + countermeasure), `weapon_employment_core` (13/13, `4.43 s`), `contact_fuze_native` (12/12, `13.43 s`), `engagement_native` (`58.85 s`), `engagement_native_legacy_v2_batched_contact` (`0.79 s`), `sim_m09_encounters` (`36.35 s`), `missile_control_native` (`22.88 s`), `representative_weapon_native` (`4.03 s`), `representative_weapon_models` (`3.06 s`), `weapon_sensor_engineering`, `weapon_radio_receiver`, `weapon_radio_temporal`, `weapon_guidance`, `missile_autopilot`, `sdk_boundary`, `test_weapon_v2_assets.py` (1/1), Hangar `test_stores.py` (41/41) + `hangar effects` (`88 designs, 0 missing`), Python SDK compatibility (`282/284`, 2 pre-existing unrelated `test_mission_systems.py` EA support assertions), and `autonomous_1v1_encounter.py --headless` (`detonated`, `6.67 m` miss, `5.3×–7.5×` RTF).
  - **4K Fullscreen Visual Sanity Check (RTX 5070 Ti, `3840×2160`, 1× real time, `--sun-utc 19` via `desktop-gui` MCP)**: Calibrated 1v1 `AIM-120C` replay verified at locked `160 FPS` with full Earth/terrain/clouds/shadows/Flow/GPU particles enabled (`944 m/s` flight + `6.67 m` proximity detonation).
<!-- AAM-24-CALIBRATION 2026-11-28 delivery end -->

<!-- VIS-M14 2026-11-27 delivery begin -->
VIS-M14 (3-D Volumetric Tactical & EMSO Overlays, Fleet VFX Parity, High-DPI UI & Offline Tile Pruning, 2026-11-27, `main` base `c331fb70`, closes **B-43**, **B-57**, **B-59**):
- **Additive EMSO/Propulsion Wire, Wait-Free IPC & `.tact` Sidecar (`src/contracts/world_stream/TacticalOverlayLayoutV1.h`, `src/foundation/transport/TacticalOverlaySegmentV1.{h,cpp}`, `WorldPublisher.{h,cpp}`, `WorldMirror.{h,cpp}`, `FlightModel.h`, `JsbsimModel.{h,cpp}`, `World.{h,cpp}`)**: Frozen `alignas(8)` wire structs (`96/96/96/80/128/96/192 B`) over triple-buffered seqlock shared memory (`fsim.tact.v1.<world>`) and lazy `<recordPath>.tact` (`FSTACT1`) replay sidecars, publishing strictly native SDK Radar TWS/STT + `B-37` RCS envelopes, EA `AN/ALQ-99` jamming cones & live $10\log_{10}(1+J_0/N_0)$ burn-through pockets, ESM/RWR DF rays & 3-D FIM CRLB ellipsoids, Link 16/DMS + C2 consent + Mode 5 IFF + PNT GNSS drift rings, 5-D `launchZoneV2` DLZ/WEZ + McCoy gun LCOS + wind-compensated Mk 82 CCIP, SAR/weather swaths, and 8-engine + rotorcraft propulsion (`PropulsionExtendedSourceV1`). Preserves `WorldLayout v9`, `VehicleState` (`kMaxEngines = 4`), `fsrec v8`, `DebrisLayoutV1`, `CombatVfxLayoutV1`, `FlightModel` vtable, and all public C++/C99/Python ABIs byte-for-byte frozen.
- **Depth-Tested 3-D Vulkan Volumetric EMSO Overlays & Clean Controls (`src/visualization/vfx/effects/TacticalVolumes.{h,cpp}`, `assets/clouds/shaders/tactical_volume.{vert,frag}`, `src/visualization/ui/{TacticalOverlays.{h,cpp},MonitorGui.cpp,KeyHandler.cpp,ViewerControls.h}`, `src/applications/viewer/main.cpp`)**: True 3-D reverse-Z depth-tested volumetric Vulkan overlays with standard alpha blending (zero daylight white-out) and high visual distinction: Blue vs. Red force-colored holographic radar sectors with concentric range rings, live sweeping beams, and gold-rimmed dual-zone burn-through boundaries vs. dimmed diagonal-static jammed zones; royal-purple EA jamming cones with animated amber-orange RF wavefront rings; tapered gold ESM bearing wedges & 3-D CRLB ellipsoids; color-zoned emerald/amber/crimson 5-D DLZ fan decks + LCOS/CCIP; animated Link 16 energy arcs; SAR/weather footprints; anti-overlap dark glassmorphic micro-pills; and collapsible high-DPI `MonitorGui` (`B-43`) with color-swatched layer checkboxes while preserving the clean original 4 camera modes (`Chase`/`Orbit`/`Overview`/`Free`) and minimal hotkeys (`0.000 ms` OFF).
- **Fleet VFX Parity (`B-57`, `B-59`) & Offline Tile Warning Fix (`src/visualization/vfx/effects/{Exhaust.{h,cpp},Airflow.{h,cpp},GpuParticles.{h,cpp}}`, `src/visualization/scene/{VehicleVisuals.{h,cpp},OfflineTiles.{h,cpp},ElevatedTile.{h,cpp}}`, `tools/models/hangar/hangar/{model3d.py,rotorcraft/model.py}`, `aircraft/{b52h,f22a,mirage2000,uh1h,uh60,c130j}/*.glb.manifest`)**: 8-engine `B-52H` plume/contrail support (`Exhaust::kPerSlot = 8`) + optional `<exhaust_k>` turbine exit temperatures (`F-22A` 1280 K, `Mirage 2000` 1180 K, `B-52H` 950 K); rotorcraft/prop `exhaust` & `rotor` manifests, placed-exhaust heat-haze stacks, and `GpuParticles::addRotorEffects()` hover downwash dust/sea-spray rings + blade-tip/propeller-tip condensation helices; plus `OfflineTiles::hasAnyChild` / `ElevatedTile::pruneOfflineLeaves()` eliminating `vsg::tile::read_subtile(..) could not load any subtiles.` log warnings (`0` warnings across all viewer runs).
- **Verified Dual-Preset Tests & 4K Fullscreen Acceptance (RTX 5070 Ti, `3840×2160`, 1× real time, `WinSta0\Default` via `desktop-gui` MCP)**: Zero `-Werror` warnings on both presets and `glslangValidator` clean; `ucrt64-release` `fsim_render_tests "~[gpu]"` **67/67 PASS (5,346 assertions)** + targeted CTest **8/8 PASS** (`vis_m14_ui`, `mandatory_presentation`, `tactical_overlays`, `sdk_boundary`, `include_view_{scene,ui,render,viewer}`) + `contracts`/`combat_vfx`/`destruction_debris`; `ucrt64-headless` **8/8 PASS** (`contracts`, `simulation_api_link`, `training_link`, `world_adapter_compatibility`, `c_abi`, `combat_vfx`, `tactical_overlays`, `sdk_boundary`); 0 VIS-M14 `architecture_boundary` violations. 4K fullscreen `--stats`: Overlays OFF **`159.9–160.1 fps` (`0.000 ms`)**; Daylight 3-D EMSO ALL **`159.8–161.5 fps` (`0.012 ms` CPU + `0.183–0.188 ms` 3-D GPU, total GPU `5.42–5.48 ms`)**; `B-52H` 8-engine contrails & `UH-60` 12 m AGL hover downwash/blade-tip condensation verified at 4K. See [VIS-M14 3-D EMSO Overlays & Fleet VFX](sdk/vis-m14-emso-overlays-cameras.md).
<!-- VIS-M14 2026-11-27 delivery end -->

<!-- SIM-M11 2026-11-27 delivery begin -->
SIM-M11 (HC-45 Multi-Missile & On-Rail IR Reticle Runtime Acceleration, 2026-11-27, `main` base `15a47490`, closes **HC-45**):
- **RF/P.528/Radar & Seeker Signal Acceleration (`src/simulation/mission_systems/rf/{Antenna,NtiaP528,Path}.cpp`, `radar/Signal.cpp`, `components/implementations/seeker/{EngineeringSeekerV3.{h,cpp},RadioReceiverV1.cpp}`)**: Added exact $O(1)$ constant-height `FlatGround` clearance/delta-Bullington fast path in `Path.cpp`, hoisted `NtiaP528`/`Antenna`/`Signal`/`RadioReceiverV1` inner loops (`computePath` 512 flat ground patches `5.53–5.54 ms`; `RadioReceiverV1::expose` 512 patches / `114,030` cells `2.20–2.26 ms`; P.528 `3.90–3.91 µs/path` within `0.016 dB`).
- **Bit-Exact `ThermalImageReceiverV1`, Dual-Band & `ThermalReticleReceiverV1` Acceleration (`ThermalImageReceiverV1.{h,cpp}`, `ThermalDualBandReceiverV1.h`, `ThermalReticleReceiverV1.{h,cpp}`, `MovingRadiatorInverseV2.cpp`)**: Preserved **0-ULP bit-exact** `FrozenThermalImageReceiverV1` oracle across all 4 IEEE-754 rounding modes (`FE_TONEAREST`/MXCSR & 1-ULP patch/signed-zero guards) and `sizeof(ThermalImageReceiverV1)` unchanged; added `exposeFastBackgroundV1`, runtime-dispatched AVX2 4-pixel-wide 16+16 bitonic-split median, join-before-return `DualBandParallelGuardV1`, shared immutable `PrecomputedV1`, `< 4e-12` cubic Hermite `gaussianIntervalFastV1`, runtime AVX2+FMA reticle inner kernels (`reticleDot4`, `reticleFmadd*`), zero-allocation `evaluateProjectedNullV1` + generation-stamped `thread_local` `nullTable[4096]`, hoisted `FastDeltaScratch`, and Windows DLL Loader-Lock-safe `DirectReticleLauncherV1`.
- **Parallel `VehiclePool`, `JsbsimModel` & `World` Engagements (`src/simulation/flight/{VehiclePool.{h,cpp},JsbsimModel.{h,cpp},JsbsimLog.cpp}`, `src/simulation/runtime/world/{World.{h,cpp},WorldEngagements.cpp,WorldWeaponLinks.cpp}`)**: Dynamic work-stealing `VehiclePool` (`reverseOrder = true`), cached `generatedIntegrationSubsteps`, non-virtual 5-field `JsbsimModel::readNavigationStateV2` for weapon substeps, airborne gear-loop skip, `thread_local` JSBSim log bridge, parallel multi-missile `JsbsimModel::load()` preload in `flyReleases()`, parallel `prepareEngagements()` / `sampleOnRailSeekers()` with deterministic serial merge, $O(1)$ `FlatGround` `opticalClear()`, broad-phase bounding-sphere reject in `finishEngagements()`, and 2-way range-band clutter split preserving exact `(band, az)` order. Preserves all public C++/C99/Python ABIs, `SeekerSceneClockV1` vtable, `WorldLayout v9`, `VehicleState`, `fsrec v8`, and `Agent` `truth == 0`.
- **Verified Dual-Preset Speedups, Determinism & Regression (`tests/simulation/test_sim_m11_weapon_perf.cpp`, CTest `sim_m11_weapon_perf`)**: Zero `-Werror` warnings on both presets; **`w1 == w8` bit-identical determinism** on both 4v4 suites:
  - `F-16C + 2× on-rail AIM-9M Ready` (`2.0 s`, 4w): **`12.14×` (R) / `12.03×` (H) RTF** (`0.165–0.166 s`, `maxStep 8.8–9.0 ms`, `slow=0`; up from `19.72 s` / `0.101×`, **~120× faster**).
  - `4v4 + 2× AIM-120C + on-rail AIM-9X/R-73` (`10.0 s`, 8w): **`6.79×` (R) / `6.73×` (H) RTF** (`1.47–1.49 s`; up from `0.29×–0.47×`, **14×–23× faster**, >3.3× above `>= 2.0×` gate); `2.0 s` determinism `w1 2.23× / w8 5.26×` (R) and `w1 2.21× / w8 5.25×` (H).
  - `4v4 + 4 live missiles (2× AIM-120C + 2× AIM-9X) + 6 on-rail IR` (`2.0 s` incl. 4 cold JSBSim loads): `w1 1.19×` / **`w8 2.11×` (R) / `2.15×` (H) RTF** (`w1 == w8` bit-identical).
  - `SIM-M09 4v4 + AIM-120C + chaff` (`10.0 s`, 4w): **`9.32×` (R) / `8.29×` (H) RTF** (up from `1.01×`, **8.2×–9.2× faster**; full `sim_m09_encounters` CTest `192 s -> 33.13 s` R / `33.23 s` H).
  - Dual-preset passes: `sim_m11_weapon_perf` (2/2, 154 assertions, `22.92 s` R / `22.96 s` H), `thermal_reticle_receiver` (56/56, 325,635 assertions, `118.32 s` H vs. `263.97 s` before), `weapon_thermal_image` (24/24, 8,334 assertions), `weapon_radio_receiver` (15/15, 4,459 assertions), `weapon_radio_temporal` (5/5, 142 assertions), `representative_weapon_models` (17/17, 800 assertions), `representative_weapon_native`, `sim_m09_encounters` (3/3, 512 assertions), `fsim_tests "[rf]"` (11/11, 6,516 assertions), `combat_vfx`, `sdk_boundary`, plus representative 5-family `aam_full_chain` (`aim-120c`, `aim-7m`, `aim-9x`, `aim-9m`, `r-73`, 5/5 PASS on R) and 0 new `architecture_boundary` violations. See [SIM-M11 Weapon & Sensor Acceleration](sdk/sim-m11-weapon-sensor-perf.md).
- **2026-11-27 Post-Delivery Follow-Up (`main` base `8ec3b3de`)**: Eliminated 4v4 full-loadout live-combat frame freezes and exposed public `DestructionModeV1`:
  - **Damage/Liquid BVH & Parallel Deterministic Assessment (`Damage.cpp`, `FluidTransitV1.h`, `WorldLiquidMaterials.cpp`, `WorldDamage.cpp`)**: Cached flat BVH + precomputed 5-plane triangles for 5.3 MB closed skin meshes, stack-allocated plane/time buffers, `predictedLiquid` reuse, chord-sorted deferred pruning for 48-step `advanceLiquid` bisections, and 8-worker parallel particle evaluation with strict `0..N-1` serial deterministic reduction (direct-hit detonation freeze **`5,310 ms -> 88.3 ms`**; `liquid_native_binding` `79.68 s -> 32.28 s`; `destruction_debris` `13.88 s -> 5.17 s`).
  - **Async Missile `StandbyPreloader`, 64-Shard `TerrainTiles` LRU & Reticle/RF Follow-Up (`World.{h,cpp}`, `TerrainTiles.{h,cpp}`, `Path.cpp`, `ThermalReticleReceiverV1.{h,cpp}`, `MovingRadiatorInverseV2.cpp`, `MovingConicMomentsV4.{h,cpp}`, `SourceWaveSumV5.h`, `WorldEngagements.cpp`)**: Background `JsbsimModel` pre-warming drops per-missile launch freeze **`350–453 ms -> < 1 ms`**; 64-shard `2,048`-tile LRU + stack `computePath` buffers accelerate 8-fighter `terrain_z12` radar sweeps **`7.46 -> 1.17 ms/step` (6.4×)** and 8× `AIM-120C` flight **`0.95× -> 1.24×` RTF** (`thermal_reticle_receiver` further cut `118.32 s -> 75.86 s`, **3.48×** vs. pre-SIM-M11; 4v4 headless RTF `0.87× -> 1.18×`, live 4K fullscreen `0.96×–1.03×`).
  - **Public `DestructionModeV1` API & Destruction/VFX Polish (`include/fsim/{World.h,fsim_c.h}`, `src/simulation/api/World.cpp`, `src/adapters/sdk/{c,python}/`, `python/fsim/`, `docs/sdk/boundary.{toml,md}`, `Destruction.cpp`, `Airflow.cpp`, `contrail.frag`, `FlowVolumes.cpp`)**: Added additive C++/C99/Python `DestructionModeV1` (`LegacyCompatible` default / `LightweightDebris`, `FSIM_NOT_ALLOWED` on `Agent`), lowered steep land-crash disintegration threshold (`>= 45° && >= 32 m/s` normal or `>= 55 m/s` normal), fixed 30 Hz Flow export phase-lock, and gated airborne `Airflow` fire/mist trails with smooth `3.2σ` radial falloff.
  - **Verified Dual-Preset (0 `-Werror` warnings)**: `ucrt64-release` CTest **16/16 PASS** (`273.14 s`) + `fsim_render_tests "~[gpu]"` (**63/63, 5,296** assertions) + `fsim_tests "[rf]"` (**11/11, 6,516**) + `fsim_tests "[terrain]"` (**8/8, 675**) + Python `test_world_binding_compatibility.py` (**6/6**); `ucrt64-headless` CTest **14/14 PASS** (`197.24 s`) + `[rf]` + `[terrain]` + Python compatibility (**6/6**); `liquid_population_native.*` **38/38** fixed-wing/UAV PASS (`uh1h`/`uh60` pre-existing SIM-M03 rotorcraft tolerance items).
<!-- SIM-M11 2026-11-27 delivery end -->

<!-- VIS-M13 2026-11-26 delivery begin -->
VIS-M13 (Unified Compute GPU Particle Engine & Combat VFX, 2026-11-26, `main` base `21ef76f0`):
- **Additive Combat VFX Wire, Wait-Free IPC & `.vfx` Sidecar (`src/contracts/world_stream/CombatVfxLayoutV1.h`, `src/foundation/transport/CombatVfxSegmentV1.{h,cpp}`, `WorldPublisher.{h,cpp}`, `WorldMirror.{h,cpp}`, `World.{h,cpp}`, `WorldEngagements.cpp`, `WorldDamage.cpp`)**: Frozen `80 B` align-8 `ProjectileWireV1`, `DecoyWireV1`, and `CombatVfxEventWireV1` records inside triple-buffered seqlock shared memory (`fsim.vfx.v1.<world>`) and lazy `<recordPath>.vfx` (`FSVFX1`) replay sidecars with matching-ID linear interpolation and deduplicated event-window seek. Native `World` emits monotonic gun projectile IDs + 1:3 tracer flags (`kProjectileFlagTracer`), `MuzzleFlash`, `BulletAirframeHit`, `BulletSurfaceImpact` (`Water`/`Soil`/`Rock`), `CountermeasureEject`, `DetonationShockwave`, live IR flare intensities (`6000 * exp(-age/2) W/sr`), and chaff bloom clouds while preserving `WorldLayout v9`, `VehicleState`, `fsrec v8`, `DebrisLayoutV1`, and all public C++/C99/Python ABIs unchanged.
- **Unified Vulkan Compute GPU Particle & Exact-Pose Combat Ribbon Engine (`src/visualization/vfx/effects/GpuParticles.{h,cpp}`, `assets/clouds/shaders/combat_{particle_spawn.comp,particle_sim.comp,particle.{vert,frag},ribbon.{vert,frag}}`, `src/applications/viewer/main.cpp`)**: Floating-origin (`25 km` rebase) 65,536-particle device-local SSBO ring buffer with `combat_particle_spawn.comp` O(1) ingestion, 256-workgroup parallel physics + 6-plane reverse-Z frustum culling + dual-bucket indirect draw compaction (`aliveAlpha` + `aliveAdditive`), `sceneDepthTex` soft occlusion, and `flowFrontTex` 360° volumetric interleaving. Renders golden-amber gun tracer dashes, directional muzzle flash cones, molten-amber airframe ricochet sparks & HEI puffs, ground/water bullet ejecta, blazing IR flare cores with 6-point optical diffraction spikes + seamless sub-stepped helical white MgO smoke trails, shimmering metallic chaff clouds, translucent Wilson-condensation Mach detonation shockwave spheres, and burning debris ember showers, with `GpuTimer` telemetry (`combat compute`, `combat vfx`).
- **Verified Dual-Preset Tests & Native 4K Fullscreen Telemetry (RTX 5070 Ti, `3840×2160`, `--sun-utc 19` daylight, 1× real time via `desktop-gui` MCP)**: Zero `-Werror` warnings on both presets; `combat_vfx` passes **4/4 cases, 264/264 assertions** on both `ucrt64-headless` (`1.48 s`) and `ucrt64-release` (`1.49 s`); `fsim_render_tests ~[gpu]` passes **63/63 cases, 5,296/5,296 assertions**; `sdk_boundary` (`2.41 s` H / `4.81 s` R), `mandatory_presentation` (`0.02 s`), `destruction_debris` (`14.00 s`), `sim_m10_guns_rcs_ballistics` (`12.49 s`), `esm_ea_comint` (`28.49 s`), `include_view_ipc` (`0.95 s`), and `include_view_render` (`2.10 s`) pass; 0 new `architecture_boundary` violations. 4K fullscreen `--stats`: `gun_tail_chase` **`120.2–133.9 fps`** (`combat compute + combat vfx` **`0.129–0.170 ms`** avg), `cm_missile_kill` **`136.8–160.3 fps`** (`combat compute + combat vfx` **`0.020–0.059 ms`** avg), under half the `< 0.35 ms` GPU budget. Follow-up interactive 4K review polish (`main.cpp` `overGroup` `vapour.node()` ordering before Flow/particles, `WorldDamage.cpp` grade-accurate gun streaming fire vs. warhead breach spills, `DebrisField.{h,cpp}` grade/source-scaled shards, `WorldEngagements.cpp` aft-ventral alternating flare/chaff ports, `World.cpp` exact struck panel/component `BulletAirframeHit` centroid, and live 6-DOF `AIM-120C` + signal-level TWS radar UI showcase in `test_combat_vfx.cpp`) re-verified zero-warning across both presets (`ucrt64-headless` 6/6, `ucrt64-release` 7/7 + `fsim_render_tests ~[gpu]` 63/63 / 5,296 assertions). See [VIS-M13 GPU Particles & Combat VFX](sdk/vis-m13-gpu-particles-combat-vfx.md).
<!-- VIS-M13 2026-11-26 delivery end -->

<!-- VIS-M11b 2026-11-26 delivery begin -->
VIS-M11b (Multi-Grade Progressive Combat Damage & Dynamic Thermal Escalation, 2026-11-26, `main` base `4eeda5ea`, extends `VIS-M11 v2`):
- **Physical 5-Grade Combat Damage Spectrum (`src/simulation/mission_systems/damage/Destruction.{h,cpp}`, `State.{h,cpp}`, `World.{h,cpp}`, `WorldDamage.cpp`, `DebrisField.{h,cpp}`)**: Added `DamageGrade` (`Intact`, `LightPerforation`, `FireAndStall`, `StructuralBreakup`, `CatastrophicKill`, `SurfaceImpact`) and `HitAspect` driven strictly by real fragment hit location, 3-D aspect, count/energy, per-tank local blast attenuation (separating wet outboard wing fuel cells from baffled internal centre fuselage main tanks using true authored tank capacities), and in-flight thermal evolution (`weakenSectionThermal`, delayed centre-bay thermal runaway, and `CatastrophicSpawn::alreadySeparatedMask` deduplication on Grade 3→4 escalation). Added `DebrisField::spawnHitBurst` (localized metallic impact sparks/flakes) and `DebrisField::spawnDamageEmbers` (periodic trailing embers from burning engine/fuel bays) plus physically averaged tumbling wing drag area. Preserves `LegacyCompatible` default mode, `WorldLayout v9`, `DebrisLayoutV1`, and all public ABIs unchanged.
- **Graded 4K Visual Discrimination (`src/visualization/vfx/effects/Airflow.cpp`, `src/visualization/scene/VehicleVisuals.cpp`)**: Enabled crisp streamlined white vaporizing kerosene mist ribbons for Grade 1 un-ignited fuel leaks alongside NVIDIA Flow; scoped `Joint::BreakCap` visibility by parent section so Grade 3 single-wing detachment keeps intact seams clean; added load-time `reparentOutboardWingtipIslands` in `VehicleVisuals.cpp` to move outboard wingtip rail/pod/winglet triangles left in `centre`/`tail` by Hangar's 2-D planform slicer onto `fsim:section:left-wing`/`right-wing` (and drop bogus rail cut-caps) without altering on-disk `.glb` assets, eliminating floating wingtip rails on broken airframes while keeping rails intact on severed `.glb` wings.
- **Verified Dual-Preset Tests & Native 4K Fullscreen Captures (RTX 5070 Ti, `3840×2160`, `--sun-utc 19` daylight, 1× real time via `desktop-gui` MCP)**: Zero `-Werror` warnings on both presets; `destruction_debris` passes **7/7 cases, 456/456 assertions** on both `ucrt64-headless` (`13.86 s`) and `ucrt64-release` (`13.88 s`); `sdk_boundary` (`2.46 s` H / `2.89 s` R), `liquid_native_binding` (`79.55 s` H / `79.68 s` R), `mandatory_presentation` (`0.02 s`), `include_view_render` (`2.10 s`), and `fsim_render_tests` (**63/63 cases, 5,296/5,296 assertions**) pass 100%; 0 new `architecture_boundary` violations; all 3 new combat grade replays (`grade1_light_leak`, `grade2_fire_stall`, `grade3_wing_breakup`) plus `midair_kill` verified at 4K fullscreen (`grade3_wing_breakup` `--stats 6`: **`158.5–160.8 fps`**, `p50 6.14–6.37 ms`, total 4K GPU **`4.861–5.140 ms`**). See [VIS-M11 / VIS-M11b Destruction & Debris](sdk/vis-m11-destruction-debris.md).
<!-- VIS-M11b 2026-11-26 delivery end -->

<!-- VIS-M11 2026-11-26 delivery begin -->
VIS-M11 + VIS-M11 v2 (Vehicle Destruction, JoltPhysics 6-DOF Debris, 360° Volumetric Interleaving & Destruction Retirement, 2026-11-26, `main` v1 `c8e6e882` + v2 upgrade, closes **B-54**, **B-55**, **B-58**):
- **Native Multi-Tier Destruction State Machine & Retirement (`src/simulation/mission_systems/damage/Destruction.{h,cpp}`, `Impact.{h,cpp}`, `World.{h,cpp}`, `WorldDamage.cpp`)**: Implemented physical tier progression (`Intact -> Damaged -> StructuralBreakup -> CatastrophicKill -> GroundWreck / WaterImpact`) with MIL-HDBK-2069 / Ball fuel-tank ullage flammability & overpressure ignition (`0.12 <= u <= 0.96`), sympathetic carried-HE store cook-off (direct strike & thermal fire soak), physically derived hydrodynamic-ram spray exit speed (`B-58`), early gear-overload (`>= 6.5 m/s`) / belly-scrape (`>= 0.05 m`) contact arrest via additive `JsbsimModel::TerrainContactLoadSourceV1` (`B-54`), surface-aware `Soil` / `Water` / `Rock` impact physics (`B-55`), and immediate `World::retireDestroyedVehicles()` simulation-instance destruction on `hullRetired == true` in `LightweightDebris` mode (preserving `retiredDestruction_` query metadata and quenching water-entry flashes to `<= 5.5 kg`).
- **Deterministic JoltPhysics 5.3.0 6-DOF `DebrisField` & Zero-Break Additive Wire/IPC Sidecar (`src/simulation/runtime/world/DebrisField.{h,cpp}`, `src/contracts/world_stream/DebrisLayoutV1.h`, `src/foundation/transport/DebrisSegmentV1.{h,cpp}`, `cmake/Dependencies.cmake`)**: Fixed-capacity 512-body deterministic single-threaded JoltPhysics (`Jolt::Jolt`) rigid-body pool over ENU terrain heightfields and hydrodynamic ocean drag arrest (`~25–45 m`), conserving linear momentum and spawning **zero `jsbsim:<piece>` vehicles** in `LightweightDebris` mode, with Coulomb belly-slide clearance (`>= 1.55 m` AGL), live JSBSim tank fuel draw-down, 24-curtain conical seawater spray fountains + sparse lacy seafoam rings, steep-dive crater scorch & dust skirts, triple-buffered seqlock `DebrisSegmentV1` (`fsim.debris.v1.<world>`), and lazy `<recordPath>.debris` replay sidecars while keeping `WorldLayout v9`, `VehicleState`, `fsrec v8`, `LegacyCompatible` default mode, and all public ABIs byte-for-byte frozen.
- **360° Interleaved Destruction Renderer & Debris-Follow Camera (`src/visualization/vfx/effects/DebrisVisuals.{h,cpp}`, `FlowVolumes.{h,cpp}`, `FlowFires.cpp`, `VehicleVisuals.{h,cpp}`, `CameraController.{h,cpp}`, `assets/clouds/shaders/debris*.{vert,frag}`, `flow_march.comp`, `src/applications/viewer/main.cpp`)**: Real airframe `.glb` section fragments (`manifold::manifold`, `Joint::BreakCap` hidden on intact hulls) plus charred metallic shards; 360° 3-D volumetric depth interleaving (`trailNode` back pass -> `flow->compositeNode` -> `frontTrailNode` front pass) via bilinear `RG32F` `(frontDist, alpha)` `flowFrontTex` feathering; neutral-cool charcoal soot & Worley-Perlin edge sculpting in `flow_march.comp`; densely overlapping billowing volumetric charcoal smoke puffs; 1:1 world-meter isotropic seawater spray plumes; and altitude-held smooth debris-follow camera glide easing to a complete stop after major-section dispersion.
- **Verified Tests & Interactive 4K Fullscreen Acceptance (RTX 5070 Ti, `3840×2160`, 1× real time, `--sun-utc 19` daylight via `desktop-gui` MCP)**: Zero `-Werror` warnings on both presets; `destruction_debris` passes **6/6 cases, 400/400 assertions** on both `ucrt64-headless` (`9.23 s`) and `ucrt64-release` (`9.30 s`); `sdk_boundary` passes on both (`2.47 s` H / `2.99 s` R); `liquid_native_binding` (`80.71 s`), `fsim_render_tests` (**62/62 cases, 5,286/5,286 assertions**), and `mandatory_presentation` (`0.04 s`) pass; `fsim_tests "[impact],[mass]"` passes **28/29 cases (5,070/5,071 assertions)** (1 pre-existing unrelated `mig29a` tail break assertion); 0 new `architecture_boundary` violations; all 4 scenarios interactively approved at 4K fullscreen (`midair_kill` **`158.1–160.3 fps`**, `ground_slide` **`159.7–160.2 fps`**, `water_impact` **`159.8–160.2 fps`**, `steep_dive` **`156.4–159.9 fps`** on impact / **`122.7–137.2 fps`** at 3,766-leaf full-viewport close-up). See [VIS-M11 Vehicle Destruction & Lightweight Debris](sdk/vis-m11-destruction-debris.md).
<!-- VIS-M11 2026-11-26 delivery end -->

<!-- VIS-M12 2026-11-26 delivery begin -->
VIS-M12 + VIS-M12b (Volumetric Fire/Explosion, Contrails, Clouds, Ocean & WingVapour GPU/CPU Optimization, 2026-11-26, `main` Pass 1 `d40f1b6b` from `7b5b280` + Pass 2 `VIS-M12b`):
- **Pass 1 (`VIS-M12`, `d40f1b6b`)**: Implemented the 3-stage volumetric Flow pipeline (`assets/clouds/shaders/flow_light.comp` 80³ `RG16F` precomputed sun/sky transmittance grid, `flow_march.comp` half-resolution single-pass front-to-back compute raymarch with cross-page early termination `through < 0.003` and conservative reverse-Z depth clamping via `Viewer::sceneDepth()` / `CopySceneDepth` in `Viewer::setScene`'s new `betweenPass`, and `flow_composite.{vert,frag}` 4K depth-aware bilateral upsample in `overPass`), plus startup pipeline warmup (`B-62`), solid `FlowSolver::GroundPlane` collider and SFPE JP-8 `poolFire` (`B-53`), clear-air deallocation trimming (`speedThreshold = 5.0 m/s`, `B-60`), `contrail.frag` projected-width LOD + 5-octave+tail scattering, zero-allocation `Airflow` compaction, O(1) circular ring-buffer `Trails` with `Attachment` selector (`B-52`), and `GpuTimer` `addBackdrop` `vsg::Switch` unwrapping in `main.cpp`.
- **Pass 2 (`VIS-M12b`, deep cross-pipeline optimization)**: Enabled Flow `enableSmallBlocks = NV_FLOW_TRUE` (`16³` blocks, `maxLocations = 8192`, `blockMinLifetime = 2`) with 30 Hz async NanoVDB export/readback decoupled from 60 Hz fluid simulation and flat open-addressed hash / branchless interior `FlowVolumes::pack()`; compacted active `Airflow` contrail samples contiguously (`10` logarithmic young ages, `~4.2×` fewer box instances) with lazy `octavePhase`, zero-noise tight bounds, Crow-noise skipping on young plumes, and chord-adaptive stepping; optimized `ocean.frag` / `ocean.glsl` / `composite.frag` (CPU-hoisted `whitecapCover`, far-field analytical foam & cascade break with preserved loop unrolling, 1/3/5-tap IGN cloud reflections, `groundShade` no-op discard); optimized `clouds.glsl` / `march.comp` / `resolve.comp` / `shadow.comp` / `Clouds.cpp` (coarse secondary optical-depth sampling, `shadow.comp` sub-texel detail removal, hoisted `octavePhase`, 200 km precomputed daytime irradiance, analytic overhead ground bounce, merged 9-tap + clear-sky early-out + 5-tap cross Catmull-Rom resolve, 30 Hz world-locked BSM refresh, and altitude-adaptive 60/15 Hz ocean FFT refresh); and added per-rect sky culling + `edgeSwitch_` gating in `WingVapour`.
- **Verified 4K Fullscreen Results (NVIDIA GeForce RTX 5070 Ti, `3840×2160`, 1× real time, complete scene enabled via `desktop-gui` MCP)**:
  - **1.27 t F-16C `strike.fsrec`**: peak fireball FPS rose `115.1` (baseline) → `156.7–159.9` (`VIS-M12`) → **locked `159.7–160.4 fps`** across all 12 active explosion/plume seconds (`t=10–21 s`), **`0 of 1,925 frames` > 12.5 ms** (`max 8.08–9.47 ms`, `p99 7.91–8.85 ms`, eliminating all `B-61` preemption spikes from active playback); peak total 4K GPU dropped `7.64 ms` → `4.51–4.86 ms` → **`3.21–3.69 ms`** (**>2.1× faster than baseline**; `clouds march 1.20 -> 0.30 ms`, `clouds under 2.05 -> 1.37–1.42 ms`, `vapour march 0.080 -> 0.002–0.018 ms`, Flow solver GPU `5.45 -> 0.65–2.84 ms` avg).
  - **8× F-16C `contrails.fsrec` (10,800 m, `humidity=0.72`)**: steady 4K FPS rose `143.2–144.6` → `144.5–149.1` → **locked `159.7–160.3 fps`** (`0` frames > 12.5 ms, `p99 7.99–8.43 ms`); isolated `contrails` GPU pass dropped `1.180–1.233 ms` → **`0.309–0.343 ms`** (**3.7–4.0× faster**); `vapour + gas` dropped `0.83 -> 0.44 ms` (**-47%**); total 4K GPU dropped `6.13 ms` → **`5.08–5.20 ms`** (with ~14% VSync idle boost downclocking, ~`4.4 ms` at full boost clock).
  - **Calibration, Visual Parity (`B-63`) & Automated Verification**: `flightsim-flow-calibrate check` passes **`12/12`** (`0` outside tolerance; `1000 kg` spill `2.28 -> 1.98 -> 1.27 ms` GPU/step, **-44% vs. baseline**, diameter `49.85 m` within `0.36%` of `VIS-M12`); `contrails.fsrec` 4K visual parity MAE **`0.96/255`** overall / **`0.20/255`** upper sky+contrails (`median 0.00`, HUD `160 fps / 5.3 ms`); `strike.fsrec` 4K parity `median 1.00/255` (MAE `5.06/255` from `16³` vs. `32³` eddy detail, crisp bilateral silhouettes, HUD `158 fps / 3.8 ms`); zero `-Werror` warnings (`ucrt64-release`); targeted CTest passes **`16/16`** (`WingVapour` bounds + flight, 4 `contrail` tests, `vision`, `vision_c_abi`, `python_sdk test_vision`, `include_view_flow`, `include_view_vision_core`, `sdk_boundary`, `simulation_interface_boundary`, etc.). Upstream `NvFlowDeviceInterface` device-ownership limitation remains documented under `B-61`. See [VIS-M12 Volumetric VFX Performance](sdk/vis-m12-volumetric-vfx-perf.md).
<!-- VIS-M12 2026-11-26 delivery end -->

<!-- SIM-M10 2026-11-26 delivery begin -->
SIM-M10 (Aircraft Guns, B-33 Ammunition Mass Conservation, Ballistic Air-to-Air Damage, B-37 Loaded-Store RCS & B-50 Mk 82 Ballistic Validation, 2026-11-26, `main` base `93a34a2`):
Implemented native aircraft gun models (`src/simulation/mission_systems/gun/Gun.{h,cpp}`) across all **11/11** maintained `Family::Gun` cards (`m61a1`, `m61a2`, `gau-22a`, `gau-8a`, `bk-27`, `defa-554`, `giat-30m791`, `gsh-23`, `gsh-30-1`, `gsh-30-2`, `m60d`), aligned with McCoy/NATO STANAG 4355 exterior ballistics, Knott/Ruck physical-optics RCS, and Ball/Project THOR terminal vulnerability ([open-source-alignment.md](research/sim-m10/open-source-alignment.md)). Enabled `CapabilityType::Strike` (`Supported`) and `TaskKind::Fire` through C++, C99 ABI, and Python (`Vehicle.fire_gun` / `Agent.fire_gun`, `_native_mission.c` `rounds`, `AGENT_VEHICLE_CALLS`, `boundary.toml`/`boundary.md`). Closed **B-33** by binding the JSBSim `"gun ammunition"` point mass in `StoreFlightBinding` to `Host::gunShedKg()` / `massRevision()` (verified exact `15.50 kg` / 100 rounds and `77.50 kg` / 500 rounds on `F-16C` `M61A1`). Implemented deterministic 3-D WGS-84 ballistic gun projectile flight (`World::stepGunProjectiles`) with swept `Airframe` penetration (`ms::damage::assessProjectileSegment` + Project THOR + HEI blast) driving native `VehicleDamage` (`reason == "gun"`, bit-identical seeded repeatability). Wired **B-37** runtime loaded-store RCS (`src/simulation/mission_systems/rcs/StoreRcs.{h,cpp}` + precomputed `mk82/rcs.bin` + thread-safe `rcsTablesMutex_`) into `World::radarCrossSection` while keeping closed internal stealth bays at zero delta (`F-35A` clean == internal bit-identically; `F-16C` `mk82 x4`/`external tanks` and `EA-18G` `ALQ-99` pods strictly higher). Added **B-50** live 6-DOF JSBSim `mk82` ballistic cross-check against an independent standard-atmosphere RK4 ODE (`0.42%` TOF, `0.61%` range, `0.66%` impact speed, `+42.06 m` drift in `20 m/s` crosswind; empirical published range-table calibration remains open). Verified with zero compiler warnings (`-Werror`) on both `ucrt64-headless` and `ucrt64-release`: `sim_m10_guns_rcs_ballistics` (5/5 cases, 244/244 assertions, `12.52 s` H / `12.30 s` R), `oms_adapter` (`6.17 s` / `5.99 s`), `ms11_families` (`7.63 s` / `7.60 s`), `optical_ir` (`5.92 s` / `5.75 s`), `esm_ea_comint` (`28.67 s` / `28.05 s`), `launch_zone` (`29.07 s` / `28.31 s`), `ma_equipment` (`3.19 s` / `3.20 s`), `ma_equipment_c` (`1.94 s` / `1.99 s`), `c_abi` (`30.03 s` / `29.35 s`), `sdk_boundary` (2,055 entry points, 0 errors on both `2.42 s` / `2.90 s`), `fsim_tests "[ms]"` (95/95 cases, 2,131,065 assertions after updating 3 legacy gun-unimplemented assertions), and Python `test_ma_equipment.py` (9/9 on both `10.32 s` / `10.25 s`). See [SIM-M10 Guns, RCS & Ballistics](sdk/sim-m10-guns-rcs-ballistics.md).
<!-- SIM-M10 2026-11-26 delivery end -->

<!-- SIM-M09 2026-11-26 delivery begin -->
SIM-M09 (MS-7f & original Mission Systems M1: Multi-Seeker DLZ Cross-Check, Autonomous 1v1 Agent+C2 Loop & Measured 4v4 Real-Time Benchmark, 2026-11-26, `main` base `e4aaad9`):
Delivered the integrated encounter validation & performance suite (`tests/integration/test_sim_m09_encounters.cpp`, CTest `sim_m09_encounters`) and public Python SDK autonomous 1v1 example (`examples/simulation/python/autonomous_1v1_encounter.py`), aligned with Zarchan guidance kinematics, Ball survivability kill-semantics separation, and A-GRA RBAC consent discipline ([open-source-alignment.md](research/sim-m09/open-source-alignment.md)). Verified with zero compiler warnings (`-Werror`) on both `ucrt64-headless` and `ucrt64-release`:
- **Multi-seeker DLZ cross-check (`[dlz]`)**: Live radar acquisition + own-track designation on `F/A-18C` (`AIM-120C`, `AIM-7M`, `AIM-9M`) and `Gripen` (`Meteor`) validates flyout-derived `launchZoneV2` provenance (`basis: simulated`, 64-hex SHA-256), ramjet vs. solid-rocket `R_ne` ordering, and BVR vs. WVR `R_max` hierarchy.
- **Autonomous 1v1 Mission Systems M1 loop (`[1v1]` & Python example)**: `F/A-18C` vs. `F-16C` operating strictly behind `fsim::Agent` (`truth == 0`) with C2 AWACS (`ROLE_QB`) modeled RF DMS release consent -> `AIM-120C` launch -> Red RWR warning -> beam/crank defense + 4 chaff bundles -> live 6-DOF proximity-fuze detonation (`1.27x` RTF headless / `1.28x` RTF release in Python; bit-identical seeded repeatability in C++).
- **Measured 4v4 real-time benchmark (`[4v4]`)**: `2× F-35A` (`AN/ASQ-242` Mode 5 IFF) + `2× F-16C` vs. `4× Su-27S` (`N001` radar, `OEPS-27` IRST, `SPO-15` RWR) with Link 16 DMS track sharing (`tracks=20`, `linkTracks=48`, `contacts=21`, `iffMode5=1`): **4v4 all-sensors `46.07x` (H) / `47.39x` (R) RTF**; **4v4 + live 6-DOF `AIM-120C` + chaff `1.015x` (H) / `1.007x` (R) RTF**; bit-identical determinism verified across independent seeded runs. CTest `sim_m09_encounters` passes **3/3 cases, 506/506 assertions** on both presets (`191.72 s` H / `192.71 s` R); `sdk_boundary` passes (2,053 entry points, 0 errors). Fullscreen Vulkan Viewer visual acceptance remains explicitly skipped/pending (`WinSta0\exebox-*`), and serial multi-missile (`0.47x` for 2 concurrent `AIM-120C`) / on-rail IR reticle (`0.29x`) hotspots are honestly recorded as HC-45 carryover. See [SIM-M09 Encounters](sdk/sim-m09-encounters.md).
<!-- SIM-M09 2026-11-26 delivery end -->

<!-- SIM-M08 2026-11-26 delivery begin -->
SIM-M08 (MS-12: External OMS / A-GRA / UCI Protocol Adapter, 2026-11-26, `main` base `257605d`):
Implemented the external OMS / A-GRA / UCI protocol adapter library (`fsim_oms` / `fsim::oms` in `src/adapters/oms/`, promoted from `planned_modules` to `modules` in `tools/architecture/policy.json`), strictly layered above `fsim::sdk` and `fsim::core` with zero reverse dependencies from `libfsim.dll` or simulation/foundation/training targets ([open-source-alignment.md](research/sim-m08/open-source-alignment.md)). Delivered incremental `NDJSON` and 4-byte `LengthPrefixed` framing (`OmsTransport.{h,cpp}`, `IOmsTransport`, `LoopbackOmsTransport`), strict `fsim.oms.v1` JSON schema validation with unsigned decimal 64-bit IDs, finite-or-`null` numeric encoding, closed key sets, explicit `"transport_domain": "external_oms"` and `"authority_scope": "agent_only"` stamps, and complete `"truth"` redaction (`OmsSchema.{h,cpp}`), plus `OmsServiceAdapter` & `OmsClientPeer` (`OmsAdapter.{h,cpp}`) bound strictly to `fsim::Agent` with service registration, periodic `ServiceHeartbeatMT`, peer watchdog health transitions (`OPERATIONAL` -> `DEGRADED` -> `FAULTED` -> `OPERATIONAL`, `OFFLINE` on disconnect), bounded idempotent `command_id` deduplication & conflict rejection, verbatim native refusal propagation, and full command/status/report mapping (`SubsystemStateCommandMT`, `SubsystemBITCommandMT`, `AMTI_CommandMT`, `PayloadTaskCommandMT`, `StrikeCommandMT`, `JettisonCommandMT`, `ActivityCancelCommandMT`, `ControlGrantCommandMT`, `CommandResponseMT`, `ServiceStatusMT`, `SubsystemStatusMT`, `CapabilityStatusMT`, `ActivityStatusMT`, `OwnShipMDT`, `AMTI_TrackMT`, `ContactMT`, `PayloadReportMT`, `StoreInventoryMT`). Verified with zero warnings (`-Werror`) on both `ucrt64-headless` and `ucrt64-release`: `oms_adapter` (4/4 cases, 304/304 assertions, `7.06 s` headless / `6.12 s` release), `include_view_oms` (`7.15 s` / `6.96 s`), `sdk_boundary` (2,053 entry points, 0 errors on both `2.37 s` / `2.86 s`), plus `ms11_families`, `optical_ir`, `esm_ea_comint`, `ma_equipment`, `ma_equipment_c`, and `c_abi`. See [SIM-M08 OMS Adapter](sdk/sim-m08-oms-adapter.md).
<!-- SIM-M08 2026-11-26 delivery end -->

<!-- SIM-M07 2026-11-26 delivery begin -->
SIM-M07 (MS-11: Remaining Mission Systems Families — Weather Radar, SAR, SMTI, PNT INS/GNSS, Comm Terminals / Mode 5 IFF, and Ground-Map Radar, 2026-11-26, `main` base `0cea133`):
Implemented physical models across all **18/18** maintained MS-11 payload cards (`WeatherRadar`, `SarRadar`, `SmtiRadar`, `PntReceiver`, `CommTerminal`, `GroundMapRadar`), aligned with public literature and open-source methodology ([open-source-alignment.md](research/sim-m07/open-source-alignment.md)): Marshall-Palmer $Z = 200 R^{1.6}$ / Probert-Jones / ITU-R P.838 X-band weather radar (`an-apn-241`, `an-aps-133`, `kc135r-radar`), Curlander-McDonough spotlight/strip SAR with cross-track squint gating and jamming-degraded NESZ (`asars-2`, `eiss-sar`), Skolnik/Richards SMTI MDV (preserving the no-ground-entities boundary), Groves Schuler-oscillating pure INS (`an-asn-109`, RF-jamming immune) vs. dual-frequency L1/L2 SAASM GPS (`magr-2k`, jamming lock-loss / dead-reckoning / clean re-acquisition), band-aware RF jammer telemetry & ICAO `1030/1090 MHz` Mode 5 IFF link closure across all 9 comm terminals (`mids-jtrs`, `an-asq-242` Mode 5 IFF capable; native DMS/C2 delivery preserved intact), and forward terrain-clearance `GroundMapRadar` (`an-apq-166`, `h6k-radar`, `Status`-only A-GRA contract preserved). Wired `WeatherRadar`, `Sar`, `Smti`, `Pnt`, and `CommTerminal` capabilities (`Supported`), `TaskKind::Search` / `TaskKind::Image` through C++, C99 ABI, and Python (`search_weather`, `image_sar`, `AGENT_VEHICLE_CALLS`, `boundary.toml`). Verified with zero warnings (`-Werror`) on both `ucrt64-headless` and `ucrt64-release`: `ms11_families` (5/5 cases, 141/141 assertions, `7.85 s` headless / `7.69 s` release), `optical_ir` (`5.95 s` / `5.80 s`), `esm_ea_comint` (`29.21 s` / `28.52 s`), `ma_equipment` (`3.37 s` / `3.25 s`), `ma_equipment_c` (`2.06 s` / `1.97 s`), `c_abi` (`31.30 s` / `30.14 s`), `sdk_boundary` (2,053 entry points, 0 errors on both `2.36 s` / `2.90 s`), and Python `test_ma_equipment.py` (8/8 on both `9.42 s` / `9.41 s`). See [SIM-M07 MS-11 Families](sdk/sim-m07-ms11-families.md).
<!-- SIM-M07 2026-11-26 delivery end -->

<!-- SIM-M06 2026-11-26 delivery begin -->
SIM-M06 (MS-10: Passive & Active Optical/IR Sensors — IRST, EOTS/FLIR, Spherical DAS/MLD/MAWS, Solar-Blind UV MWS, and Active Optical Laser Rangefinder/Designator, 2026-11-26, `main` base `73de514`):
Implemented physical passive and active optical/IR sensor models (`src/simulation/mission_systems/optical/OpticalSensor.{h,cpp}`) covering all **19/19** maintained `passive_optical` payload cards (`an-aaq-40`, `eots-86`, `h6k-eots`, `oeps-27`, `oeps-29`, `osf`, `101ks-atoll`, `klen-ps`, `pirate`, `eord-31`, `an-aaq-37`, `j20a-das`, `an-aar-56`, `an-aar-54`, `c17a-mws`, `gripen-maws`, `an-asq-151`, `eiss-eoir`, `syers-2c`), aligned with public radiometric literature and open-source methodology ([open-source-alignment.md](research/sim-m06/open-source-alignment.md)). Target signatures combine aerodynamic kinetic-heating skin contrast ($T_{\text{skin}} = T_{\text{amb}}(1 + 0.85 \cdot 0.2 M^2)$ via exact dimensionless Planck in-band quadrature), aspect-dependent turbine tailpipe and afterburner exhaust plumes from live JSBSim `VehicleState`, burning solid-rocket plumes (`Scene::weaponBurning`, MWIR + solar-blind UV), and live pyrotechnic flare decoys (`Scene::flares()`). Optical propagation models altitude-stratified Beer-Lambert clear-air extinction, Kruse visibility aerosol extinction, cloud-layer opacity, precipitation attenuation, and terrain/Earth-horizon masking. Passive IRST/FLIR/DAS/MAWS contacts strictly report `rangeM = NaN` (no fabricated passive range), while fitted laser rangefinders/designators (`an-aaq-40`, `eots-86`, `h6k-eots`, `oeps-27`, `oeps-29`, `osf`, `101ks-atoll`, `klen-ps`) activate a two-way Lambertian optical link in `TaskKind::Track` to produce measured `rangeM`, `rangeRateMs`, and 3-D geodetic coordinates within laser range and weather limits. Wired `CapabilityType::PassiveOptical` (`Supported`), `TaskKind::Search` / `TaskKind::Track` across C++, C99 ABI, and Python (`search_optical`, `track_optical`, `AGENT_VEHICLE_CALLS`, `boundary.toml`). Verified with zero compiler warnings (`-Werror`) on both `ucrt64-headless` and `ucrt64-release`: `optical_ir` (`5.85 s` headless / `5.89 s` release), `esm_ea_comint` (`28.72 s` / `28.80 s`), `ma_equipment` (`3.35 s` / `3.33 s`), `ma_equipment_c` (`2.01 s` / `2.02 s`), `c_abi` (`30.51 s` / `30.87 s`), `sdk_boundary` (2,049 entry points, 0 errors on both `2.40 s` / `3.03 s`), Python `test_ma_equipment.py` (7/7 on both `7.78 s` / `7.84 s`), installed `equipment_package_consumer` (`110.64 s` release), and full `[ms]` regression (`fsim_tests "[ms]"`, 95/95 cases, 2,131,065 assertions). See [SIM-M06 Optical/IR](sdk/sim-m06-optical-ir.md).
<!-- SIM-M06 2026-11-26 delivery end -->

<!-- SIM-M05 2026-11-26 delivery begin -->
SIM-M05 (MS-9b: Electronic Attack RF noise jamming, enhanced ESM/DF geolocation, COMINT datalink interception, comms jamming, and programmed countermeasure salvos, 2026-11-26, `main` base `88bc459`):
Implemented native RF noise jamming (`src/simulation/mission_systems/ea/Jammer.{h,cpp}`) for `Family::ElectronicAttack` payloads (`an-alq-99`, `compass-call`, `an-alq-135`, `an-alq-165`, `an-alq-172`, `l402-himalayas`, etc.) while keeping optical/IR DIRCM (`an-aaq-24`) explicitly `NotImplemented`; wired `radar::Scene::jammingDensityWHz` into both detection-level and signal-level radar processing ($10\log_{10}(1 + J_0 / N_0)$ degradation with mainlobe/sidelobe pattern gain, spectral overlap, and natural short-range burn-through); added SNR-dependent DF, moving-platform 3-D bearing-only triangulation geolocation, `EmitterMode::Jammer` strobes, and COMINT `EmitterMode::Datalink` interception (carrier metadata only, zero DMS payload leakage) in `esm::Receiver`; added receiver-side DMS jamming (`Dms::Locator::jammed`); and wired programmed `TaskKind::Dispense` countermeasure salvos through native `World::dispense`. Exposed additive C++, C99 ABI (`fsim_vehicle_payload_task`, `fsim_vehicle_payload_report`), and Python (`TaskKind`, `PayloadValue`, `submit_task`, `jam`, `dispense_salvo`, `payload_report`) APIs with strict Agent own-platform scope and `truth == 0` redaction. Verified with zero compiler warnings on both `ucrt64-headless` and `ucrt64-release`: `esm_ea_comint` (6/6 cases, 166/166 assertions, `20.74 s` headless / `20.64 s` release), legacy `fsim_tests "[esm]"` (3/3 cases, 83/83 assertions on both), `ma_equipment` (`3.18 s` / `3.17 s`), `ma_equipment_c` (`1.93 s` / `1.98 s`), `c_abi` (`30.05 s` / `31.42 s`), `sdk_boundary` (2,045 entry points, 0 errors on both `2.37 s` / `2.96 s`), Python `test_engagement.py` + `test_ma_equipment.py` (15/15 on both presets), and installed `equipment_package_consumer` (`106.45 s` headless / `107.76 s` release). All unpublished jammer/ESM/link-margin parameters remain explicitly `basis: assumed`. See [SIM-M05 ESM/EA/COMINT](sdk/sim-m05-esm-ea-comint.md).
<!-- SIM-M05 2026-11-26 delivery end -->

<!-- SIM-M04 2026-11-26 delivery begin -->
SIM-M04 (MS-8: Flyout-derived DLZ/WEZ with uncertainty and published-performance comparison, 2026-11-26, `main` commit `88bc459` after `3c326e4` and `3883b58`):
All **24/24** maintained AAMs now ship deterministic 5-D native 6-DOF JSBSim flyout envelope tables (`aircraft/stores/<model>/<model>.dlz-v1.json`, schema `fsim.ms.dlz.v1`, `basis: simulated`, `equipment_calibrated: false`, 64-hex SHA-256 XML/card/table provenance) generated by `fsim-dlz-generator` (`1,663.0 s` across 16 threads) with immediate 7 g break-turn `R_ne`, measured off-boresight attenuation, propagated 1-sigma uncertainties, and un-tuned published-performance comparison reports ([dlz-published-comparison.md](research/sim-m04/dlz-published-comparison.md), [dlz-published-comparison.json](research/sim-m04/dlz-published-comparison.json)). Additive public C++, C99 ABI, and Python interfaces (`launchZoneV2` / `launchZoneWezV1`, `fsim_world_launch_zone_v2` / `fsim_world_launch_zone_wez_v1`, `launch_zone_v2` / `launch_zone_wez`) preserve all existing ABI/layouts and Agent own-designation boundaries, while `StageDesigns.cmake` stages `.dlz-v1.json` into installed packages. Verified with zero compiler warnings on both `ucrt64-headless` and `ucrt64-release`: `launch_zone` (6 cases / 584 assertions including all 24 tables and native 6-DOF `AIM-120C` intercept detonation, `28.93 s` headless / `28.65 s` release), `engagement_native` (`292.55 s` headless), `ma_equipment` (`3.16 s` / `3.32 s`), `ma_equipment_c` (`1.76 s` / `1.80 s`), `c_abi` (`29.61 s` / `30.62 s`), `sdk_boundary` (2,030 entry points, 0 errors on both `2.40 s` / `3.00 s`), Python `test_engagement.py` + `test_ma_equipment.py` (14/14 on both presets), and installed `equipment_package_consumer` (`106.17 s` headless / `109.90 s` release). See [SIM-M04 DLZ/WEZ](sdk/sim-m04-dlz-wez.md).
<!-- SIM-M04 2026-11-26 delivery end -->

<!-- SIM-M03 2026-11-25 non-visual checkpoint begin -->
SIM-M03 non-visual checkpoint (2026-11-25, `main` commit `3883b58`, base `57a42c67f7dc1e1376f5a006b6f94bd8f23b2fc9`):
`complete-production` passes **88/88** designs (`0 blocked`, `4,992.9 s`, closing `rq4b`, `u2s`, `kc135r`, `uh1h`), `liquid-population.py` passes **35/35** airframes (`9.8 s`), `equipment_package_consumer` passes on both `ucrt64-headless` (`108.5 s`) and `ucrt64-release` (`108.4 s`) with aligned JSBSim LGPL-2.1 notices, `thermal_reticle_receiver` passes **56/56** cases (`325,635` assertions, `263.97 s`), and `payload_components`, `representative_weapon_models`, `dist_components`, and `sensor_native.AIM-9M` pass. Native `aam_full_chain` passes **23/24** in full (`r-60m` passes `47,154/47,155` assertions with `detonated` and `actualDamage=true`, `component_energy_j=0.0` pending after `f16c.liquid-v1.json` regeneration). Fullscreen primary-display visual acceptance (`full-native-and-visual`, `explosives-visual`, actual pixel review) is explicitly **skipped/pending** per user instruction due to the Antigravity Windows isolated-desktop (`WinSta0\exebox-*`) bug; `engineering_acceptance` remains `false`. See [SIM-M03 current status](sdk/sim-m03-full-chain-current.md) for the complete breakdown of verified gates and retained pre-existing full-regression items before transitioning to **SIM-M04 (MS-8 flyout-derived DLZ/WEZ)**.
<!-- SIM-M03 2026-11-25 non-visual checkpoint end -->

<!-- SIM-M03 diagnostic display continuation begin -->
The 2026-11-02 diagnostic display continuation adds an optional live thermal
channel selector while preserving WorldLayout v9, diagnostic V1 and fsrec v8.
Publisher/incarnation/entity/generation/completed-frame checks reject stale,
future and mismatched requests. Removed captures retain their original status
and sample epoch while remaining inspectable. Replay cannot request or invent
an unrecorded channel. The normal SDK and Viewer targets link successfully.

Current focused Release execution passes three CTest entries: diagnostic
transport (7 cases / 107 assertions), channel selection (2 / 50), and GPU-free
UI drawing/lifecycle (7 / 112). Headless independently passes the same two
transport entries; these repeated populations are not additional feature cases.
Original failing regressions are retained. See the
[display contract](sdk/weapon-diagnostics-v1.md#live-thermal-channel-display-selection)
and `build/architecture-reviews/sim-m03-resume-20261102/thermal-band-*.log`.

This focused evidence does not close SIM-M03. Current full regression,
installed-consumer provenance, complete model/component acceptance, complete
fullscreen presentation and reproducible package delivery are not established
by these display tests. The current working tree is uncommitted; no new formal
whole-program acceptance is claimed.
<!-- SIM-M03 diagnostic display continuation end -->

<!-- SIM-M01 continuation begin -->
SIM-M01 is **complete**, with actual equipment accuracy calibration in the
user-approved separate ledger (0/17 admitted). All 17 declared air-radar fits,
35 selected airframe configurations and 60 bundled model contracts
are reconciled. Components, signal modes, error mechanisms, IMM, native radar/link
fusion, public interfaces and normal Viewer integration are delivered.

Current full regression passes **865/865 Headless** and
**939/939 Release**, with the unchanged 28 previously approved
M02 rotor exclusions per preset and no M01 exclusions. Fresh installed C++/C99/
Python consumers, 181 mode/lifecycle stages and 181 exact cross-worker replay stages
pass. Two complete real-time fullscreen source scenes and ten actual 3840x2160 captures
verify multi-source fusion and loss; the installed product separately captures
the complete display lifecycle through retention expiry. Counts overlap.

The native repairs cover the five earlier boundaries plus recycled source-ID
admission/history, measured-epoch link publication and history timestamp rollover. WorldLayout v9, SDK ABI,
permissions and strict actor method lists remain frozen. The Viewer copies SDK
knowledge through a generation/frame-checked V1 sidecar; it never simulates it.

See [full quality acceptance](data/sim-m01-20261102-full-quality.json),
[applicability](data/sim-m01-20261102-applicability.json) and
[completion/reproduction](sdk/sim-m01-completion.md). Hardware measurements,
published/derived/assumed parameters and method agreement remain distinct.
The preceding bounded campaign is historical, not current full-regression proof.
<!-- SIM-M01 continuation end -->

<!-- SIM-M02 final closure begin -->
*Historical 2026-11-01 fixed-wing/store closure (the 4 deferred rotorcraft populations were subsequently closed on 2026-12-03 in `d6b54d75`; see the `v1.0.0` closure block above and [v1.0.0 Release Acceptance](sdk/v1-release-acceptance.md)):* SIM-M02 is **closed for the user-authorized 31 fixed-wing and 53 store functional scope** on 2026-11-01. All 4 rotor functional populations are explicitly deferred at lowest priority, not passed. The common engineering matrix still covers all 88 designs: **88 engineering-complete-uncalibrated, 0 blocked**. Missing equipment measurements are optional calibration limits, not missing components. Required but unavailable components remain required, absent, failed and blocked; the native armed-store implementations do not use an inert-release waiver.

The current clean-source execution covers all 840 selected headless CTest cases, followed by the exact 2 approved repair rechecks (79 nested methods). The first headless run's 2 failures are retained. Independent current Release execution passes **914/914**, with the exact 28 authorized rotor-only cases excluded from both preset inventories. All 16 fleet shards retain all 31 fixed wings. Additional current evidence is 24/24 matched-state AAM observations (3,454 native evaluations), 48/48 powered axial comparisons at both 480/960 Hz, and 84 native plus 84 installed consumers with 2,016 short-flight observations, 106 released bodies and 10/10 component/package fixtures. These distinct populations are not added into a fabricated single test total.

Exhaustive static checks cover 7,067 native XML tables, 3,611,335 coefficient cells, 522,331 axis knots and 16,776 inventory entries. Every table retains method/source/version/basis, finite-value/grid and interpolation/extrapolation checks. The 1,165 applicability/check/status consistency predicates are **not physical tests**. Native short-flight, pressure and axial checks are sampling/method comparisons, not full-envelope equipment validation. CFD tables: 0; newly measured aerodynamic tables: 0.

Current-source all-design generation, mandatory-component recovery, installation, basic use and full-table auditing take **2,845.286 seconds in total**. This exceeds the 20-minute aspiration; no under-20-minute or historical aggregate speedup is claimed. The dominant measured job is C-17A at 1,290.243 seconds, including 926.975 seconds for fresh damage/detached models. Fresh preparation avoids repeating cold generation in each regression fixture, bounded immutable caches preserve exact inputs, and both native integration resolutions reuse one identical-state numerical reference per atmosphere/design. Complete and interrupted regression/attempt times and end-to-end elapsed time are separately recorded, not hidden by batch partitions.

The root normal `run.ps1` entry and the clean-source entry each complete the unchanged 40-second native encounter at 1x, fullscreen 3840x2160. The SDK produces launch, acquisition, contact detonation and damage; rendered captures preserve those outcomes. The scene executable statically links `fsim::core` and was rebuilt from current source; actual JSBSim DLL identity is recorded separately from the root public Python SDK's actual libfsim/JSBSim DLL identities. All 439 generated products match the accepted manifest in source, staged data and the installed package. This is concrete entrypoint and package evidence, without claiming all-design visual or equipment calibration acceptance.

The [final receipt](data/sim-m02-final-closure-20261101.json), [88-design matrix](data/sim-m02-engineering-completeness.csv), and `build/architecture-reviews/sim-m02-final-closure-20261101/delivery.md` identify the exact commands, original failures, independent reviews, current counts, source/product hashes, complete installed SDK, one HEAD-based exact-byte patch and successful patch replay. This dated closure supersedes the historical SIM-M02 nonacceptance entries below; those original failures remain available as history. Rotor fitness remains in its separate authorized deferral ledger.
<!-- SIM-M02 final closure end -->

<!-- SIM-M02 authorized closure boundary begin -->
*Historical 2026-11-01 deferral rule (all 4 rotor populations subsequently closed on 2026-12-03 in `d6b54d75`; the immutable 2026-11-01 ledger file is preserved byte-identical as historical evidence):* The superseding 2026-11-01 user instruction defers **all rotor functional
issues at lowest priority**. This SIM-M02 functional closure covers 31 fixed-wing
and 53 store designs. The 4 rotor designs retain their all-design engineering
component/table records; their flight fitness is deferred, not passed.
The [versioned deferred-scenario ledger](data/sim-m02-deferred-rotor-issues-20261101.json) names 28 rotor-only native
flight cases and 4 rotor-only Python methods. Mixed fixtures retain fixed-wing
conditions, World clock advances, assertions and thresholds through the
explicit tests-only `sim-m02-nonrotor-v1` population scope. All 16 fleet shards
remain and must collectively cover exactly 31 maintained fixed wings. Generic
API/lifecycle/layout/mathematical checks may include rotor types without
claiming rotor flight acceptance. Default test behavior remains all-family.
All 88 source/component/table applicability rules remain unchanged; no required
role becomes not_applicable. Closure execution reconciles the complete CTest
inventory minus the exact deferred native cases, separately accounts for
nested deferred methods/platform skips, and binds current source/binaries.
Use `tools/validation/aerodynamics/sim_m02_closure.py --preset PRESET --output
OUTPUT --powershell POWERSHELL_PATH --production PRODUCTION --git-source-root MAIN_CHECKOUT`
after building the preset and forcing all-design generation. The generation
preflight binds current authored/optional profile inputs, runtime products and
intermediate cache keys, and rejects unequal bin/tests/Python DLL copies.
HEAD-tracked historical output inputs and all explicitly consumed profile files
remain immutable during regression; other new derived reports/caches are
recorded separately from source files.
<!-- SIM-M02 authorized closure boundary end -->

<!-- AAM qbar observation correction begin -->
AAM qbar observation correction, 2026-11-01: the explicitly approved fixture
now reads the first evaluated native force sample at exactly matched Mach,
alpha, beta and actual fin positions, while completing the original public
step. Initial conditions, commands and the `1e-8` bound are preserved; the
observation boundary changed. Corrected native control cases pass 13/13 in
both headless and Release. Related registered headless gates pass 7/7 and
Release native gates pass 7/7; the installed public consumer passes 1/1 after
refreshing an older staged Python SDK DLL using the existing package target.
The first failed install receipt is retained. All 24 AAMs pass the common
six-load pressure comparison in each preset: 3,454 observed native evaluations
per preset, 48 complete observed/unobserved terminal-state comparisons, and no
state difference. The two roster runs took 14.787 and 14.765 seconds. These are
sampling and noninterference checks, not whole-envelope validation. The former
terminal comparison still fails for 23/24 designs per preset and is retained
separately; no force coefficient or flight step was altered to fit it. Normal
`run.ps1` Release headless entry also loaded the current AAM product and
completed finite flight. Independent read-only review found no blocking source
defect; its two provenance/wording findings were closed. Exact commands, current
DLL/product/source hashes, actual counts and raw paths are in the
[AAM receipt](data/aam-qbar-observation-20261101.json).
This closes the scoped qbar observation defect; it does not claim formal
SIM-M02 closure or supersede the retained rotor/full-regression failures.
<!-- AAM qbar observation correction end -->

The [2026-11-01 SIM-M02 delivery receipt](data/sim-m02-functional-delivery-20261101.json)
records the retained source hashes, actual passing and failing gates, replay
review and local archive checksums. Formal SIM-M02 acceptance remains false.

<!-- SIM-M02 functional acceptance correction begin -->
Historical pre-deferral functional correction, 2026-11-01: SIM-M02 is not formally accepted. All 88 designs were regenerated from current geometry/cards; the common engineering matrix has 88 engineering-complete-uncalibrated and 0 blocked designs, separately from functional acceptance. The retained native repairs cover body quadrature, physical rotor inertia, passive tail damping, mechanical hub work, capture damping with unity cruise gain, complete-cascade response/lookahead, waypoint transit, landing-position capture and momentum-aware terminal hover. Original headless control fixtures: 6/6, 498 assertions passed and 0 failed. Current Release original selection: 6/9 cases, 18 failed assertions; pre-observation-correction native AAM: 12/13; installed package consumer: 1 executed. Original scenes, assertions and thresholds are unchanged. RPM-window survival and fall preconditions remain unclosed; the qbar result is superseded by the approved observation correction above; missing exact-model measurements are not the reason. Normal run.ps1 Release entry loaded the current DLLs and exact regenerated UH-1H XML, refused a poisoned exact XML, and flew a real-time orbit-to-hover diagnostic at 3840x2160. This is runtime/entrypoint evidence, not whole-fleet physical or complete visual acceptance. All-table integrity checks cover 7067 XML tables and 3611335 cells; 1165 consistency predicates are not physical tests. Generation/install took 1139.453s; the separately timed all 88 basic-use pass took 812.276s. That basic pass predates final native-only control changes and is not relabeled as a fresh final-DLL run. The earlier full headless attempt was interrupted with 753/867 completed records and 11 failures; no final full headless/Release pass is claimed. Current source/products, matrix, full-table inventory, raw failures, source review and replay patch: `build/architecture-reviews/sim-m02-functional-resolution-20261101/`.
<!-- SIM-M02 functional acceptance correction end -->

SIM-M02 applicability correction, 2026-10-31: the common audit derives
applicability, presence and check outcome from one project-declaration rule.
Unavailable required implementations remain `required / present=false / failed`;
missing declarations or "inert release only" wording cannot waive a role.
Only an explicitly defined configuration without the installed role may be
`not_applicable / check passed`. Both `engineering-complete` and
`engineering-complete-uncalibrated` are accepted completion states; missing
measurement calibration alone is not a block. Native armed unguided contact effects,
explicit terrain-contact initiation and an inertial-waypoint turbofan composition
are now implemented. A fresh all-design clean replay determines the current
matrix and whole-regression outcome; targeted passes are not milestone closure.

AAM repair verification, 2026-10-30: the
complete before/after diagnostic report (`build/architecture-reviews/aam-closure-20261030/index.html`)
records the same 48 frozen cases with reverse flow reduced from eight to zero,
peak absolute alpha 179.9218 to 13.9515 deg and peak absolute load 1178.2669 to
12.8935 g. Fixed wingless Mach/downwash topology and PL-10 finite-actuator/nonlinear
control; all 24 cards now use measured seeker families and PN. Four models have
finite equivalent native TVC, and Meteor has a separate atmosphere-fed throttled
sustainer, all explicitly uncalibrated engineering models. Earlier repair checks:
60 Python tests, 12 native gates (11 plus one targeted fixture retest), 83,436
actual fin angles with no hinge/rate/stop mismatch, and all 24 full-scene
fullscreen 1x live cases with 96 inspected 3840 x 2160 captures and matching
preflight outcomes. There are 37 detonations and 11 still in flight at 40 s;
no miss or native damage meaning was overwritten. All 53 store products were
republished, and independent MK82/A-22 retained-reference gains remain valid.
[Full equipment closure remains incomplete](sdk/weapon-fidelity-validation.md#all24-aam-repairs-and-remaining-gates-2026-10-30):
measured aerodynamic calibration, GPS/fitted weapon links/commanded dual-pulse
mechanisms and equipment envelope acceptance remain separate evidence, not
SIM-M02 entry blockers. The complete generic engineering audit is recorded
below; unavailable required components remain engineering blocks.
This is diagnostic feature evidence, not installed public-endpoint joint
acceptance.

Viewer / all-AAM diagnostics, 2026-10-30: on-screen visualization is mandatory fullscreen at primary display resolution and real time 1x, with Earth, terrain, clouds, sunlight/shadows and all native effects. Removed speed/effect/hide switches, panel close/collapse controls and raw-detection hiding. Missing maps, cloud/atmosphere textures or cloud/sea shader pipelines fail initialization explicitly. All 24 AAMs were rerun with the final program: complete live 40-second worlds, 96 captures at 3840 x 2160 and unchanged native outcomes. All 40,104 actual fin angles match the rendered hinges. The [single fidelity guide](sdk/weapon-fidelity-validation.md#all24-aam-campaign-2026-10-30) records each model and the remaining physical departures; this presentation repair does not close those defects or establish equipment calibration. Renderer regression: 77/77. Original windowed/accelerated captures remain invalidated.

SIM-M02 current replay uses the same forced geometry/card -> VLM -> generated
JSBSim -> native/installed workflow for 31 fixed-wing aircraft, four rotorcraft
and 53 stores, including all 24 AAMs. The [component matrix](data/sim-m02-engineering-completeness.csv)
and generated current verification block below are authoritative for the latest
completed epoch. Raw receipts and delivery are under
`build/architecture-reviews/sim-m02-closure-20261031/`. The superseded 86/2
matrix describes missing native armed-store execution before the generic
composition repair; it is not the current-source result. Required roles have
not been relabeled not_applicable. Whole-program acceptance additionally
requires current unfiltered headless/Release regressions and independent review.

The previous 12-batch report is superseded for acceptance: its aggregate wall
was **2,151.704 seconds (35.86 minutes)**, comprising 1,312.165 seconds generation
and 839.539 seconds serial installation/validation. Its 18,480 native conditions
were sampling, not full-envelope validation. The 1,733 applicability/check/status
predicates were consistency checks, not independent physical tests. Its selected
12 AAM, 19 compatibility and 48 method gates did not establish full regression.

<!-- SIM-M02 historical generated verification begin -->
Current production delivery: 88 engineering-complete-uncalibrated, 0 engineering-complete and 0 blocked designs. All 31 fixed wings, four rotorcraft and 53 stores (including all 24 AAMs) use the same source-driven method and component rules. Aggregate production generation/install: 1045.836 seconds; current basic usability: 813.329 seconds. Current basic execution covers 88 native and 88 installed consumers, 2112 short-flight observations and 10 core/package fixtures (0 failed, 0 skipped). Production integrity inventories 16776 logical/serialized table entries and 3611335 XML coefficient cells. These are separately counted from document consistency predicates. This dated basic-use result does not establish formal SIM-M02 acceptance; no full regression or full-envelope dynamic coverage is claimed. Exact-model measurement calibration remains optional. Evidence: `build/architecture-reviews/sim-m02-delivery-20261031/`.
<!-- SIM-M02 historical generated verification end -->

Acceptance is
the [generic engineering-completeness gate](hangar-system.md#sim-m02-aerodynamic-engineering-completeness-gate),
not exact-model data availability. The
[88-row measured-calibration ledger](data/hangar-vlm-errors-status.csv) still
records 3 calibrated, 53 blocked and 32 historical labels; those are optional
calibration states and do not block SIM-M02. Whole-program regression is separate
from structural and table completeness. VLM is the baseline;
bounded CFD and labeled engineering estimates are admissible. A design is
blocked only for a missing required dimension/component/table, or an explicit operational generation/validation timeout. The latest acceptance reports the entire campaign against a 20-minute performance target; exceeding it is disclosed and does not silently waive any component check.

The 53 stores retain their measured-calibration labels in the
[measurement and source report](data/hangar-vlm-errors.html) and source catalog;
they are not a separate SIM-M02 gate. A source audit or SDK load does not
establish an equipment error percentage. The table below is optional measured-
calibration evidence, not a per-model SIM-M02 acceptance list.

| Model and matched quantity | Baseline holdout NRMSE | Retained NRMSE | Outcome |
|---|---:|---:|---|
| MK82 clean configuration 1, zero-incidence CD | 7.4365% | 7.2435% | Candidate 2 retained: 2.5960% relative reduction; original Salisbury training and six Melbourne holdouts unchanged; below the 10% KPI |
| A-22 maximum-height bare-container CD | 24.5713% | 18.3121% | Retained: 25.4735% relative reduction; ASD-TR-61-326 Fig.27, 1/6 model fitted and 1/8 plus 1/4 models held out; scaled-model CD only, not full-scale or parachute validation |
| IRIS+ unpowered bare-frame drag area | 22.1635% | 21.2105% | Base-drag shape and constant area fitted on original C58a training; C59a held out |
| IRIS+ CL / Cm | 74.7318% / 148.7179% | unchanged | No lift or pitch-moment improvement |
| F15C zero-lift CD | 17.1655% | unchanged | No fidelity gain; configuration and XML restored byte for byte |
| F16C zero-lift CD | 12.1191% | unchanged | No fidelity gain; configuration and XML restored byte for byte |

The common fitter now solves bound-constrained steps instead of clipping an
unconstrained answer. Physically justified store candidates with at least a 2%
relative NRMSE decrease on original holdouts are retained; the 10% fidelity KPI
is a separate decision. An unchanged fit retains its existing
configuration and source-bound profiles. Inherited performance parameters,
including fighter throttle ratios, remain individually unverified even where
other parameters have a source-based fit.

The earlier AAM publication retained a
[geometry/card/cache/table binding manifest](data/hangar-aam-bindings.json)
for its own generation epoch. The current repaired products and fresh installed
hashes are the complete campaign receipts linked above; that earlier manifest
is not a substitute for them. The fleet is evaluated by the generic engineering-completeness
gate. Public datasets and the generic AGARD-B comparison are validation
evidence, not per-model entry requirements. VLM/DATCOM/CFD outputs remain
simulated engineering estimates; exact-model calibration is a separate optional
label and does not block SIM-M02. Bounded CFD attempts are allowed; historical
solver failures are not acceptance conditions. The
[current rule](hangar-system.md#sim-m02-aerodynamic-engineering-completeness-gate)
supersedes the dated solver-based plans below.

UH1H retains zero fuel-order breaches; UH60 retains pass. This is model
consistency evidence, not a real fuel-flow accuracy measurement. Rotorcraft
remain last in priority, after every store and fixed-wing aircraft. Current
commands and receipts live under `build/hangar-calibration/closure/`; the
[single Hangar guide](hangar-system.md) documents normal reproduction,
assumptions and limits. No new clean-directory or visual Viewer acceptance is
claimed for these changes.

SIM-M03 persistent research and physical implementation entry:
[research, source materials and native products](research/sim-m03/README.md).
The active continuation implements actual focal-plane IR/IIR receivers, native
RF aperture/CFAR processing, body-IMU strapdown navigation, variant actuation and
[component runtime explanation](sdk/weapon-diagnostics-v1.md) in the Viewer.
Development observations and original failures remain recorded until the new
normal-entrypoint SDK/Viewer and full program acceptance are complete.

SIM-M03 current mechanism baseline: finite native fin control and actual-fin
C++/C99/Python diagnostics, optional live telemetry and v8 replay are implemented.
The [weapon fidelity guide](sdk/weapon-fidelity-validation.md) consolidates the
selected seeker/guidance mechanisms, control assumptions and remaining equipment
gaps. The [fragment repair record](sdk/fragment-hit-repair.md) retains the native
Hit/functional-damage repair and its dated evidence. The
[actual-fin contract](sdk/weapon-controls.md) governs visual synchronization.
These earlier deliveries are not a fresh all-AAM kill-chain or visual acceptance;
the current fleet campaign must report each model's observed behavior separately.

## Mission Systems allocation (2026-10-17, planning handoff)

The [MS allocation](architecture/modules/simulation/ms-work-allocation.md)
maps the retained model packages to complete feature owners. Codex owns SIM-M02
aerodynamics/propulsion; Claude owns SIM-M01 radar processing/tracking. Earlier
release, motor and mesher receipts retain their dated scope in the
[missile validation record](sdk/missile-flight-validation.md). Current
shared VLM construction and open equipment-data/runtime gates are recorded at the
top of this status page and in the sole [Hangar guide](hangar-system.md);
VSPAERO and component force-generation routes are retired.

The original MS physical-model goals remain distinct from MA-training M0-M8 and from the accepted directory migration. HC-06 native inputs and Claude's generic integration retain their existing ownership and dependency order; existing Agent equipment APIs are consumed rather than reimplemented. IFF remains required before multi-aircraft 2v2/4v4 acceptance. HC-07, HC-45, HC-02, HC-35 and the nonblocking HC-52 follow-up are carried forward; planning does not close them or authorize a full-suite run.

HC-53 follow-up, 2026-10-20: the external-only OpenVSP fixture has an exact required reference-check route. Selector/reference checks pass 2/2 on each configured Headless/Release inventory (105 selector and 150 reference methods each). Missing-guard and mixed shared-CMake controls pass; [HC-53 is closed](architecture/validation/hc-53-test-routing-2026-10-20.md). This changes no solver or simulation model.

Progress reviewed: 2026-10-16, `main` at `d344e2b`. M7 core is accepted; M8 generic is implemented, corrected after its independent review, and awaits independent acceptance (below); prior full-suite results retain their dated scope.
First maintenance pass reviewed: 2026-10-12, `2b83f24` (implementation baseline `32e78a6`).
Second maintenance pass: `f8cfec9`; Architecture A1: `6652584`; Architecture A2: `34e5516`; Architecture A3: `e79f268`;
Architecture A4: `e708b87`; Architecture A5: `2efea05`; Architecture A6: `b57947d`, based on `39be3c1`.
Current development and delivery use `main`, including both maintenance passes and Architecture A1 through A6.
Dated verification records retain their original commits, execution context and acceptance scope.

This is the entry point for what exists now, which delivery it belongs to, and what remains open. The first
maintenance pass consolidated documentation and development guidance, corrected outdated descriptions, and retired
the obsolete tactical prototype and orphan visual/compiler artifacts. The second pass aligns build/run/test presets
and repairs standalone SDK packaging and consumer acceptance. Architecture A1 starts the third pass by enforcing
native module dependencies, separating the Mission Systems C adapter and assigning stateless launch eligibility
to the weapon module. A2 retires private MA consent bookkeeping and separates C/Python native DMS/C2 adapters
while retaining public history and original state-transition timing. A3 separates C control/VI and Python native
control/Mission handlers, retaining shared handles, errors and registration. A4 separates C Scenario/Environment
and Python World/Scenario/Environment handlers while retaining core runtime ownership. A5 separates C/Python
VecEnv/Recording handlers, retaining C++ wrappers and coupled type/buffer callbacks. A6 starts World state-owner
decomposition with private store-to-flight-model bindings, retaining lifecycle and simulation order. Public interfaces, ABI layouts,
physics and aircraft model bytes remain unchanged.

Use the [documentation index](README.md) to find reference material, the [development guide](development.md) for
build and contribution procedures, and the [resource guide](resources.md) before editing generated assets.

## How to read status

- **Implemented** means the current source provides the named behavior. It does not imply that every aircraft,
  configuration, hardware target, or physical performance claim has passed acceptance.
- **Recorded delivery** means a named validation record reports completed checks on its stated build. It is not a
  fresh test run on the reader's checkout.
- **Partial** means an implementation exists but the original stage's scope or acceptance criteria remain open.
- **Planned** means an accepted objective or candidate exists without evidence here that it has been delivered.
- **Historical** identifies dated decisions, plans, measurements, and migration records. Their dates and scope
  remain attached to the original evidence.

API contracts belong in `docs/sdk/`; accepted architectural constraints remain in their ADRs. This page summarizes
their current relationship. A newer implementation or demonstration does not silently close every older roadmap
criterion. Update this page and the affected reference together when a capability changes.

## Capability map

| Area | Current state | Contract and evidence | Limits and remaining work |
| --- | --- | --- | --- |
| Native simulation and SDK | Implemented: caller-driven `World` stepping, vehicles, JSBSim flight, environments, effects, scenarios, recording, C++/C/Python interfaces and vectorized environments. | [SDK index](sdk/README.md), [world](sdk/world.md), [scenarios](sdk/scenarios.md), [VecEnv](sdk/vecenv.md). | Public interfaces are under `include/fsim`; `src/` is internal. Test success is scoped to its configuration and cases. |
| Vehicle Interface and Flight Autonomy | Implemented control contracts, activities, grants, performance/navigation reports, routes, patterns, launch and recovery. Support and applicability vary by aircraft. | [Control API](sdk/control.md), [Vehicle Interface](architecture/modules/simulation/vehicle-interface.md), [Flight Autonomy record](architecture/modules/simulation/flight-autonomy.md), [testbench](../src/applications/testbench/README.md). | Retain the open control and stability findings in the [backlog](backlog.md). An advertised capability or a successful process exit is not blanket full-load flight acceptance. |
| Agent, MA core, range and referee separation | Implemented agent handles, authority checks, measured designations, messaging and process-isolation interfaces; the ADR records AB-1 through AB-6. | [Agent API](sdk/agents.md), [ADR-31](architecture/design/agent-boundary.md), generated [boundary table](sdk/boundary.md). | Truth snapshots remain range/referee interfaces. New exports require classification and boundary checks; original engagement-scoring acceptance remains distinct from API access classification. |
| Mission Systems host and payload data | Implemented discovery, payload state/BIT, capabilities, activities, grants, cards and aircraft fits. | [Mission Systems API](sdk/mission-systems.md), [ADR-30](architecture/modules/simulation/adr-30-mission-systems.md). | A card or installed payload does not prove its whole physical model exists. Per-capability support and per-aircraft fits remain relevant. |
| RF, RCS, radar and tracking | Implemented RF propagation, mesh-derived RCS tables, detection radar, trackers and signal processing. RWS/TWS/STT and ACM presets are present. The roadmap records MS-1 through MS-6 and MS-4b deliveries. | [Mission Systems API](sdk/mission-systems.md), [dated MS progress](architecture/modules/simulation/adr-30-mission-systems.md), `tests/simulation/test_radar_modes.cpp`, `tests/simulation/test_signal.cpp`, `tests/simulation/test_track.cpp`. | Signal-level processing has a different cost from detection-level processing. Loaded-store RCS and other model gaps remain in the backlog. |
| Aircraft and store generation | Implemented Hangar designs, models, JSBSim files, manifests, carriage and the recorded store build. | [Resource ownership](resources.md), [Hangar](hangar-system.md), [shared VLM workflow and receipts](hangar-system.md). | Source inputs, generated designs and runtime products have different editing rules. Reproducible generation does not establish calibrated real-world flight performance. |
| Native missile engagements | Implemented release, native motor/flight state, radar and infrared seeker observations, guidance, countermeasures, fuzes, damage, terminal records and replayable events. Recorded delivery at the implementation baseline. | [Engagement contract](sdk/engagement.md), [delivery validation](sdk/engagement-validation.md), `tests/simulation/test_engagement_native.cpp`. | Guidance, fin response, seekers, decoys and launch-zone parameters are game estimates. This is not completion of the original high-fidelity MS-7c/MS-7d/MS-7f criteria. |
| SIM-M02 propulsion/aero comparison | Historical 2026-11-01 closure covered 31 fixed-wing and 53 store functions under explicit rotor deferral; **2026-12-03 addendum (`d6b54d75`) closed all 4 rotorcraft populations (`28/28` native + `4/4` Python + `4/4` liquid)** while preserving the immutable 2026-11-01 historical deferral ledger. All engineering records remain complete-uncalibrated; no blocked components. | [Historical 2026-11-01 receipt](data/sim-m02-final-closure-20261101.json), [v1.0.0 Release Acceptance](sdk/v1-release-acceptance.md), [missile validation](sdk/missile-flight-validation.md). | Equipment calibration remains optional and is not claimed (`B-36`, `B-50`, `B-66`). |
| SIM-M03 independent correctness | Shared on-rail/released IR envelope, body-axis seeker eligibility, fail-closed guidance inputs, unknown timing, active-interval fuze sweeps, target-only fragment momentum and direct actor strike-status visibility. | [Current evidence and required inputs](sdk/weapon-fidelity-validation.md); baseline `0d4f25a`, 2026-10-20. | Calibrated seeker/fin/autopilot/fuze/lethality, modeled flyout feedback/fused updates and complete variant/fleet acceptance remain open. Await accepted SIM-M02 and sensor/model inputs. |
| SIM-M03 finite controls | Bounded autopilot commands finite individual fins; geometric aerodynamic forces/moments replace ideal guidance reactions in all 24 current AAM models. Actual-fin C++/C99/Python Range diagnostics, native jam state, live transport and v8 Viewer replay are implemented. | [Control and actual-fin contract](sdk/weapon-controls.md), [current delivery evidence](sdk/sim-m03-reference-continuation.md#7-sdk-delivery-continuation-and-regression-repair). | Engineering estimates still require measured control/dynamic inputs and per-variant physical acceptance. The jam diagnostic has unavailable neutral controller decisions; it does not prove fault recovery. The original positive-Hit software gate passed in the [2026-10-21 sourced-fragment continuation](sdk/fragment-hit-repair.md#sourced-finite-fragment-field-and-original-showcase-acceptance). Current fleet departures and equipment-specific gates remain separately recorded in the fidelity guide. |
| Launch zones and countermeasures | Implemented flyout-derived 5-D DLZ/WEZ (`launchZoneV2` / `launchZoneWezV1`, 24/24 AAM `.dlz-v1.json` tables with 1-sigma uncertainties and published-performance comparison, SIM-M04 `88bc459`) and native chaff/flare inventory, releases, motion and expiry. | [SIM-M04 DLZ/WEZ](sdk/sim-m04-dlz-wez.md), [Engagement contract](sdk/engagement.md), `tests/simulation/test_launch_zone.cpp`, `tests/simulation/test_countermeasure_core.cpp`, `tests/simulation/test_weapon_guidance.cpp`. | DLZ/WEZ tables are `basis: simulated`, `equipment_calibrated: false` and remain advisory (never granting release authority). Direct dispenser APIs do not mean every electronic-attack capability is implemented. |
| Warning receivers, ESM, EA and COMINT | Implemented RWR/ESM contacts, SNR-dependent DF and moving-platform passive triangulation for capable ESM/SIGINT suites, COMINT datalink interception, RF noise jamming against radars and DMS links, programmed countermeasure salvos (`SIM-M05`), multi-turret optical/IR DIRCM (`an-aaq-24`, up to 4 turrets), and DRFM deceptive jamming (`fsim_vehicle_ea_deception` / `Vehicle.jam_deception` / `Agent.jam_deception`, `ABI 1.78`, `b4bc16b6` + post-`v1.0.0` hardening). IFF, guns, PNT, IRST/EOTS, and OMS bridge were delivered across `SIM-M06`..`SIM-M10`. | [SIM-M05 ESM/EA/COMINT](sdk/sim-m05-esm-ea-comint.md), [v1.0.0 Release Acceptance](sdk/v1-release-acceptance.md), [Mission Systems API](sdk/mission-systems.md), `src/simulation/mission_systems/esm/`, `src/simulation/mission_systems/ea/`, `tests/simulation/test_esm_ea_comint.cpp`. | Unpublished jammer ERP/band, ESM DF floors, and link jam margins remain `basis: assumed` (`equipment_calibrated: false`). |
| Native viewer, effects and vision | Optional Vulkan/VSG viewer and vision modules exist, with terrain, aircraft/store visuals, aircraft shadows, volumetric clouds, NVIDIA Flow, GPU particles, 3-D EMSO/engineering overlays, Avionics MFDs, Fog-of-War, and Tacview debrief (`VIS-M11`..`VIS-M15`, `v1.0.0`). | [Viewer](sdk/viewer.md), [vision](sdk/vision.md), [dated 2026-10-17 viewer validation](sdk/viewer-validation.md), [v1.0.0 Release Acceptance](sdk/v1-release-acceptance.md), [Hangar effects](hangar-effects.md). | Historical 2026-10-17 viewer baseline failed the 4K gate on three of four scenes; dedicated GPU/CPU optimization (`VIS-M12`..`v1.0.0`) subsequently met 4K fullscreen `160 fps` on RTX 5070 Ti with full scene and shadows enabled (see `HC-45` reconciliation and [v1.0.0 Release Acceptance](sdk/v1-release-acceptance.md)). Upstream NVIDIA Flow host-device ownership stays tracked under `B-61`. |
| Testbench | Flight Autonomy, platform and stability scenarios remain active. The obsolete `tactics.bvr` prototype and its independent Python simulation have been removed. | [Testbench guide](../src/applications/testbench/README.md), `src/applications/testbench/fsim_testbench/registry.py`. | Native engagement acceptance is provided by SDK tests and its delivery record; no replacement testbench combat scenario is introduced here. |

## Milestones

Use the domain-qualified names below in status reports. Existing `M1` identifiers in historical documents are
preserved, but never use an unqualified `M1` to select work.

| Name used here | Original scope | Current disposition |
| --- | --- | --- |
| **Platform M0-M4** | Foundation milestones in the [system architecture record](architecture/design/platform-baseline.md): simulation, terrain, SDK/RL interfaces, viewer, vision and external training. | Simulation, SDK/VecEnv, viewer and camera implementations exist with dated progress records. The original generic `ext/env_server` proposal is not an implemented module. Original throughput goals and target matrices are not asserted complete or freshly verified. |
| **Platform M5** | Public v1 release, packaging, licensing, benchmarks and frozen interfaces. | `v1.0.0` tagged on `main` (`d05de371`, 2026-12-03) with dual-preset `dist` packages, installed C++/C99/Python consumers (`8/8` each), `35/35` Hangar producer-epoch parity, `44/44` GPU RCS binding, and full dual-preset CTest verification recorded in [v1.0.0 Release Acceptance](sdk/v1-release-acceptance.md). Independent OEM calibration (`B-36`, `B-50`, `B-66`) and upper-layer MA/DRL work remain separate open tracks. |
| **Mission Systems MS-1 to MS-6, MS-4b** | Host/data, RF, RCS, radar, trackers, signal processing and engagement radar modes. | Recorded implementations and dated stage evidence exist. Outstanding fixes or model limits remain open individually. |
| **Mission Systems MS-7 / MS-8** | Store/weapon lifecycle, high-fidelity flight models, seekers, guidance, lethality, validation and launch zones. | MS-8 (SIM-M04, `88bc459`) delivered flyout-derived 5-D DLZ/WEZ with uncertainty and published-performance comparison across 24/24 AAMs (`equipment_calibrated: false`). MS-7 (SIM-M03, `3883b58`) closed non-visual native physics gates, while equipment calibration and primary-display fullscreen visual acceptance remain pending. See B-36 and related [backlog](backlog.md) items. |
| **Mission Systems M1** | The autonomous end-to-end loop in [ADR-30](architecture/modules/simulation/adr-30-mission-systems.md), including the original modeling, sensor, scoring and demonstration acceptance. | Keep open as the original acceptance target. The native-engagement delivery supplies a narrower working path; it does not close every M1 dependency or authorize the next stage automatically. |
| **Native engagement delivery** | SDK ownership of game-assumption missile engagements and countermeasures; native integration and client-state consumption. | Recorded local delivery: [contract](sdk/engagement.md), [validation record](sdk/engagement-validation.md), [design](architecture/modules/simulation/native-engagement-design.md). Its browser-client results do not cover the retired testbench prototype or a rebuilt native viewer. |
| **Agent boundary AB-1 to AB-6** | Classification, scoped handles, designations, mission data, messaging/authority, and process isolation. | Recorded completed migration in [ADR-31](architecture/design/agent-boundary.md). Later engagement records do not by themselves prove every original referee/reward-scoring requirement. |
| **First maintenance pass** | README/navigation, current capability and milestone status, development guidance, resource-generation ownership and removal of confirmed obsolete content. | Completed and locally verified below. Retired the tactical prototype, deleted orphan visual/compiler artifacts and corrected descriptions/tests/report wording. No architecture refactor, launcher/packaging repair, model regeneration or additional feature milestone is included. |
| **Second maintenance pass** | Consistent configure/build/run/test/dist presets, first-build entry, independent SDK runtime data and installed-consumer acceptance. | Completed and locally verified below: 535 functional CTest cases, real launch/build/dist commands and independent installed consumers. Native module architecture and simulation models are unchanged. |
| **Architecture A1** | Executable native dependency boundaries, Mission Systems C adapter separation and weapon-owned launch eligibility. | Implemented and locally verified below: 538 functional cases plus three architecture checks; 1,338 DLL export names match the baseline. Internal ownership changes preserve public interfaces and simulation behavior. The broader architecture queue remains open. |
| **Architecture A2** | MA private consent retirement and C/Python native DMS/C2 adapter separation. | Committed as `34e5516` and locally verified below: 547 functional cases plus three architecture checks, unchanged exports and installed-consumer/distribution acceptance. Public history remains queryable; aggregate history reclamation is deferred. |
| **Architecture A3** | C control/VI and Python control/Mission adapter separation. | Committed as `e79f268` and locally verified below against the [A3 design](architecture/migration/history/2026-10-12-architecture-adapters-design.md): 548 functional cases plus three architecture checks, unchanged exports/runtime descriptors and installed-consumer/distribution acceptance. |
| **Architecture A4** | C Scenario/Environment and Python World/Scenario/Environment adapter separation. | Committed as `e708b87` and locally verified below against the [A4 design](architecture/migration/history/2026-10-12-architecture-world-adapters-design.md): 549 functional cases plus three architecture checks, unchanged public exports/native identities and installed-consumer/distribution acceptance. |
| **Architecture A5** | C/Python VecEnv and Recording adapter separation with retained C++ and runtime type owners. | Committed as `2efea05` and locally verified below against the [A5 design](architecture/migration/history/2026-10-12-architecture-batch-recording-design.md): 550 functional cases plus three architecture checks, unchanged exports/native identities and installed-consumer/distribution acceptance. |
| **Architecture A6** | World store-to-flight-model binding state ownership. | Committed as `b57947d` and pushed at the user's request. Locally verified below against the [A6 design](architecture/migration/history/2026-10-12-architecture-store-binding-design.md): all 596 headless CTest cases, including 40 Hangar cases, exact eight-variant baseline replay, unchanged exports/native identities and installed-consumer/distribution acceptance. |
| **MA training M0** | Generic contracts and compatibility baseline of the [MA training plan](superpowers/plans/2026-10-12-ma-system-training-readiness.md). | Contract frozen: the [mission training contract](sdk/mission-training.md), its [schema](sdk/ma-contract.schema.json) and fixtures, the [composition vocabulary](sdk/ma-composition.md) and the dated [compatibility baseline](sdk/ma-compatibility-baseline.md) (599 of 599 headless cases at the baseline; C++, C99 and Python consumers frozen). M0 itself changed no SDK header, export, adapter or behaviour. |
| **MA training M1** | Explicit MA-service binding: which Agent of a platform owns each command capability and each side of its DMS. | Implemented in C++ (`fsim/MAService.h`), C (ABI 1.72) and Python, additive: configured ownership is the same whatever order the Agents were made or bound in, overlapping ownership and foreign controllers are refused, and a platform with no binding behaves as before. A binding takes back what stood in its way - another controller's grant, the default policy's among them, and policy activities that are not their capability's owner's, flight and Mission Systems alike - and a bound platform stays under grants; the forms that take the Agent itself refuse another World's (C ABI 1.74) ([contract](sdk/mission-training.md#9-service-binding), [agents.md](sdk/agents.md#ma-services)). |
| **MA training noncombat M2** | Legal reports with their provenance: navigation, own tracks, passive contacts, link tracks, peers, tasks and authority. | Implemented as Agent calls in C++ (`fsim/MAReports.h`), C (ABI 1.73) and Python, additive: each report is the Agent's existing read with its source, sample and receive times, age and validity; unknown, stale, invalid, unavailable and not-applicable are kept apart, a peer's position report and its heartbeat each keep the delivery they came by (ABI 1.74), and nothing the referee alone knows enters one ([contract](sdk/mission-training.md#legal-report-calls-noncombat-m2), [agents.md](sdk/agents.md#legal-reports)). Verified by `ctest -L ma-training`, which includes the installed C++, C99 and Python consumers. The internal mission episode owner (M4) has passed independent acceptance. The public gateway is implemented as M5 core and awaits independent acceptance; engagement extension handlers, full M5 and full joint acceptance remain open. |
| **MA equipment access/reports** | Own-platform dispenser inventory/release, own-designation advisory launch zones, stores/strikes/inventory and ingress-delivered consent reports. | Additive C++/C/Python interfaces (C ABI additions 1.75); native activity/release correlations with true target IDs redacted and no weapon telemetry. [Equipment verification](sdk/engagement.md#equipment-interface-verification-2026-10-14) records headless/Release builds, focused regression, installed consumers, frozen ABI and protected-input checks. Mission gateway handlers and full joint acceptance remain pending. |
| **M4 native-state fixture input** | Reusable same-build setup for simultaneous damage, live weapon/decoy, store consumption, pending task/consent/message and removal state. | [Fixture and verification](sdk/native-state-reset-fixture.md) supplied on 2026-10-15 with deterministic fresh/replay and legacy-reset controls, and applied to the M4 episode reset by `mission_episode`; M4 independent acceptance completed at `54b7fb9`; M5 core is implemented and awaiting acceptance. |
| **MA training M5 core** | Public mission episodes: `MissionEpisode`, `MissionEndpoint`, `MissionReferee`; one immutable legal snapshot per service per decision tick; submit validates and queues, step dispatches in service-id/request-id order through each service's own Agent; deduplication, retention, native receipts; noncombat criteria and referee documents; strict actor isolation. | **Implemented, awaiting independent acceptance** in C++ (`fsim/MissionEpisode.h`), C (`fsim/fsim_mission_env.h`, ABI 1.76) and Python (`fsim.mission`, `fsim.isolation.MissionEndpointProcess`); see the M5 core verification below. Full M5 remains pending: no extension definition or handler is installed, so every extension key and request kind is refused. The independent review's four runtime defects and the `gateway.close` checker condition were corrected in `57a846d`, which passed independent review. M6 noncombat is independently accepted; M7 core is implemented and awaiting acceptance (below); M8, joint and Viewer acceptance are not started. |
| **MA training M6 noncombat** | Composition over the mission gateway: two policy components, a BT executive and a planner sharing one snapshot per tick; deterministic arbitration; selected requests through the bound endpoint; explicit component lifecycle. | **Implemented in `84768ea`, independently accepted** as the example `examples/training/ma_composition` ([composition](sdk/ma-composition.md#7-the-example-as-implemented-m6-noncombat)), on the installed public Python SDK alone; see the M6 noncombat verification below. Full M6 composition scenarios consume full M5 and remain pending. |
| **MA training M8 generic** | Installed consumers and joint integration: recorded joint chains replayed through public endpoints; generic joint cases; installed C++, C99 and Python consumers and a strictly isolated actor writing one trace; compatibility held to the frozen baseline. | **Implemented, corrected after the independent review of `d344e2b`, awaiting independent acceptance**; the [validation record](sdk/ma-training-validation.md) lists each joint case's evidence. Delivered: J1, J2, J4, J7, J6 (one exact gap pending: speed resumption after an override's cancellation) and the generic parts of J3, J8 and J10. Pending: J5, J9, the combat parts of J3, J8 and J10, and complete Viewer acceptance - full M8 and the program's completion consume them. |
| **MA training M7 core** | Batches over independent episode owners with autoreset; per-role flags kept apart from `episode_done`/`reason`; final documents by principal; a lost platform; explicit communication/resource costs (`ma.costs.v1`); critic truth apart from actor views; a dependency-free Python training adapter. | **Implemented, independently accepted at `0cf0150`** in C++ (`fsim/MissionBatch.h`), C (`fsim/fsim_mission_env.h`, ABI 1.77) and Python (`fsim.mission.MissionBatch`, `fsim.training`); [section 18](sdk/mission-training.md#18-batches-and-training-m7-core); see the M7 core verification below. The independent review of `5272180` found five defects; all were corrected (`fc59959`, `0cf0150`), and M7 core is **independently accepted at `0cf0150`**. Rewards are pending (none is installed); full M7 consumes accepted extension outcomes/criteria and full M6. |
| **MA training M4** | Independent mission episodes: one World per episode, rebuilt whole on reset; generation-bound children; section 8 seed streams. | Implemented in `8254d7e`, `c507978` and `54b7fb9` as the internal native owner `fsim::env::MissionEpisode` ([contract](sdk/mission-training.md#4-ownership-generation-lifetime-and-move)), not exported; **independently accepted at `54b7fb9`**. The `mission_episode` gate applies the supplied native-state fixture to the episode's own reset - field-for-field equal to a fresh episode and an independent World of the same seed and recipe, nothing normalised, before and after replay - and covers stale, closed, busy and moved handles, disposal from inside a callback, children opened during a reset, published metadata under concurrent reads, terrain construction inputs, worker-count and threaded-schedule invariance, independence of other episodes, diagnostic names and the unchanged legacy vehicle reset. The public episode family, `ma.config.v1` parsing, snapshots and the gateway are M5 core (above). |

## SDK simulation/interface compatibility checks (2026-10-15)

The [boundary contract](architecture/design/simulation-interface-boundaries.md) defines native simulation
and Viewer interface compatibility checks accepted before the M5 export. Public C++ World and episode construction share one internal mapper;
new public/native/episode options require an explicit mapping decision. A scenario's legacy VecEnv section is
refused instead of silently ignored. No production decision system, training algorithm, public layout, permission,
physical model or Viewer presentation behavior was added or changed.

Public-header checks reject private native types even through forward declarations; exact existing World facade
seams remain compatible. Absolute state/control/transport layout guards and literal FSREC v1-v7 samples protect
old array strides. Diagnostic parity uses the actual IPC reader and the supplied fieldwise native capture across
reset, publication, recording, focus requests and reconnects. Its private-state observability limits remain those of
the fixture; mission payload/radar component checks pin strides rather than every internal member.

| Recorded verification at `08e3afe` | Result |
| --- | --- |
| UCRT64 headless build, warnings as errors | Passed |
| Focused headless gates, including three installed-consumer gates | 20/20 passed in 243.30 s |
| New simulation/interface gate | 1,314 assertions in 7 cases passed |
| Architecture negative fixtures | 51/51 passed |
| Compile-only mutation probes | Two original inputs accepted; added public/native/episode options and synchronized C/C++ state growth all refused |
| Frozen old-header C++, C99 and Python consumers on the newly installed headless DLL | 5/5 passed |
| UCRT64 Release build, warnings as errors, and focused gates | Passed; 16/16 gates in 82.01 s |

Raw logs, compiler probes and scope checks are under `D:/ENV/tmp/simulation-interface-boundary-20261015/`.
These are focused boundary results, not a fresh full-suite or fullscreen Viewer/GPU acceptance. Simulation model
fidelity, Viewer materials/shadows/performance, M5 actor isolation and full J1-J10 acceptance retain their open scope.
M4 and this bounded prerequisite are accepted. M5 core was implemented after its prerequisites were verified at `08e3afe` (below).

## MA training M5 core (2026-10-15, awaiting independent acceptance)

The public mission episode family over the accepted M4 owner: `fsim/MissionEpisode.h`, `fsim/fsim_mission_env.h`
(ABI 1.76, no change to `fsim_c.h`), `fsim.mission` and `fsim.isolation.MissionEndpointProcess` /
`RemoteMissionEndpoint` ([contract](sdk/mission-training.md)). Prerequisites were verified first at `08e3afe`; the
new regressions failed against placeholder implementations before the gateway was written. Strict `ma.config.v1` /
`ma.actions.v1` reading, one frozen snapshot per service per tick, dispatch in service-id/request-id order through each
service's own Agent, deduplication and retention, native receipts, noncombat criteria, referee documents and the
actor process boundary are implemented; every extension key and request kind is still refused (full M5 pending).

| Recorded M5 core verification (implementation committed as `6e8b4aa`) | Result |
| --- | --- |
| UCRT64 headless and Release builds, warnings as errors | Passed, 0 warnings each |
| Full headless suite | 616/616 passed in 972.23 s |
| Release focused gates (M5 core, M4, boundary/architecture, contract checkers, three installed-consumer gates, C ABI, `python_sdk`) | 21/21 passed in 187.87 s |
| New gates | `ma_actions` (7 cases), `ma_observation` (6 cases), `mission_c_abi`, `test_mission` (5 cases, every written document held to the schema and the checker's rules through every generic operation of the frozen fixtures) |
| `sdk_boundary` on the Release DLLs and package | 1,894 entry points, 0 errors; `boundary.md` re-rendered |
| Exports against the frozen pre-M1 baseline | 0 removed from `libfsim` (headless, Release) and `libfsim_vision` |
| Frozen baseline verify; old-header C++, C99 and three Python consumers on the new installed library | 66 artifacts unchanged; 5/5 exit 0 |
| Installed C++, C99 and Python consumers of the episode family, with an isolated actor | Passed; headers and `mission.py` byte-identical in the provenance manifest |

Implementation logs are under `D:/ENV/tmp/m5/logs/`. The handoff flagged a contract clarification: `gateway.close`'s own receipt
is `accepted` with `native` null, and `tools/ma_contract/check.py` exempts kind `gateway` from the native-answer rule
([section 12](sdk/mission-training.md#12-mareceiptsv1-acknowledgments-and-receipts)). Pending: independent M5 core
acceptance, full M5 (extension definitions and handlers), the first-package acceptance, M6-M8, and joint and Viewer
acceptance.

## MA training M5 core independent review (2026-10-15)

**Acceptance requires corrections.** Independent review of `6e8b4aa` reproduced four runtime defects using the
configured CPython 3.13 and public SDK, with each probe in a separate bounded subprocess. These findings concern
SDK reset serialization, handle lifetime and actor/referee data visibility.

| Contract | Observed result | Required correction |
| --- | --- | --- |
| Public reset serialization (`src/sdk/MissionEpisode.cpp`) | While `reset(11)` was constructing a World, `reset(22)` returned Busy, yet the first reset's snapshot reported local episode index 22. Shared minting metadata is written before the native boundary; reset also releases that boundary before reading its result key. | Serialize metadata preparation, full reset and result-key capture together. A refused call must change nothing. |
| Active Python call lifetime (`python/src/_native_mission_env.c`) | Closing an episode from another thread during a GIL-released reset produced a native access violation, exit `3221225477` (`0xC0000005`). | Retain the active native handle until reset/step returns; synchronize close and avoid reading a mutable handle after releasing the GIL. |
| Actor argument validation (`python/fsim/isolation.py::_carried`) | Actual `ma.truth.v1` and `ma.outcome.v1` JSON strings were refused, but parsed dictionaries reached an actor through constructor arguments and nested call arguments. | Check a dictionary's schema before recursively checking its members; preserve the referee-document exclusion in every supported representation. |
| Endpoint ownership (`MissionEndpointProcess` construction/rebind) | Supplying non-diagnostic episode A with diagnostic episode B's endpoint served B's snapshot. Rebinding A's process to B's same-service endpoint did likewise. | Validate endpoint episode ownership, diagnostic status and generation at construction and every rebind. |

The transport-only `gateway.close` receipt may correctly be `accepted`, closed and `native: null`; it makes no
simulation call. Its checker exception needs a narrower condition: the current checker also accepts `pending`,
`executing`, `completed`, `failed` and `canceled` gateway-close receipts without a native answer. Regression cases
must distinguish the intended accepted/closed representation from those unsupported states.

Independent evidence is under `D:/ENV/tmp/m5-independent-review-20261015/`: `review_probe.py`, `review_actor.py`,
the four probe logs, build logs and focused test logs. The initial serial Headless selection discovered 23 gates:
22 passed; `mission_package_consumer` detected that this terminology update's `isolation.py` had not yet been
staged into the Python package. Headless and Release were then rebuilt to synchronize the package. The affected
consumer passed its separate rerun (1/1, 33.65 s). All 23 selected gates therefore have passing results across those
two runs, while the four independent runtime probes still reproduce the defects above. This is not a new full-suite
or Viewer acceptance run.

Claude retains the complete M5 core correction package across implementation, language interfaces, regression
tests, installed consumers and acceptance evidence. Independent M5 core and first-package acceptance remain open;
M6-M8 and full extension/joint/Viewer acceptance retain their existing prerequisites.

## MA training M5 core correction (2026-10-15, independently accepted)

All four review findings were reproduced first with the reviewer's probes on the `6e8b4aa` build (logs
`01-repro-*`), then held by new regressions that failed before the correction (`02-red-python`, `04-red-native`):

| Finding | Correction | Regression |
| --- | --- | --- |
| Reset serialization | `env::MissionEpisode::reset(local, ResetHooks)` (additive; the one-argument reset is unchanged) runs the public facade's `prepare` and `complete` hooks under the reset's own boundary: the generation's minting inputs, the rebuild and the returned key are one operation. A reset refused busy runs neither hook; its error says busy. | `ma_actions` (C++), `mission_c_abi` (C99, a second thread), `test_mission` lifetime probe |
| Active Python call lifetime | An episode and its handles share one lifetime record in `_native_mission_env.c`: reset and step take the native handle under the GIL and count themselves without it; `close()` marks the record closed at once - every handle answers "closed" - and the last running call releases the native episode on return. | `test_mission` (`close_reset`, `close_step`, `overlap_reset`, each in a bounded subprocess) |
| Parsed referee documents | `fsim.isolation._carried` checks a mapping's `schema` before its members and checks text and bytes as what they parse to, at any depth. | `test_mission`; installed Python consumer |
| Endpoint ownership | `MissionEndpointProcess` construction and `rebind` require the episode's own endpoint (`MissionEpisode._owns`, by its native handle), the same service, its current generation, and an open handle; a diagnostic episode stays refused. | `test_mission`; installed Python consumer |
| `gateway.close` receipts | The checker accepts only `queued`, `rejected` with a gateway reason, or `accepted` and closed - each with `native` null - for kind `gateway`; other kinds keep the native-answer rule. | `ma_contract_checker` (`test_gateway_close_receipts`) |

The reviewer's four probes now: refuse parsed truth and outcome documents (`TypeError`), refuse another episode's
endpoint (`ValueError`), keep the running reset's local index 11 while the second reset is refused busy, and close
during a reset without a fault (`07-probe-*`).

| Current verification (correction source; uncommitted at run time, committed unchanged) | Result |
| --- | --- |
| UCRT64 headless and Release builds, warnings as errors | Passed, 0 warnings each |
| Affected headless gates (M5 core, M4, boundary/architecture, contract checkers, two installed-consumer gates, C ABI, `python_sdk`) | 19/19 passed in 167.16 s; `mission_package_consumer` rerun with the extended Python consumer 1/1 |
| Affected Release gates (the same, with `equipment_package_consumer` and `ma_engagement_checker`) | 21/21 passed in 195.75 s |
| Full headless suite | 616/616 passed in 938.32 s |
| New or extended cases | `ma_actions` 8 cases, `mission_c_abi` (busy reset on a second thread), `test_mission` 10 cases (three in bounded subprocesses), `ma_contract_checker` 28 cases |
| Exports against the frozen pre-M1 baseline | 0 removed; identical to `6e8b4aa` (the correction exports nothing new) |
| Frozen baseline verify; old-header C++, C99 and three Python consumers on the new installed library | 66 artifacts unchanged; 5/5 exit 0 |

Correction logs are under `D:/ENV/tmp/m5fix/logs/`. Pending: independent M5 core acceptance of this correction, full M5
(extension definitions and handlers), the first-package acceptance, M6-M8, and joint and Viewer acceptance.

## MA training M6 noncombat composition (2026-10-15, independently accepted)

Started from `57a846d` after the M5 core correction passed independent review. First, the installed Python consumer's
isolation refusals were made specific: with fsim.isolation's referee-data check removed, the old assertions did not
pass falsely in this build, but the referee documents reached the actor's process and the call failed only through the
actor's own argument error (`D:/ENV/tmp/m6/logs/01-weak-refusal.log`). The consumer now sends through `echo(value)`,
checks that ordinary data crosses, and requires the isolation `TypeError` with no further call reaching the actor; with
the check removed it fails as it should (`02-consumer-*`).

`examples/python/ma_composition` ([composition](sdk/ma-composition.md#7-the-example-as-implemented-m6-noncombat)):
two policy components, a BT executive and a planning component sharing one read-only snapshot per tick; a deterministic
coordinator (configured owner, priority, component id); selected requests only, through the lead service's endpoint;
SDK refusals to their originator; per-generation reset of blackboard, BT state, planner and recurrent placeholder
memory, RNG streams, queues and request/activity mappings. It uses the installed public `fsim` package alone; no SDK
interface, native code, BT or ML dependency was added.

| Current verification | Result |
| --- | --- |
| UCRT64 headless and Release builds, warnings as errors | Passed, 0 warnings each |
| Affected headless gates (`python_sdk`, installed-consumer gates, contract, boundary and architecture checks, M5 core and M4 gates) | 13/13 passed in 153.97 s |
| Affected Release gates (the same with `equipment_package_consumer`) | 14/14 passed in 184.06 s; `python_sdk` 245 cases |
| Full headless suite | 616/616 passed in 955.73 s |
| `test_ma_composition` | 12 cases; a mutation check plants 14 single defects in a copy of the example (two reads per tick, a snapshot per component, double ingestion, reversed tie-break, owners ignored, foreign cancel, losers submitted, feedback to all, periods ignored, activity map, BT state or RNG kept across generations, a refused request retried, truth as feedback): every one fails the tests, the unmutated copy passes (`05-mutants.log`) |
| Installed composition example (`mission_package_consumer`) | Two runs from a copy on the installed package: byte-identical traces, the reset generation equal to a fresh episode, installed package and library |

Logs are under `D:/ENV/tmp/m6/logs/`. Pending: independent M6 noncombat acceptance; full M6 composition scenarios
(they consume full M5); M7-M8; joint (J1 is shown here for noncombat only) and Viewer acceptance.

## MA training M7 core (2026-10-15, awaiting independent acceptance)

Started from `84768ea` after M6 noncombat was accepted. The failing regressions came first: `mission_training` did not
compile and `test_mission_training` failed to import (`D:/ENV/tmp/m7/logs/02-red-native.log`, `03-red-python.log`).

[Section 18](sdk/mission-training.md#18-batches-and-training-m7-core) of the contract: `fsim::MissionBatch` keeps one
public `MissionEpisode` per slot (its own World, task/judge, gateway, seed streams and local-episode count; unique
`env_id`s), steps slots over a worker pool and offers `Disabled` (an ended slot holds: nothing of it is dispatched or
stepped), `NextStep` (the next step only resets) and `SameStep` autoreset. Final snapshots stay the actor's; final
outcome, truth and the new referee document `ma.costs.v1` ([schema](sdk/ma-training.schema.json); the frozen contract
schema is unchanged) stay the referee's. `MissionEpisode::removePlatform` uses the World's own removal. Python adds
`fsim.mission.MissionBatch` and the standard-library `fsim.training` adapter (lifecycle hooks; actor, lifecycle and
critic streams; section 8 seeds). No reward is computed: none is installed. All additions are additive; no export was
removed.

| Current verification | Result |
| --- | --- |
| UCRT64 headless and Release builds, warnings as errors | Passed, 0 warnings each |
| `mission_training` | 8 cases, 126 assertions: slot independence and variable topology; workers 1/2/4 x `NextStep`/`SameStep`/`Disabled` with slots of different lengths give identical documents; a removed wing ends its role while teammates continue; a team end closes every role, the C2 role among them, and `Disabled` holds the ended generation; `NextStep` resets before any request of the ended generation (no receipt, activity or message carried over); `SameStep` finals distinct from the new generation; cost counts; wing snapshots byte-equal under a hidden-truth change |
| `mission_c_abi`, `test_mission_training` | The batch C handle (options, errors, flags, cross-kind refusal, finals, costs, removal); 5 Python cases (status/errors, finals, the costs schema, seed vectors, adapter hooks and streams) |
| Affected headless gates (contract, boundary and architecture checks, M4/M5/M7 gates, `c_abi`, `python_sdk`, installed consumers) | 17/17 passed in 263.77 s |
| Affected Release gates (the same with `equipment_package_consumer`) | 18/18 passed in 297.55 s; `python_sdk` 250 cases |
| Full headless suite | 617/617 passed in 1015.64 s |
| Installed consumers (`mission_package_consumer`) | C++, C99 and Python each run a two-slot `SameStep` batch from the installed packages; the Python pass drives it through `fsim.training.TrainingAdapter` |
| Boundary and exports | 1953 entry points classified, 0 errors; `libfsim.dll` 0 removed (headless and Release), `libfsim_vision.dll` unchanged |
| Compatibility baseline | `baseline.py verify`: 66 artifacts, 0 changed or missing; the baseline's old-header C++, C99 and Python consumers (`agent.py`, `links.py`, `c2.py`) pass against the current installed package |
| Fixed workload (`tools/ma_contract/mission_workload.py`, Release, 8 two-ship slots, 20-tick episodes, 60 steps, 30 World steps per tick) | Construction under 1 ms; reset of 8 slots 4.62 s with 1 worker, 1.69 s with 2, 1.49 s with 4; 46.7, 122.5 and 156.6 decision ticks/s (1,400, 3,675 and 4,697 World steps/s); the same digest for every worker count and over 24 rebuilds; private commit after each rebuild bimodal (about 32-39 MB or 74-78 MB, the allocator keeping one block or not), its maximum 76.4 MB in the first half and 77.8 MB in the second; a 48-rebuild run showed no upward trend |

Logs are under `D:/ENV/tmp/m7/logs/`; the workload's records are `D:/ENV/tmp/m7/workload-release*.json`. Pending:
independent M7 core acceptance; rewards and combat outcome reduction (no definition installed); old-generation
release and damage checks, which need combat extensions; full M7 (accepted extension outcomes/criteria and full M6);
M8; joint and Viewer acceptance.

## MA training M7 core review correction (2026-10-15, awaiting independent acceptance)

The independent review of `5272180` (`build/m7-review-5272180/review.md`) found five defects. Each was reproduced first
with the review's probes on the unchanged build (`D:/ENV/tmp/m7fix/logs/01-repro-*.log`), and the new Python
regressions failed there (`02-red-python.log`, `03-red-isolation.log`):

1. **Batch calls overlapped** (P1). Python releases the GIL for `reset`, `reset_slot` and `step`, and the batch's own
   statuses, reset counts, pending resets and final documents were outside any boundary: a second step during a
   `SameStep` rebuild returned without stepping, and readers saw torn state. Now every batch call but `size` holds the
   whole batch for its whole operation and a conflicting call fails busy at once (C++ `std::runtime_error`, C
   `FSIM_ERROR`, Python `fsim.Error`), changing and reading nothing; a step is refused whole when a slot was never reset.
2. **`ma.costs.v1` crossed to actor processes** (P2). It is now among the referee documents strict isolation refuses
   (parsed, nested, as text or bytes, in constructor or call arguments), and a batch handle is refused like an episode.
3. **Ended roles kept acting under the adapter** (P2). A role that ends while its episode goes on ticks no more and
   leaves its final snapshot once - the one it ended in; each system still gets one `begin_episode` and one
   `end_episode` per generation (a reset that cuts a generation short ends it first; `TrainingAdapter.reset_slot` resets
   a `"disabled"` slot with its hooks).
4. **The M6 system could not run under the adapter** (P2). `begin_episode` now gets an `EpisodeContext`: the former
   mapping, plus `episode_key`, `service_id`, `service_seed` and `component(id)` with section 8's seeds from
   `MissionBatch.base_seed(slot)`. `examples/python/ma_composition/batch.py` runs the unchanged reference system and
   scripted C2 under the adapter; `run.py` and the installed gate require each generation, with `"same_step"` and
   `"next_step"`, to equal the example's direct run of the same local episode.
5. **Native publication cost no bytes** (P2). `dms.publish_native` now costs each published message at its native
   encoding (`comm::encode`: one `PositionReport`, `SystemStatusReport` or `EntityReport`); refusals, identical
   retries and Data Dissemination Plan publications cost nothing.

| Current verification | Result |
| --- | --- |
| UCRT64 headless and Release builds, warnings as errors | Passed, 0 warnings each |
| `mission_training` | 12 cases (154 or 155 assertions: one check depends on which thread wins a race), the 8 earlier ones and: calls from two threads meeting on one batch (every whole call counted, every status read whole, refusals seen), a step refused whole while a reset holds the batch, native publication bytes equal to the delivered `byte_length` with a refusal and a retry, and dissemination outside every cost. The two concurrency cases passed 20 repeated runs |
| Python | `test_mission_training` 11 cases (the concurrency case passed 10 repeated runs), `test_mission` with costs documents refused; 24 mission cases in all; `python_sdk` 256 cases |
| Review probes on the corrected build | The status read during a running step fails busy; costs refused parsed, nested and as text; the lost wing stops at 2 ticks with one final snapshot; publication costs 88 bytes; the M6 system runs (`07-probe-*.log`) |
| Affected headless gates | 17/17 passed in 286.98 s |
| Affected Release gates (with `equipment_package_consumer`) | 18/18 passed in 318.84 s |
| Full headless suite | 617/617 passed in 1033.02 s |
| Installed consumers (`mission_package_consumer`, both presets) | The C++, C99 and Python batch passes; costs documents refused before the isolated actor, ordinary data still crossing; the installed composition example identical over two runs and after a reset, and under the training adapter with `"same_step"` and `"next_step"` (two generations each, equal to the direct runs) |
| Boundary and exports | 1960 entry points classified, 0 errors (the committed `boundary.toml`/`boundary.md` checked with the committed tool); `libfsim.dll` 0 removed, `libfsim_vision.dll` unchanged |
| Compatibility baseline | `baseline.py verify`: 66 artifacts, 0 changed or missing; the old-header C++, C99 and Python consumers pass |
| Fixed workload (Release, as above) | The same digest as before for 1, 2 and 4 workers and over 24 rebuilds; private commit bounded (maxima 76.5 and 77.7 MB by half). Today 47.3, 82.8-88.3 and 118.3-129.6 decision ticks/s with 1, 2 and 4 workers; the A/B with the uncorrected `MissionBatch.cpp` on the same machine measured the same (85.2-88.3 and 124.4-129.6), so the multi-worker figures below the first record (122.5 and 156.6) are the machine's, not the hold's |

Logs are under `D:/ENV/tmp/m7fix/logs/`. Pending: independent acceptance of M7 core with this correction; rewards and
combat outcome reduction; old-generation release and damage checks (combat extensions); full M7; M8; joint and Viewer
acceptance.

## MA training M7 core issue 1 completed (2026-10-16, independently accepted at `0cf0150`)

The review of `fc59959` (`build/m7-review-fc59959/review.md`) accepted issues 2-5 and found issue 1 partial: endpoints
and referees opened before a step take only their episode's boundary, and the batch's transition took that boundary
several times - the native step, then the outcome, the final documents and the autoreset. A call of such a handle
between them made the step fail busy after the native tick, with the slot's metadata half changed; the slot then
stayed ended and never reset, and its final outcome was missing. Reproduced first with the review's probe in both
modes (`D:/ENV/tmp/m7fix2/logs/01-repro-*.log`), and measured on the unchanged build: about one step in 40 met such a
call under an actor's thread, each time leaving the slot stuck (`03-red-rate-old.log`). There the new Python adapter
case failed in its first run (`02-red-python.log`), while the direct cases, at 8 and 10 steps then, did not meet the
window; they now run 200 steps per mode, which the unchanged build passes in fewer than 1 in 100 runs at that rate.

The correction makes each slot's transition one operation. The M4 owner gains `env::EpisodeHold`: an episode's
boundary taken once - at once or not at all - under which steps, judge reads and resets run with the episode's own
semantics and no other call enters. A batch `step` and `reset` take every slot's hold before anything changes, so a
preopened handle's call makes them fail busy whole, and theirs fail busy meanwhile. Under the hold a slot's native
step, outcome, final documents and autoreset run together, and its status and final documents are committed only
once all of it is read; a SameStep reset that fails after its episode ended leaves the slot ended with its reset
pending, which the next step performs first. The training adapter raises a busy batch step with nothing recorded and
runs it again on its next step without ticking its systems twice; what a step produced is read whole before any
stream or hook changes. No public signature, export or document changed (`MissionEpisode` names `MissionBatch` a friend:
no layout change).

| Current verification | Result |
| --- | --- |
| UCRT64 headless and Release builds, warnings as errors | Passed, 0 warnings each |
| `mission_episode` | The new hold case: steps, judge reads and a reset under one hold while a service's, the referee's and the range's calls fail busy; an unheld hold and a moved-from episode do nothing |
| `mission_training` | 14 cases, 162 assertions: the earlier 12 and an actor's thread reading and submitting through preopened endpoints and referees against 200 steps each of one-tick SameStep and NextStep batches - every step whole or busy with nothing changed, every ended generation's final outcome, observation, truth and costs whole and its own, NextStep's reset alone with the new generation at time 0, nothing stuck afterwards. The whole Release binary passed 8 repeated runs. (A first version of the actor could keep an endpoint without its referee when opening the referee met the batch held, and dereferenced the missing referee: one Release gate run segfaulted. The actor now opens both or neither; its first handles are opened before any step) |
| `mission_c_abi` | The same with C handles on a Windows thread (reads and submissions; first handles opened before any step), 100 steps per autoreset mode - 470 to 553 steps refused busy per mode in a run, every one with nothing changed; 5 repeated Release runs passed |
| Python | `test_mission_training` 14 cases: 200 steps per mode against an actor's thread, and the adapter under the same calls for 61 steps (each system ticked once per decision tick, one lifecycle and critic record per step, one hook pair and final snapshot per generation); 5 repeated runs passed. 27 mission cases in all; `python_sdk` 259 cases |
| Affected headless gates | 17/17 passed in 589.85 s |
| Affected Release gates (with `equipment_package_consumer`) | 18/18 passed in 614.88 s |
| Full headless suite | 617/617 passed in 1040.65 s |
| Boundary and exports | 1960 entry points classified, 0 errors, unchanged; `libfsim.dll` 1456 exports, 0 removed, none added by this correction; `libfsim_vision.dll` unchanged |
| Compatibility baseline | `baseline.py verify`: 66 artifacts, 0 changed or missing; the old-header C++, C99 and Python consumers pass |

Logs are under `D:/ENV/tmp/m7fix2/logs/`. Pending: independent acceptance of M7 core; rewards and combat outcome
reduction; old-generation release and damage checks (combat extensions); full M7; M8; joint and Viewer acceptance.

## MA training M8 generic (2026-10-16, awaiting independent acceptance)

Started from `0cf0150` after M7 core was accepted. The [validation record](sdk/ma-training-validation.md) is the
evidence manifest; in short:

- **Joint chains.** `tools/ma_contract/joint_chain.py author` ran two scenarios once through the public Python
  endpoints and recorded every submission (`tests/fixtures/mission_training/joint`): the joint chain (J2, J4, J6, J7,
  29 ticks) and the lossy chain (J3's messages on a net losing 60% of attempts, 17 ticks). Replays are deterministic.
- **`ma_joint`** (new gate, C++): 8 cases, 438 assertions, on the replays - J2 P2P perception, J3's messages and
  resubmissions, J4 typed tasks and an unauthorized role, J6 control ownership, J7 report aging, lost link and package
  change, and J8's lifecycle (a reset midway equals a fresh episode; interleaved episodes keep their own traces).
- **J10, generic.** `mission_package_consumer` now has its installed C++, C99 and Python consumers replay both chains,
  Python also with the wing's actor strictly isolated: the four traces of each chain are byte-identical, on both
  presets, and equal to a build-tree replay. `test_ma_joint` (Python) checks the same and the isolated proxy's
  refusals (range members, referee handles and documents, earlier generations).
- **Compatibility.** `tools/ma_contract/baseline.py compare` (new action) holds the current builds to the frozen
  baseline: 19 comparisons, 0 failures - no export, vtable or Python name removed; 267 C++ types, 120 C structs, 1,133
  enumerators and 50 vtables unchanged. It fails as it should on a doctored baseline.

| Current verification | Result |
| --- | --- |
| UCRT64 headless and Release builds, warnings as errors | Passed, 0 warnings each |
| Affected headless gates (with `ma_joint`) | 18/18 passed in 609.02 s |
| Affected Release gates (the same with `equipment_package_consumer`) | 19/19 passed in 707.93 s |
| Full headless suite | 618/618 passed in 1086.22 s |
| `python_sdk` | 261 cases |
| Baseline | `verify` 66 artifacts unchanged; old-header consumers pass; `compare` 0 failures |

Logs are under `D:/ENV/tmp/m8/logs/`. Pending: independent M8 generic acceptance; J5 and J9; the combat parts of J3,
J8 and J10 (they consume the extension handlers, outcome reduction and their fixtures, none installed); complete
Viewer acceptance (the 2026-10-12 record is a diagnostic baseline); a published seed/aspect matrix with the combat
scenes. Full M8 and the program's completion require all of them.

## MA training M8 generic review correction (2026-10-16, awaiting independent acceptance)

The independent review of `d344e2b` (`docs/architecture/modules/training/reviews/2026-10-16-m8-generic-d344e2b.md`)
found five acceptance-harness and evidence defects; no simulation-runtime regression. Each regression came first and
failed on the unchanged harness (`D:/ENV/tmp/m8fix/logs/01-red-baseline.log`, `04-red-installed-data.log`):

1. **Python contracts.** `baseline.py compare` compared only names. It now holds each frozen description to its
   contract - signatures and defaults, enumerator values, record fields in order, member kinds and signatures,
   exception bases, constants, runtime owners - and admits additions alone. 620 (headless) and 629 (Release)
   descriptions keep their contracts.
2. **Fresh, required artifacts.** Missing artifacts were skipped and a reused work directory could be read. Every
   artifact of each selected build is now required, the work directory (marked as the comparison's own) is cleared
   first, and the baseline is never written. `ma_baseline_checker` (new gate, 15 cases) holds both rules: each kind of
   contract change and a missing DLL, package or extension, an incomplete selected Release build, a reused work
   directory and the baseline as work directory fail; additions pass.
3. **Installed aircraft data.** The Python replay cleared `FSIM_AIRCRAFT_PATH`, so a development library could fly the
   source tree's F-16C: with the installed `f16c.xml` corrupted, or missing, the episode was still built. The Python
   consumer, its isolated actor and the composition example now fly the installed package's aircraft; the gate hashes
   every installed F-16C file in both packages against the source and requires the corrupted-data run to be refused
   (it is, on both presets). The missing-file run is recorded: a development library still finds its source copy
   (the resolver's intended order, unchanged).
4. **J8 preconditions.** The reset case asserted a nonempty task list while the task was already completed. A new case
   establishes an `executing` task, a message still on a 2.5 s link and a `queued` gateway request before the reset,
   then shows for 8 ticks that none of them survives and that every snapshot, truth and costs equal a fresh
   episode's; the chain case is renamed to what it shows.
5. **J6 evidence.** A new case shows C2's control designation revoking HSA in both of the lead's services and giving it
   back, and C2's speed override held by both services and binding the lead's own request (+25.3 m/s in 12 s without
   it, -12.8 m/s under it); the native binding cases of `ma_service_binding` are cited. One gap stays pending: whether
   the MA's own speed resumes after C2 cancels an override.

The manifest also states the platform/service counts exactly (five platforms, five services on four of them).

| Current verification | Result |
| --- | --- |
| UCRT64 headless and Release builds, warnings as errors | Passed, 0 warnings each |
| `ma_joint` | 10 cases, 696 assertions |
| Affected headless gates (with `ma_baseline_checker` and `ma_service_binding`) | 20/20 passed in 663.31 s |
| Affected Release gates (the same with `equipment_package_consumer`) | 21/21 passed in 683.43 s |
| Full headless suite | 619/619 passed in 1066.28 s |
| `baseline.py compare` (both presets) | 19 comparisons, 0 failures, every required artifact captured |
| Baseline | `verify` 66 artifacts unchanged; old-header consumers pass |

Logs are under `D:/ENV/tmp/m8fix/logs/`. Pending as before: independent M8 generic acceptance; J5, J9, the combat parts
of J3, J8 and J10; complete Viewer acceptance; a published seed/aspect matrix; J6's speed resumption after an override.

## Architecture ARCH-02 neutral contracts (2026-10-16, independently accepted at dc09e8f)

The second package of the architecture roadmap. The record is
`docs/architecture/validation/arch-02-neutral-contracts.md`, with its dated baseline; both are committed. No numerical,
RNG, timestep or default behavior changed, and ARCH-03 has not started.

- **Contracts:** `fsim_contracts` (`src/contracts`, header-only) holds definitions both sides of a boundary include,
  with their names, namespaces and layouts unchanged:
  - the shared-memory, camera-segment and recording layouts;
  - the stream batch (`sim::SnapshotBatch`);
  - the native construction values (`session::WorldOptions`).
- **Transport:** `ipc` links the contracts, core and platform, and no simulation module, so the `ipc -> sim`
  exception is removed.
- **Public headers:** all 41 headers are classified by owner domain and kind. The checker holds module and header
  includes to the domain rules. Three existing includes are exact exceptions: `ui` on `Capability.h` and
  `MissionSystems.h` until ARCH-06, and `VecEnv.h` on `fsim_c.h` until ARCH-07.
- **Scenario (A-03):** the runtime no longer includes the training-owned `Scenario.h`.
  - The new public `fsim/ScenarioDocument.h` holds the document values and their reading/writing; `Scenario.h`
    includes it, so the API is unchanged.
  - The runtime applies its own `session::ScenarioRecipe`.
  - `vecEnvOptions` moved to training (`src/env/ScenarioVecEnv.cpp`), as the same exported symbol.
- **Regressions, added before includes changed:**
  - the recording writer's framing and fields at literal offsets, captured from the unchanged writer;
  - a contracts-only build test (`contracts`);
  - 12 architecture fixtures.

| Verification | Result |
| --- | --- |
| Builds (headless, Release), warnings as errors | 0 warnings; every render consumer compiled |
| ABI/Python comparison with the frozen baseline (both builds) | 19 comparisons, 0 failures; 1,456 exports, layouts, enumerators and vtables unchanged |
| Frozen old-header consumers on the new installed SDK and package | C++, C99 and 3 Python consumers pass |
| Architecture gate; `test_check.py` | Accepted (20 modules, 374 files); 122 cases passed |
| Targeted CTest | Headless 46/46 (103.99 s); Release 15/15 (94.60 s); no full suite |

At the original `6c0de98` handoff, recording padding was found and left unchanged. It was subsequently corrected and
independently accepted at `dc09e8f` (HC-01, below).

**HC-00 and HC-01 corrections (2026-10-16).** These are separate corrections, from the independent ARCH-02 review and
the handoff carryover register (`docs/architecture/validation/`); the ARCH-02 record's section 9 has the details.
- **HC-00:** every file under `include/fsim` is classified and scanned whatever its suffix. An include of an
  unclassified public file, an unscanned private include and a non-text public file each fail explicitly. Six
  fixtures were added; the five negative ones fail on `6c0de98`.
- **HC-01:** the recording writer writes every record's padding as zero, with no size, offset, version or member
  change. The same world is now byte-identical. A regression with garbage-filled source structs failed on the unfixed
  writer; the frozen file is pinned by digest; old-recording reads pass.
- **ABI:** the frozen-baseline compare is 19/0 on both builds.
- **Targeted CTest:** headless 17/17, Release 6/6; no full suite.

At the `dc09e8f` review, the shared-memory padding concern was source-only and remained open as HC-10. It was later
runtime-confirmed, corrected and independently accepted at `565ef3e`, below.

Independent acceptance at `dc09e8f`: HC-00's six focused regressions pass; `simulation_interface_boundary` passes
(9 cases, 1,393 assertions), including deterministic recording padding and v1-v7 reads. ARCH-02 is accepted. Pending:
the full-suite run when the established final-regression conditions are met, and ARCH-03 onward. HC-10's later
acceptance is recorded below.

## Architecture ARCH-03 foundation and simulation leaves (2026-10-16, accepted at ad12a44)

The third package of the architecture roadmap is a relocation only; the record is
`docs/architecture/validation/arch-03-foundation-and-leaves.md`, with its dated baseline. ARCH-04 has not started.

- **Moves:** `platform`, `core`, `io` and the transport (`ipc`) are in `src/foundation`. `sim`, `control`, `effects`,
  `comm` and `ms` are in `src/simulation` (`flight`, `flight_control`, `environment`, `communications/network`,
  `mission_systems`). That is 195 files, moved as renames.
- **Unchanged:** target names, aliases, namespaces, link graph and registration.
- **Includes and references:** 591 literal includes in 257 files name the destination paths. Source comments,
  maintained documents and the selector's scope patterns follow them; dated evidence keeps its historical paths.
- **Policy:** the moved modules list no legacy directories. A stale legacy directory now fails the architecture gate,
  with a fixture that fails on `565ef3e`.
- **HC-09's comment item:** the `WorldLayout.h` padding comment no longer understates the recording's framing padding.

| Verification | Result |
| --- | --- |
| Builds (headless, Release), warnings as errors | 0 warnings |
| Fast tier: every test measured under 5 s, plus the architecture, contracts, layout, C ABI, Vision, capture, showcase, screenshot and installed-package gates | Headless 568/568 (98 s); Release 633/633 (118 s) |
| Frozen-baseline compare, both builds | 19 comparisons, 0 failures; the export list is byte-identical to the pre-move capture |
| Architecture gate; fixtures; selector tests | Accepted, the same counts and exceptions; 129; 49 |

No full suite ran; that remains open as HC-11. Register HC-11 to HC-13 record this package's newly reported items:
- HC-11: the full-suite run is still owed;
- HC-12: required per-target include-root narrowing was not implemented and blocks ARCH-03 completion;
- HC-13: moved leaves have no targeted test scopes.

Independent review at `30bc5ef` found the rename/include rewrite mechanical and the supplied compatibility results
consistent. Three focused CTest gates passed in 6.56 s, and the new stale-directory fixture passed in 0.155 s. The
unchanged roadmap's task 5 must still be completed; ARCH-04 has not started. HC-11 remains deferred final-regression
evidence, not a reason to run a full suite during this correction. See the
[ARCH-03 review](architecture/validation/arch-03-review-2026-10-16.md).

**HC-12 correction: include-path narrowing (2026-10-16, awaiting independent acceptance).** Roadmap task 5 is
implemented; section 7 of the ARCH-03 record has the details.
- **Views:** each of the ten migrated targets (`contracts` and the nine moved) exports a generated include view of its
  own headers instead of the shared `src` root. It compiles with its own headers and its declared providers' only.
- **Unchanged:** include spelling, targets, aliases, links and the installed package.
- **Consumers:** two non-migrated consumers (`flightsim` and the strike-capture test) had borrowed the root and now
  declare it themselves.
- **Fixtures:**
  - ten `include_view_<module>` compile probes: 28 allowed headers compile, and 23 headers of unrelated modules are not
    found but compile once the shared root is restored;
  - the probe checker's six cases;
  - the gate's new `broad-include-root` rule, with a fixture that fails on `30bc5ef`.
- **Evidence:**
  - both builds 0 warnings;
  - every object file byte-identical to `30bc5ef`'s (498 headless, 545 Release);
  - frozen-baseline compare 19/0, with all captures identical;
  - relevant tests 18/18 on each preset;
  - 130 checker cases and 49 selector cases.

No full suite ran (HC-11). Non-migrated targets keep the shared root until their packages move them (HC-14).

**HC-12 independent recheck at `e7ee67e` (2026-10-16): partially open.** The ten current target include environments
are narrowed correctly, and the recorded object/ABI evidence is consistent. Twelve related headless CTest checks
passed serially in 11.07 s; the new static fixture passed in 0.301 s. An isolated mutation nevertheless confirms one
remaining false acceptance: adding the repository root passes both the static gate and the compiler probes while
making unrelated private headers available through `src/...` spelling. HC-12 retains this P2 enforcement gap; fix it
with focused negative checks before ARCH-04. HC-14 includes ARCH-08's applications/tests/tools as well as ARCH-04 to
ARCH-07. Other carryovers remain open. No configure/build or full suite ran in this review. See the
[correction review](architecture/validation/arch-03-review-2026-10-16.md#5-hc-12-correction-review-at-e7ee67e).

**HC-12 ancestor-root correction (2026-10-16, awaiting independent acceptance).** This closes the gap the `e7ee67e`
recheck found: the gate and the compile check both accepted an ancestor of `src`, such as the repository root.
- **Gate:** `broad-include-root` rejects `src` and every ancestor of it, resolved, so `src/.`, `src/..` and relative
  spellings are caught.
- **Compile check:** the include view check refuses any root that resolves to `src` or an ancestor of it.
- **Probes:** each forbidden header is also probed in its `src/...` spelling (46 spellings of 23 headers).
- **Regressions:**
  - the gate fixture rejects the repository root, `src/..` and `../../..`. The `e7ee67e` checker accepts all three;
  - the probe checker's 13 cases cover the repository root, `src/..`, the repository's parent, and copied `src`
    trees that only the compile probes can reject.
- **Unchanged:** no target declaration or source changed; objects are still byte-identical.
- **Tests:** related tests 16/16 on each preset; 130 checker cases and 49 selector cases. No full suite (HC-11). The
  ARCH-03 record's section 7 has the details.

**Final independent acceptance at `ad12a44` (2026-10-16).** HC-12 is closed and ARCH-03 is accepted. The exact twelve
related headless CTest checks pass serially in 16.86 s; the expanded static fixture passes in 0.620 s. The unchanged
original ancestor-root reproduction now fails explicitly in both checks (exit 1), while permitted environments
continue to pass. No additional in-scope finding remains. All other carryovers, including HC-11's deferred final
regression, HC-13's selector efficiency and HC-14's unmigrated roots, retain their owners and closure conditions.
No configure/build, full suite or ARCH-04 implementation ran during this review. See the
[final acceptance](architecture/validation/arch-03-review-2026-10-16.md#6-final-hc-12-acceptance-at-ad12a44).

## Architecture ARCH-04 simulation runtime, services and lower facade (2026-10-16, accepted at 6e79873)

The fourth package of the architecture roadmap is a relocation and target split. The record is
`docs/architecture/validation/arch-04-simulation-runtime.md`, with its dated baseline and include environments. ARCH-05
has not started.

- **Runtime:** session moved to `src/simulation/runtime`, split by the state each file owns: `world/` (the World, its
  member files and the native scenario), `services/` (MaCore, consent, service bindings, reports, Agent rules) and
  `stores/` (store-to-flight binding). The target is still `fsim_session`.
- **Modeled DMS:** `Dms.h/.cpp` form `fsim_modeled_dms` (`src/simulation/communications/dms`), over MS RF
  propagation, beside the generic network.
- **Lower facade:** `fsim_simulation_api` (`src/simulation/api`) holds the World, Agent and recording implementations
  and the public-to-native options mapping. Training (`fsim_env`) and the SDK consume it; the SDK links it whole and
  exports its classes, each defined once.
- **`applyScenario`:** it stays in the SDK assembly, because its public header also declares training's
  `vecEnvOptions` (decision HC-15).
- **Unchanged:** targets, aliases, namespaces, registration and exports. Every first-party object is unchanged in
  code, data and symbols (287 headless, 335 Release; 21 moved).

| Verification | Result |
| --- | --- |
| Builds (headless, Release), warnings as errors | 0 warnings |
| Frozen-baseline compare, both builds; frozen C++/C99/Python consumers on the new installed SDK | 19 comparisons, 0 failures, all captures identical; five consumers exit 0 |
| Fast tier (ARCH-03's tests) plus the new link gate and include-view probes | Headless 572/572; Release 637/637 |
| Related gates outside the tier: MA services, C2/DMS, episodes, facade, store binding, engagement | 27/27 |
| Architecture gate; fixtures; selector tests | Accepted (22 modules); 131; 49 |

No full suite ran (HC-11). At handoff HC-15 requested a decision on `applyScenario`'s placement; the acceptance below
resolves that decision. HC-14's remaining shared roots are `env`, `sdk`, visualization, applications, tests and tools.

**Independent acceptance at `6e79873` (2026-10-16).** No material in-scope regression was found. Eleven related
headless CTest checks pass serially in 22.18 s, and the new lower-facade dependency fixture passes in 0.354 s.
The author compatibility, object and installed-consumer evidence is consistent. HC-15 explicitly retains the thin
public `applyScenario` adapter in the final assembly and assigns its relocation to ARCH-07; P022 and the design are
amended rather than claiming the original move occurred. That scheduled relocation and all other carryovers remain
visible. No configure/build, full suite or ARCH-05 implementation ran during this review. See the
[ARCH-04 review](architecture/validation/arch-04-review-2026-10-16.md).

## Architecture ARCH-05 training environment and mission extraction (2026-10-16, accepted at 58f9297)

The fifth package of the architecture roadmap is a relocation and target split. The record is
`docs/architecture/validation/arch-05-training-extraction.md`, with its dated baseline and include environments.
ARCH-06 has not started.

- **`fsim_env`:** keeps its name. It is now in `src/training/native`, with the legacy VecEnv in `vecenv/` and the
  native mission episode owner in `episodes/runtime/`.
- **Mission implementation:** configuration, strict JSON, gateway, batches and the public mission facade leave the
  SDK assembly. They are the new `fsim_training_mission` (`mission/`, `batch/`, `episodes/api/`), which uses the World
  and Agent through `simulation_api`. The SDK links it whole and exports its classes, each defined once; no
  training-to-SDK-to-training cycle remains.
- **Unchanged:** every first-party object in code, data and symbols (288 headless, 336 Release; 11 moved), and
  exports, vtables, Python inventories and frozen consumers. No Python source changed.

| Verification | Result |
| --- | --- |
| Builds (headless, Release), warnings as errors | 0 warnings |
| Frozen-baseline compare; frozen C++/C99/Python consumers on the new installed SDK | 19 comparisons, 0 failures, all captures identical; five consumers exit 0 |
| Installed M6 composition traces (`mission_package_consumer`, both presets) | Byte-identical to the pre-move traces |
| Fast tier plus the new link gate and include-view probes | Headless 575/575; Release 640/640 |
| Related training gates outside the tier, including the mission stress cases and the three preopened-handle regressions | 32/32 |
| Architecture gate; fixtures; selector tests | Accepted (23 modules); 132; 49 |

No full suite ran (HC-11).

**Independent acceptance at `58f9297` (2026-10-16).** No material in-scope finding remains. Eight related headless
CTest checks pass serially in 27.79 s; the new mission dependency/cycle fixture passes in 0.268 s. The installed
composition traces match before/after byte for byte within both presets, and the author lifetime/stress,
compatibility and include-environment evidence is consistent. Existing carryovers remain registered, including
ARCH-07's Python cleanup and HC-15 adapter relocation. No configure/build, full suite, repeated installed consumer
or stress run occurred during this review. ARCH-06 has not started. See the
[ARCH-05 review](architecture/validation/arch-05-review-2026-10-16.md).

## Architecture ARCH-06 visualization core, effects and source separation (2026-10-16, accepted at 74efb49)

The sixth package of the architecture roadmap. The record is `docs/architecture/validation/arch-06-visualization.md`,
with its dated baseline and include environments. ARCH-07 has not started.

- **Visualization:** now in `src/visualization`:
  - `render`;
  - `scene` (`fsim_world`), with the visual effects in `vfx/effects`;
  - the Flow solver in `vfx/flow` (required by the Viewer);
  - `ui`;
  - the new `vision_core`, which renders read-only vehicle frames offscreen.
- **Read-only inputs:** the scene and UI read contracts. The family-code range and the constraint bits the UI names are
  now stated on the wire contract, and the producer asserts them. The `world -> sim` and `ui -> sim` exceptions and
  the UI's two public-header exceptions are removed.
- **Vision adapter:** `fsim_vision.dll` is `src/adapters/vision`, which reads the World into frames.
- **Viewer and demo:** the Viewer is `src/applications/viewer`. The demo's simulation is the demo application's
  (`fsim_demo_publisher`), which the Viewer executable composes for `--demo` through the exact, temporary exception
  `viewer -> demo` (until ARCH-08; HC-16).

| Verification | Result |
| --- | --- |
| Builds (headless, Release), warnings as errors | 0 warnings |
| Object identity against `58f9297` | All unchanged except the restructured `Vision.cpp` and Viewer `main.cpp` (and two new files) |
| Vision cameras' images | Byte-identical to the pre-change run |
| Live native strike, fullscreen 3840 x 2160, before and after | Both pass with the same native outcome and capture times. Replay differences are small (82-964 pixels), but exceed the two-run baseline count range in three comparisons; no statistical noise-bound or rendering-regression conclusion is established |
| Frozen-baseline compare; frozen C++/C99/Python consumers | 19/0, all 22 captures identical (Vision DLL included); five consumers exit 0 |
| Fast tier plus the new probes; Flow calibration | Headless 576/576; Release 646/646; 1/1 |
| Architecture gate; fixtures; selector tests | Accepted (25 modules); 133; 49 |

No full suite ran (HC-11), and the 4K performance gate was not remeasured; the Viewer validation record's dated limits
stand.

**Independent review at `61830e4` (2026-10-16).** Source and dependency review found no confirmed simulation or
rendering regression. Four headless quick checks pass in 9.08 s, seven Release include probes/checker pass in 22.57 s,
and the new exact-kind-exception fixture passes in 0.306 s. One P2 remains: scene/UI/Flow changes select headless only,
so the selector can pass without compiling their changed graphics implementation. HC-13 is a coverage gap as well as
an efficiency issue. Small replay differences and screenshot-layout uncertainty are not separate rendering blockers;
the earlier noise-bound wording is corrected above. HC-16/17's scope decisions and follow-ups are recorded in the
[ARCH-06 review](architecture/validation/arch-06-review-2026-10-16.md). No source build, full suite or GUI rerun was
performed; ARCH-07 has not started.

## HC-51 Viewer guide mouse description (2026-10-17, independently accepted at 5c80892)

**Current independent disposition:** HC-51 is closed. The [review](architecture/validation/hc-07-review-2026-10-17.md#6-interaction-subset-and-hc-51-acceptance-at-5c80892) also accepts
the sampled window-input mouse/replay/resize evidence at `2a09756`: four reading sets pass and all 18 negative
controls reject; raw hashes and images match. HC-52 records an incomplete-array false accept in the reusable
resize helper, not a fault in the saved seven frames. HC-07 remains open on HC-45, HC-06, HC-02, human operation
and the declared uncaptured variants. No GUI/performance/build/full suite was repeated in independent review.


HC-51, found in HC-07's interaction checks, is corrected in documentation only; the Viewer's behaviour is unchanged.
The [Viewer guide](sdk/viewer.md)'s camera bullet now says:
- **Space + left drag:** it pans only when the camera is detached; locked to a vehicle, it does nothing.
- **The wheel:** it zooms 12 % a notch, out to 50,000 km. It zooms in to 6 m from a followed vehicle (1.5 times a
  smaller one's radius, down to 5 cm) or to 25 m from a detached focus.
- **Where it zooms:** locked to a vehicle, it changes only the distance. Detached, it zooms towards the ground under
  the pointer, except beyond some 1,600 km.
- **Turning that off:** `--no-zoom-to-cursor`, or `camera.zoomToCursor: false` in `viewer.json`. The guide's
  `--zoom-to-cursor` option did not exist.

Each statement is from the camera code (`CameraController`: its zoom factor, distance limits, framing range and
locked/detached handling) and the Viewer's option and settings parsing. The 25 m, 50,000 km, 12 %, pointer zoom and
locked space + drag were also measured in the [interaction checks](architecture/validation/hc-07-viewer-and-joint.md#mouse-replay-and-resize-2026-10-17).
The documentation checks pass: the planned `architecture_boundary`, `ma_contract` and `sdk_guard_checker` (3/3),
the planning checker (58 documents) and the local-link audit (1,450 links in 113 files, none broken).

## HC-07 mouse, replay and resize (2026-10-17, sampled subset independently accepted at 5c80892)

HC-07's remaining interaction cases were verified through input posted to the Viewer's own window, on the current
Release build at 3840 x 2160. The [HC-07 record](architecture/validation/hc-07-viewer-and-joint.md#mouse-replay-and-resize-2026-10-17) has the details.

| Case | Result |
| --- | --- |
| Mouse: rotate, the right button, the wheel, space + drag (locked and free), the distance limits, the ground | Passed: 20 actions, the pause flag after each, frame differences, and panel readings against what each must do |
| Wheel with a detached camera | Zooms towards the pointer, measured by registering the frames |
| Replay: space, `.`, `[`, `]`, home, the timeline slider, the pause box, the step button, the loop at the end | Passed, from panel readings; steps exact from the first frame |
| Window resize, minimise and restore, maximise and restore, 4:3 | Passed: every frame its client area, none stretched or blank, the demo still simulating |

HC-51 is new and nonblocking: the Viewer guide's mouse description differs from the Viewer's wheel, space + drag
and nearest distance. HC-07 stays open:
- HC-45's performance gate (optimization deferred);
- HC-06's combat cases;
- HC-02's J6;
- a human-operated session.

No full suite or performance scene ran.
The documentation checks pass: the planning checker (58 documents), the local-link audit (1,446 links in 113
files, none broken) and `ma_contract`, `architecture_boundary` and `sdk_guard_checker` (3/3).

## HC-47 helper checks, version 2 (2026-10-17, independently accepted at d6bfb54)

**Current independent disposition: HC-47's check-logic correction is closed.** The actual regression script passes
149 expected results with child process launches refused. All eight old false accepts reject on v2, while saved
outcomes and real-log controls pass. All 51 evidence hashes and owner payloads are preserved. HC-48/49/50 remain
closed. The [acceptance](architecture/validation/hc-45-review-2026-10-17.md#7-hc-47-version-2-correction-acceptance-at-d6bfb54)
retains v2 live-path validation before future automated-gate reuse, not as a required run now. HC-45 optimization,
HC-07/full-program gates, HC-35 and the dated HC-11 scope are unchanged. No GUI, performance or full suite ran.


The [recheck](architecture/validation/hc-45-review-2026-10-17.md#6-hc-47-to-hc-50-correction-recheck-at-1e9433b) found
eight invalid records that HC-47's helper checks still accepted. Version 2 of the helpers, in
`D:/ENV/tmp/hc47b/helpers/`, keeps the runs and corrects the checks:
- **Measurements:** each must be present, not null and correctly typed, including both segment results, the publisher
  lists and both phases' incarnations. A probe that cannot tell now gives null.
- **Order:** the reconnect's log must attach again before any of the replacement's frames.

| Check (pure: no Viewer, no process) | Result |
| --- | --- |
| The review's eight records | Version 1 accepts all eight; version 2 rejects all eight |
| Self-tests | Demo: 47 negatives, each rejected for its own reason, and the valid control passes. Reconnect: 54 and 1 |
| Valid controls | Both saved run outcomes pass version 2. The order check passes the three real reconnect logs, and rejects each once its reattach is moved last |
| Probes | On captured `tasklist` output and under stubs, version 1 reads a failed query as no process and an access-denied segment as absent; version 2 reads both as null. A missing segment reads as absent |
| All | 149 results, all as expected |

Version 2's run path has not run against a Viewer, since no GUI run was in scope. The saved outcomes were measured with
version 1's probes. No full suite or performance scene ran.
The documentation checks pass: the planning checker (58 documents), the local-link audit (1,434 links in 113
files, none broken) and `ma_contract`, `architecture_boundary` and `sdk_guard_checker` (3/3).
The [HC-07 record](architecture/validation/hc-07-viewer-and-joint.md#version-2-checks-2026-10-17) and its
[summary](architecture/validation/hc-07-evidence.json) have the details.

## HC-47 to HC-50 corrections (2026-10-17, independently rechecked at 1e9433b)

**Historical independent disposition at `1e9433b`:** HC-48/49/50 are closed. HC-47's real measured reruns and summary corrections
are accepted, but its reusable checks still accept missing cleanup/identity observations and reattach after new
frames. Eight pure counterexamples reproduce the gaps; HC-47 stays open. The existing 15/14 helper self-tests pass
and omit those cases. Five GPU-timer CTest cases pass in 0.09 s. See [recheck](architecture/validation/hc-45-review-2026-10-17.md#6-hc-47-to-hc-50-correction-recheck-at-1e9433b).
No GUI, benchmark, build or full suite was repeated; HC-45 optimization stays deferred. The author's following
handoff and dated results remain preserved, qualified by this independent disposition.


The findings of the [HC-07](architecture/validation/hc-07-review-2026-10-17.md) and
[HC-45](architecture/validation/hc-45-review-2026-10-17.md) reviews are corrected. HC-45 stays open, its optimization
deferred; no performance scene was rerun.

| Finding | Correction | Check |
| --- | --- | --- |
| HC-47: the HC-07 summary gave the demo's exit and cleanup, and the staged data's match, as constants; the reconnect helper asserted nothing | Fail-closed helpers measure and assert the demo's exit, publisher, segment cleanup and frame, and the reconnect's published identities, log order, frames and cleanup. The summary reads saved outcomes; the original demo run's unrecorded exit and cleanup are now null | 14 and 13 negative controls each fail, as they must; one run of each passes on the current Release Viewer; the staged data is still HC-11's |
| HC-48: an unqualified "no regression" | Narrowed: the same three scenes fail before the migration; the current Viewer's strike minima are 1.4-1.5 fps lower; neither a regression nor equivalence is established | Documentation |
| HC-49: a GPU gap bridged a frame that was not read | `GpuTimer` measures a gap only between frames read one after the other, reports `n/a` otherwise and counts the unread frames | The review's probe gives `n/a` (was 7 ms); five new `[gpu-timer]` cases; related tests 74/74 Release, 6/6 headless |
| HC-50: separately selected frame statistics joined, and hypotheses stated as causes | The slow-frame table separates its four selections and labels the leads as hypotheses; the Viewer guide says what a gap can and cannot show | Documentation |

`tests/CMakeLists.txt` changed, so the selector plans both presets' full suites; as directed, they did not run and stay
pending. The Release inventory is now 785 tests. Four staged Release artifacts (the Viewer, the Vision DLL twice and
`_vision.pyd`) differ from the HC-11-tested ones; HC-11 stays accepted for its frozen source.
The documentation checks pass: the planning checker (58 documents), the local-link audit (1,418 links in 113
files, none broken) and `ma_contract`, `architecture_boundary` and `sdk_guard_checker` (3/3).
The [HC-45 record](architecture/validation/hc-45-performance-comparison.md#5-the-reviews-corrections-2026-10-17) and the
[HC-07 record](architecture/validation/hc-07-viewer-and-joint.md#hc-47-correction-2026-10-17) have the details.

## HC-45 performance comparison (2026-10-17, measurement subset reviewed at 0a635d9)

**Current independent disposition:** the [review](architecture/validation/hc-45-review-2026-10-17.md) accepts the
raw A/B measurements and input/hash checks, not the unconditional "no regression" or all causal assertions in the
author handoff below. Current strike minima are 1.4-1.5 fps lower in both pairs; equivalence and migration causality
remain unresolved (HC-48). Some largest-gap statistics belong to different frames, and unmarked intervals alone
do not identify Flow or uploads (HC-50). A missing-query probe also reproduces an inflated gap, not observed in
these runs (HC-49, P3/nonblocking). HC-45 and the unchanged HC-47 stay open. The saved 68/68 renderer run is targeted
author evidence; HC-11 remains accepted for its older frozen source. No GUI, benchmark or full suite was repeated.

The following table and cause list retain the author's reported conclusions, qualified by that review.


The [HC-45 record](architecture/validation/hc-45-performance-comparison.md) has the details. HC-45 stays open: by the
user's decision, no performance change was made.

| Check | Result |
| --- | --- |
| Idle host | CPU 1-6 %, GPU 0-1 % before each run |
| Current Viewer against `7948dc4`'s, from before the migration, on the same scenes, publishers, recordings, assets and settings (A B A B) | Both fail fleet (two ~17.7 ms frames), strike (lowest second 144-147 fps at the impact) and hit (5-12 frames over 12.5 ms), and both pass reheat. Two rounds establish neither a regression nor equivalence: the current Viewer's strike minima are 1.4-1.5 fps lower (HC-48) |
| New `--stats` line `gpu worst` (each second's slowest GPU frame and the GPU's gaps); the related Release tests | 68/68; after the HC-49 fix, 74/74, and 6/6 headless |

Hypotheses, not demonstrated causes (HC-50): GPU work or presentation pacing in fleet's long gaps (tile uploads, for
one), a full cloud march in hit, NVIDIA Flow's solver sharing the GPU in the fire's aftermath, and the fire's shading
and breakup pieces within the strike's pass groups at the impact.

## HC-07 Viewer and joint verification (2026-10-17, diagnostic subset accepted at 465b7af; HC-07 open)

The [HC-07 record](architecture/validation/hc-07-viewer-and-joint.md) has the details. HC-07 stays open.

| Case | Result |
| --- | --- |
| Live fullscreen strike, replay frames, demo, reconnection to a replaced world | Passed at 3840 x 2160 on the HC-11-tested binaries |
| Demo pause, step, time factor and quit through the window's key input | 15/15 |
| 4K performance gate (160 fps), two runs | **Failed** for fleet, strike and hit; reheat passed (HC-45) |
| Combat joint cases, combat Viewer run, seed/aspect matrix | **Not run:** their prerequisites are not supplied (HC-06) |

The [independent review](architecture/validation/hc-07-review-2026-10-17.md) accepts the diagnostic evidence subset:
native event/readback consistency, sampled images, 15 programmatic keyboard/setup/lifecycle checks and observed
same-process World replacement. It confirms all 20 evidence hashes, HC-11 artifact/data continuity and owner-edit
preservation. All eight raw performance streams reproduce the reported failures; migration regression remains
unresolved on the loaded machine/different hit workload. HC-45, HC-06/HC-02 and remaining mouse/replay/resize
coverage keep HC-07 open; a human-operated session is not claimed.

HC-46's --no-gui panels remain a pre-existing nonblocking issue. New HC-47 records helper limits: standalone-demo
exit/cleanup fields are author observations assigned by the summary script, and reconnect output needs direct
log/image checks rather than its exit alone. The separate control run does measure cleanup. These do not establish
a current Viewer failure or require another full suite. Other self-reported harness/digest/crop fixes and HC-35/44
limits are retained. No GUI, benchmark, build or full suite was repeated in review; only document fast checks run.
No files were staged, committed or pushed. Complete HC-07/final-program acceptance remains pending.

## HC-11 final regression (2026-10-17, independently accepted at 66dc43d)

Both required full suites ran once on one frozen, fingerprinted source snapshot, and both passed. The
[HC-11 record](architecture/validation/hc-11-final-regression.md) has the details.

| Verification | Result |
| --- | --- |
| Preconditions | Review findings closed (HC-38 to HC-43, HC-20); related fast checks 29/29 headless and 35/35 Release |
| Snapshot | HEAD `f1bb879` plus 58 differing paths, digest `e26241d67a879d4e`; both build trees fingerprinted |
| `ucrt64-headless` full suite | 717/717 passed, 1,123 s |
| `ucrt64-release` full suite | 780/780 passed, 1,138 s; the renderer tests ran |
| Snapshot after each run | Unchanged |

Pending (HC-07): the fullscreen Viewer scenarios, manual controls, the 4K performance gate and joint acceptance.

The [independent review](architecture/validation/hc-11-review-2026-10-17.md) closes HC-11. Saved inventory names,
JUnit and raw Start/completion entries match exactly: 717 headless and 780 Release, each run once, all CTest entries
passed. No CTest entry skipped or went unrun. Headless has three expected internal optional-Vision unittest skips;
Release executes and passes their counterparts. All 63 renderer entries pass, including actual 3840 x 2160 Viewer
presented-frame checks. Logged wall times are 1,123.38 s and 1,137.50 s.

Fingerprint/log hashes and declared post-run documentation overlays check correctly; original owner payloads are
preserved. HC-44 records the nonblocking scope limit: staged product artifacts are fingerprinted, but not every
native test executable, plugin, staged Python file or complete CTest command/property. Current test DLLs match the
captured SDK DLLs; no changed test input was demonstrated. Future helper reuse must extend any complete-input
claim and apply exclusions in tracked Git queries before names return. No additional full run is needed for this
qualification. Incremental-build/Debug limits, the corrected timeout estimate and pending HC-35 disposition remain
recorded. No suite, native build or GUI was repeated during review. HC-07 and complete final-program acceptance
remain pending; no files were staged, committed or pushed.

## ARCH-10 HC-38 to HC-43 correction (2026-10-17, independently accepted at f1bb879)

Corrects the six items of the ARCH-10 review; section 11 of the
[ARCH-10 record](architecture/validation/arch-10-final-acceptance.md) has the details.

- **Configured-graph gate:**
  - SYSTEM includes no longer bypass the ownership checks (HC-38);
  - the reply must name the requested build, and a disabled branch's modules must be absent (HC-42);
  - it needs CMake 4.2 or later (HC-43, the user's decision). Native builds keep CMake 3.25, and with an older CMake
    the gate fails with an actionable diagnostic, leaving its acceptance pending.
- **Test selection:**
  - every CMake file both configures read plans and escalates both presets at any depth, while render-only CMake
    files stay on Release (HC-39, completing HC-20);
  - the architecture gates are required on each preset (HC-40).
- **Provenance:** a verifiable source manifest against a stated base replaces the stale one (HC-41). Both inventories
  hold 67 Python SDK tests.

| Verification | Result |
| --- | --- |
| Related tests, after a build of both presets | Headless 29/29, Release 35/35 |
| Checker suites | Configured 37, selector 101, architecture 144 |

No full suite or GUI scenario ran.

The [independent correction recheck](architecture/validation/arch-10-review-2026-10-17.md#9-hc-38-to-hc-43-correction-acceptance-at-f1bb879)
closes HC-38 to HC-43 and HC-20 at `f1bb879` (fix `872f561`, provenance-only `f1bb879`). All original-hole probes
now behave correctly. Current exact gates pass 3/3 headless (17.50 s) and 2/2 Release (11.63 s). Before review
edits, all 13 committed-input and 58 working-path hashes match, with the required package-input set complete;
17/72 binaries, both data digests and consumer manifests match. The committed manifest remains dated source
evidence; later seven-path review prose is an explicit documentation overlay, not a newly captured tree.

The scratch verifier is acceptable for that dated evidence, with its expected-set/artifact and future traversal
limits recorded under HC-41/HC-35. Other owners' payloads and corrected development slips are reconciled. No new
blocking finding remains in this correction. Full suites (HC-11), current fullscreen/manual/performance and joint
gates (HC-07) remain pending: this is correction/structural acceptance, not complete ARCH-10/final-program
acceptance. No native configure/build, GUI, package gate or full suite was repeated; nothing was staged, committed
or pushed, and no pending run is authorized.

## Architecture ARCH-10 final three-domain acceptance (2026-10-17, historical subset review at 197a059)

This historical entry retains the six findings at `197a059`; the correction acceptance above supersedes their open status.

The tenth and last package of the architecture roadmap. The
[ARCH-10 record](architecture/validation/arch-10-final-acceptance.md) has the details. It reports migration progress: the
full suites (HC-11) and the Viewer and joint gates (HC-07) are pending, so the three-domain architecture is not yet
declared complete.

- **Configured build graph:** each preset's own CMake File API code model is now held to the source graph
  (`architecture_configured`; its checker's cases, controls included, are now 37). `ucrt64-headless` configures 20 modules and 67 links, the
  renderer modules absent with the renderer off; `ucrt64-release` configures all 28 modules and all 97 source edges.
- **No exception left:** the policy lists no module, public, Python or layout exception. The launchers'
  implementation is the declared `tools/launch` category (HC-25).
- **Test selection:** an escalation applies to the presets its own path plans (HC-19). Shared build inputs plan and
  escalate both presets (HC-20). The package root's eager imports stay a dependency, by decision (HC-04).
- **Planning graph:** it uses the policy's module names and directories, and its checker enforces them (HC-24).
- **Records:** the final baseline and the provenance (toolchain, GPU, inventories, artifact and data hashes) are in
  `docs/architecture/validation/`.

| Verification | Result |
| --- | --- |
| Source, configured (both presets), Python and planning graphs | No unknown owner, forbidden edge or cycle |
| Related tests (architecture, documentation, selector) | Headless 29/29, Release 35/35 |
| Compatibility and installed consumers (C ABI, SDK boundary, packages, launchers) | Headless 7/7, Release 7/7 |

The full suites (717 headless and 780 Release tests) and the GUI scenarios did not run.

The [independent review](architecture/validation/arch-10-review-2026-10-17.md) accepts HC-19's bounded selection,
HC-24's aligned planning graph, HC-25's launch category, HC-04's retained dependency rule and HC-37's documented
application-source tests. **Six P2 items block complete ARCH-10 acceptance:** SYSTEM includes bypass ownership
(HC-38); nested shared CMake files omit Release, leaving HC-20 open (HC-39); configured gates can be unregistered
without a selector error (HC-40); source provenance is stale/incomplete (HC-41); build identity/disabled branches
are unchecked (HC-42); and the declared CMake support contract conflicts with the new mandatory gate (HC-43).

Current exact independent checks pass 5/5 headless (35.82 s), 2/2 Release (11.57 s); bounded reply/plan probes
demonstrate the gaps despite those passes. Both inventories contain 67 Python SDK tests, and the configured
checker has 27 total cases including controls. The table above retains the author's dated evidence. Source
provenance needs correction even though the independently checked 17/72 artifact hashes match current binaries.
The complete handoff, including extra Release coverage, fixed capture/helper slips, other owners' preservation
and pending HC-35 disposition, is reconciled in the review and carryover register. No native configure/build,
consumer rebuild, GUI or full suite was repeated; nothing was staged, committed or pushed. Stop for correction
and independent recheck; HC-07/HC-11 retain their separate gates.

## HC-33 authority registration (2026-10-17, independently accepted at 6bb79cc; ARCH-09 complete)

Completes ARCH-09's authority gate, which the independent review at `4d7a9be` left open (HC-33). The
[ARCH-09 record](architecture/validation/arch-09-architecture-authority.md#10-hc-33-correction-2026-10-17) has the
details. ARCH-10 has not started.

- **Registered in place:** three architecture documents outside `docs/architecture` now have a register row and a
  direct entry in the architecture index, each with a category, owner and status:
  - ADR-26, the control architecture: current authority, canonical at its path;
  - ADR-27, rotorcraft: a retained domain reference;
  - the 2026-10-11 build/run and installed-SDK packaging plan: historical evidence.
- **Bodies:** none moved or changed.

| Verification | Result |
| --- | --- |
| Planning checker; local Markdown links in the repository | Accepted (50 documents, 25 register rows); 1,303 links, none broken |
| Related documentation tests | Headless 3/3 |

No native build or full suite ran (HC-11).

The [final independent review](architecture/validation/arch-09-review-2026-10-17.md#7-final-hc-33-and-arch-09-acceptance-at-6bb79cc)
closes HC-33 and accepts ARCH-09 at main `6bb79cc` plus the inspected uncommitted planning/index package. Three body
hashes match their before snapshots, the previous 22 register rows are unchanged and shared reviewer sections are
preserved. ADR-27 remains in force for rotorcraft. Exact documentation gates pass 3/3 (3.10 s); the pre-review
scoped link audit finds 100 files/1,302 local links with no errors, separate from the author's table above. Final
documentation results are recorded in the review. HC-34's approved deferral, HC-35's pending human disposition,
HC-36's scheduled maintenance and the original relocation's evidence limits remain. No native build, Release rerun,
GUI or full suite ran; no files were staged, committed or pushed. ARCH-10 has not started.

## Architecture ARCH-09 architecture authority relocated (2026-10-17, initial subset review at 4d7a9be)

This historical entry retains the then-open HC-33 finding; the `6bb79cc` acceptance above supersedes that status.

The ninth package of the architecture roadmap. The record is
`docs/architecture/validation/arch-09-architecture-authority.md`. ARCH-10 has not started.

- **Relocated:** the registered architecture documents moved once into `docs/architecture`, with their history:
  - the platform baseline (formerly `docs/FlightSim_System_Architecture_and_Design.md`), the agent boundary and the
    simulation interface boundaries into `design/`;
  - ADR-30 mission systems, the Vehicle Interface, flight autonomy and the native engagement design into
    `modules/simulation/`;
  - the A1-A6 maintenance designs and plans into `migration/history/`.
- **Redirects:** the old paths of the first five keep a redirect, because code comments and generated data still name
  them. Every Markdown link follows the move.
- **Deferred:** the MA training design, plan and allocation stay in place until the M8 handoff.
- **Index:** every registered document has a category, owner and status in the architecture index.

| Verification | Result |
| --- | --- |
| Local Markdown links in the repository; planning checker | 1,278 links, none broken; 49 documents reachable from the index |
| Related tests (documentation, SDK principals, MA contract) | Headless 6/6, Release 6/6 |

Independent review accepts the delivered relocation subset but leaves **HC-33 (P2)** open: ADR-26, ADR-27 and the
build/run packaging plan need register/index entries identifying category, owner and status. Their bodies can stay
in place; a pre-ARCH-10 backlog note does not satisfy ARCH-09's authority gate. See the
[review](architecture/validation/arch-09-review-2026-10-17.md).

Current exact checks pass 5/5 headless (5.86 s), Release SDK boundary 1/1 (2.61 s). A separate scoped pre-review
audit finds 99 Markdown files/1,279 local links with no missing paths/anchors. Committed non-link text and 901 link
pairs check cleanly; exact pre-move uncommitted payload identity is qualified as author-reported. The table above
retains author evidence. HC-34's approved deferral, HC-35's access-boundary incident and HC-36's comment-reference
maintenance remain recorded. No native build, GUI run or full suite ran (HC-11). ARCH-10 has not started.

## HC-32 timer-handle correction (2026-10-17, independently accepted at dd7dc9f; ARCH-08 complete)

Corrects the leak the ARCH-08 recheck at `1dffece` found; the ARCH-08 record's section 17 has the details.

- **HC-32:** `platform::sleepUntil()`'s per-thread Windows timer is now owned by a thread-local object that closes it as
  its thread ends. A thread that slept no longer leaves a handle behind, including each simulation thread the demo
  publisher starts at a hold. The timer's behavior is unchanged.

| Verification | Result |
| --- | --- |
| New regressions on the unchanged code; after the fix | 30 threads that slept: 115 to 145 handles, then steady. 30 real holds and resumes: 122 to 152, then 116 to 116 |
| Related tests | Release 12/12, with the demo publisher's parity, steps, lifecycle and schedules; headless gates 5/5; 5/5 repeats |

Independent recheck closes HC-32 and HC-16 and accepts ARCH-08 at `dd7dc9f`. The original actual-native repeated-hold
probe now keeps **89/89 handles over 30 cycles**, delta 0, versus the previous +30. Current exact headless checks
pass 3/3 (7.19 s), Release publisher checks 4/4 (18.47 s); the registered real-runner hold count is 127/127 in both.
The table above retains author evidence; the red run is headless and green coverage spans both presets.

The [final review](architecture/validation/arch-08-review-2026-10-17.md#8-final-hc-32-and-arch-08-acceptance-at-dd7dc9f)
and carryover register retain all closures, pending manual HC-07 gates and HC-24 to HC-27 follow-ups. HC-11's final
regression gate is unchanged. Only an ignored probe was compiled; no product build, GUI run or full suite was
repeated. ARCH-09 has not started and requires the next user-relayed assignment.

## HC-28, HC-30 and HC-31 demo publisher correction (2026-10-17, historical acceptance at 1dffece)

This historical entry retains the then-open HC-32 finding, which is closed by the dd7dc9f acceptance above.
It corrects the items the ARCH-08 recheck at `ecf58a3` left open; the ARCH-08 record's section 15 has the details.

- **HC-28:** each hold joins and restarts the runner's thread, so a step it was taking is published before any request
  is handed over. Every later step is a requested one; no timing is involved.
- **HC-30:** requests made while the demo runs, or pending through a resume, are taken at the next hold, one step each.
  The control block acknowledges the requests taken (`stepsTaken`, version 2).
- **HC-31:** the `demo publisher` selector scope requires its publisher tests on Release, and its schedules, probe and
  contract tests on both presets. A plan on an inventory without them fails before any test runs.

| Verification | Result |
| --- | --- |
| Schedules against a model of the runner, including the review's delayed-work case and 2,000 random schedules; mutations | Every request is one requested step; removing the join reproduces the review's failure |
| Real runner in-process; process tests on Release | Exact step counts after each hold; the publisher cases pass 5/5 when repeated |
| Selector | New cases fail on HEAD's selector (22 sub-tests), then all 82 pass; targeted plan: headless 9/9, Release 72/72 |

Independent recheck closes HC-28, HC-30 and HC-31. Current exact headless gates pass 5/5 (15.07 s), Release
6/6 (23.34 s); all six substituted-Release missing-coverage plans reject with exit 3 and six real-Release controls
pass. Delayed-work/retention schedules, real-runner exact counts and process single-step/parity controls pass.

New **HC-32 (P2)** blocks complete ARCH-08: each joined hold recreates the sim thread, whose Windows waitable-timer
handle has no thread-exit cleanup. A real simulation probe records 92 to 122 handles after 30 pause/resume cycles;
the same native runner with a persistent-thread hold stays 89/89. HC-29's child-startup handle fix remains closed.
The [current review](architecture/validation/arch-08-review-2026-10-17.md#7-correction-recheck-at-1dffece) and register
record the source, regression and closure conditions.

The author's pause-latency claim is qualified: a join waits for work, pacing and scheduling, with no hard one-period
bound. Approximate process pause counts and corrected floor waits are retained; manual keys remain HC-07. The
table above is author evidence. No product build, GUI run or full suite was repeated (HC-11). ARCH-09 has not started.

## HC-28 and HC-29 demo publisher correction (2026-10-17, historical recheck at ecf58a3)

This is the historical ecf58a3 recheck; the 1dffece acceptance and HC-32 finding above supersede its remaining-item status.
It corrects the two defects of the ARCH-08 review; the ARCH-08 record's section 13 has the details.

- **HC-28, submitted correction:** the demo publisher takes single-step requests one at a time while held: 20
  requests made at once are 20 steps, the in-process demo's to the bit. A resume drops the requests not yet taken.
- **HC-29:** the Viewer's demo link closes the publisher's process handle whatever the child's state, including after a
  failed start.

| Verification | Result |
| --- | --- |
| New regressions on the unchanged code; after the fix | `demo_publisher_steps` and `demo_publisher_lifecycle` fail (1 step for 20 requests; 3 leaked handles); then pass, 5/5 each when repeated |
| Selector's targeted plan | Headless 8/8; Release 71/71, every renderer test included |

Independent recheck closes **HC-29**: failed-start handles remain 69/69 in the original real process probe, and the
registered lifecycle control is also stable (124/124). The original burst now passes 20/20, with a 3/3 sequential
control. **HC-28 remains open**: the 100 ms/1.5-period quiet heuristic can mistake delayed old work for a requested
step's completion. A controlled-interleaving model completes one requested step for two requests; the settled
2/2 control passes. This is model evidence, not an executed production timing failure.

**HC-30's running/resume cancellation is not accepted** under the preservation requirement. **HC-31** records the
new scope's false pass when Release has no publisher tests: six plan-only negatives return 0, while six real-Release
controls select all three cases. Restore request retention and explicit required coverage, and tighten the
post-resume test to check the exact single-step time delta.

Current exact gates pass 5/5 Release (22.78 s) and 3/3 headless (10.50 s). The table above is author evidence.
The [current review](architecture/validation/arch-08-review-2026-10-17.md#6-correction-recheck-at-ecf58a3) and carryover
register retain all findings, author limits and closure conditions. No product rebuild, GUI run or full suite was
repeated (HC-11). Complete ARCH-08 remains blocked; ARCH-09 has not started.

## Architecture ARCH-08 applications, tests, examples and packaging (2026-10-17, initial subset review at 8c8bd8d)

The eighth package of the architecture roadmap. The record is
`docs/architecture/validation/arch-08-applications-tests-and-packaging.md`, with its dated baseline and include
environments. ARCH-09 has not started.

- **Applications:** `src/applications` holds the headless runner, the Viewer, the demo and the Python testbench
  (moved from `testbench`).
  - `flightsim-viewer --demo` launches the demo publisher `flightsim-demo`, a process of its own. It attaches to its
    world read-only and drives it through the demo control block (HC-16).
  - The Viewer takes the control levels' names from the world-stream contract (HC-17.2).
  - No shared `src` include root remains (HC-14).
- **Tests, examples and tools:** 609 files moved into categories:
  - tests: contracts, simulation, training, visualization, compatibility and integration;
  - examples: simulation, training and visualization;
  - tools: models, data and validation, beside architecture and launch.

  Existing CTest names/labels, executables, launcher commands and package layouts are preserved, with the new
  publisher executable and control/include/demo tests added. The architecture gate holds the
  categories, with `tools/launch` as its one exception (HC-25).

| Verification | Result |
| --- | --- |
| Builds (headless, Release), warnings as errors | 0 warnings |
| Object identity against ARCH-07 | Every library and application object unchanged but the Viewer's entry point. Moved tests differ only by their embedded path, or by reviewed edits |
| Frozen-baseline compare; Python identity | 19/0, exports and layouts byte-identical; 494 and 501 names, 0 differ |
| Frozen consumers on the installed SDK and package; installed provenance | 5 and 5 exit 0; no installed file names the checkout |
| Demo | 240/240 steps identical to the in-process demo; the GUI demo runs on the publisher and leaves no process |
| Related fast tests | Headless 624/627, then the 3 fixed 3/3; Release 688/688 |
| Architecture gate; fixtures; planning checker | Accepted (layout: 598 files in 13 categories); 141; accepted |

The initial `8c8bd8d` review below is historical; the `ecf58a3` recheck above supersedes its defect status.
It accepts the migration subset, HC-14 and HC-17.2, but complete ARCH-08/HC-16 acceptance at that revision remains
blocked by **HC-28 (P2)**: 20 queued demo single-step requests produce only one step; the native boolean latch
collapses the increments. Three sequential requests still produce three steps. **HC-29 (P3)** separately records
three process handles leaked by three children exiting before startup completes. The current Viewer exits on that
failure, limiting the immediate impact. Both defects and closure requirements are in the
[independent review](architecture/validation/arch-08-review-2026-10-17.md) and carryover register.

Initial independent checks pass: 6/6 layout fixtures, 8/8 exact headless gates (43.86 s), and Release
`include_view_viewer`/`demo_publisher` 2/2 (14.74 s). The latter compares separately acknowledged steps and misses
queued-request loss. The table above retains the author's broader evidence, not new independent run totals.
HC-25 to HC-27 remain assigned. Image timing is a plausible explanation for the capture differences, not proven
causation; manual demo keys and wider visual/performance gates remain pending under HC-07. No product rebuild,
GUI run or full suite was repeated (HC-11). ARCH-09 has not started.

## HC-21 P056 and HC-23 (2026-10-17, independently accepted at a59b46f)

Completes ARCH-07's P056 and resolves HC-23; the ARCH-07 record's section 13 has the details.

- **P056:** `fsim.isolation`'s codec is `fsim._adapters.codec`, and its actor-side proxies with the actor process's loop
  are `fsim._adapters.actor`. Neither imports a public module. `fsim.isolation` keeps its Range-side hosts and checks,
  and its public names keep it as their owner. The other owner's uncommitted edits to the module stay uncommitted and
  in place.
- **HC-23:** the native `training_vision` reservation waits for VIS-F and stays planned. The gate accepts a module
  plan's package as a planned phase.

| Verification | Result |
| --- | --- |
| Gate; fixtures | Accepted, no Python cycle; 135 |
| Python identity, both presets | 0 differ |
| Frozen-baseline compare; frozen consumers on the installed package | 19/0; 5/5 |
| Related fast tests | Headless 22/22, then 26/26; Release 6/6 |

No full suite ran (HC-11).

**Independent acceptance at `a59b46f`.** HC-21/P056 and HC-23 are closed, completing ARCH-07. The extraction keeps
Range checks/hosts separate from actor proxies, preserves public owners and leaves no Python import cycle. Current
unstaged hunk payloads match the saved pre-change edits for isolation.py (4 hunks, 8 added/8 removed lines), the actor
fixture and check.py. The reserved native provider remains planned VIS-F; exception expiry rules remain roadmap-only.

Independent exact gates pass 5/5 headless (32.15 s), 2/2 Release (7.07 s), plus the planned-phase regression 1/1
(0.760 s). No product rebuild, full suite, GUI run or extra frozen-consumer matrix was repeated. HC-24 retains the
planning/policy graph reconciliation before ARCH-10, and other open carryovers remain assigned. See the
[final review](architecture/validation/arch-07-review-2026-10-17.md#6-final-hc-21-and-hc-23-acceptance-at-a59b46f).
ARCH-08 has not started and awaits its next user-relayed assignment.

## Architecture ARCH-07 SDK assembly and Python import cleanup (2026-10-17, completed at a59b46f)

The seventh package of the architecture roadmap. The record is
`docs/architecture/validation/arch-07-sdk-and-python.md`, with its dated baseline and include environments. ARCH-08
has not started.

- **SDK assembly:** `src/adapters/sdk`:
  - `cpp/` holds the C++ compatibility facade: the VecEnv pimpl and `applyScenario`'s delegation (HC-15);
  - `c/` holds the C ABI adapters and their private headers. `fsim.cpp` was split between the two.

  The assembly compiles with its own headers and its linked modules' views, no longer the `src` root.
- **Extension modules:** `fsim._native` is in `src/adapters/sdk/python` and `fsim._vision` in
  `src/adapters/vision/python`. Their shared `fsim_py.h` and stable-ABI settings are `fsim_python_abi`, and CPython is
  the imported target `cpython::abi3`.
- **Python:** the implementation behind the public modules is in `fsim._training`, `fsim._simulation` (shared records,
  agent and referee factories), `fsim._visualization` (cameras) and `fsim._contracts`. Public names keep their owners.
  Both deferred import cycles are removed, and the camera core has no VecEnv: `fsim.vision` composes `VisionBatch`.
- **Public headers:** `fsim/fsim_vecenv_handle.h` holds the C handle `VecEnv.h` shares with the C ABI. The last public
  exception is removed; `VecEnv.h` no longer includes `fsim_c.h` (HC-22).
- **P056:** initially blocked at `ebd3a09` by uncommitted edits, then completed with those edits preserved and accepted
  at `a59b46f` (HC-21, above).

| Verification | Result |
| --- | --- |
| Builds (headless, Release), warnings as errors | 0 warnings |
| Object identity against `74efb49` | All unchanged (20 and 21 moved), except the split `fsim.cpp`. Function by function it differs only on three throw paths, which call `fsim_last_error()` out of line |
| Frozen-baseline compare; exports and layouts against the pre-change capture | 19/0; byte-identical |
| Python public identity, both presets | 494 and 501 names, 0 differ |
| Frozen C++/C99/Python consumers on the installed SDK, and on the installed package | 5 and 5 exit 0 |
| Related fast tests | Headless 621/622 with the corrected SDK probe, then 5/5 rerun; Release 682/682 |
| Architecture gate; fixtures; selector tests; planning checker | Accepted (28 modules, no Python cycle, no public exception); 134; 74; accepted |

No full suite ran (HC-11).

**Independent review at `ebd3a09` (2026-10-17).** The delivered SDK/Python changes pass review without a new
behavioral or ABI finding. HC-08, HC-15 and HC-17.4 are accepted. HC-22's narrower source-include contract is explicitly
accepted: mixed C/C++ source includes `fsim/fsim_c.h`; the old/current/explicit-include syntax probe gives pass/fail/pass.
That is a documented source change, not a claim that all old source compiles unchanged.

Independent exact checks pass 10/10 headless (43.21 s), 3/3 Release (6.73 s) and the Python training module 1/1
(10.01 s). No product rebuild, full suite or GUI run was repeated. The handoff's test-scope statement is corrected:
26 headless and 28 Release hangar cases did run; only the remaining long cases were excluded.

At that subset review, full ARCH-07 completion still required P056/HC-21 and a recorded file handoff; HC-23 retained
the stale native image-provider phase. Both are closed by the `a59b46f` acceptance above. The native provider remains
separate future VIS-F work, not missing Python VisionBatch composition. Other open carryovers remain assigned. See the
[independent review](architecture/validation/arch-07-review-2026-10-17.md). ARCH-08 has not started.

## HC-13 shared renderer scope (2026-10-16, independently accepted at 74efb49)

The `5f8c139` recheck's last P2: the shared `render, vision and viewer` scope (public Vision header, Python wrapper,
assets) asked for the `render` label on Release but did not require it, so generic tests passed an inventory without
renderer tests. The ARCH-06 record's section 12 has the details.

- **Requirement:** any `release` scope selecting the `render` label (render-only or shared), or the compile-database
  evidence, makes the Release plan require and select every renderer test; generic Release scopes are unchanged.
- **Headless:** `render_only` still alone decides routing; the shared paths keep their headless selection.
- **Regressions:** shader, header and wrapper negatives over tiers, mixed escalation and run lifecycles; valid,
  post-build and generic-scope controls; the recheck's probe on the real headless inventory.

| Verification | Result |
| --- | --- |
| The recheck's probe, real headless inventory as Release | HEAD: ten plans exit 0, two runs start their runners; corrected: all twelve exit 3, nothing run |
| Real Release control | 69 of 769 targeted with all 59 render tests; headless 10 |
| `testing_scope_checker`, both presets | 74/74 and 74/74 |

No product source changed and no full suite ran (HC-11).

**Independent acceptance at `74efb49`.** HC-13 is closed and ARCH-06 is accepted. The prior shared-scope fixtures
now reject all nine path/tier plans, both run lifecycles and all three mixed plans when Release lacks renderer tests.
Valid controls select all 59 render tests (69 of 769 Release tests targeted) and preserve 10 headless tests. Generic
SDK Release scopes still pass without a renderer requirement. The two registered selector gates pass 74/74 cases
each with no skips (7.16 s headless, 7.08 s Release). See the
[final review](architecture/validation/arch-06-review-2026-10-16.md#9-final-hc-13-acceptance-at-74efb49).
No product build, renderer rerun, full suite or GUI job was executed. HC-19/20 and all other open carryovers remain
assigned. ARCH-07 has not started and awaits the next user-relayed assignment.

## HC-13 renderer-coverage requirement (2026-10-16, rechecked at 5f8c139; shared-scope P2 remains)

The `9e66811` recheck's remaining P2: a renderer change's `ucrt64-release` plan passed on an inventory without renderer
tests, through the render scope's generic names. The ARCH-06 record's section 11 has the details.

- **Requirement:** a path only the renderer builds makes the Release plan select every `render`-labelled test; an
  inventory without one is a `no-renderer-coverage` error in every tier, for rules and compile-database evidence alike.
- **Lifecycle:** checked on the inventory listed after any build, before any runner starts (exit 3).
- **Regressions:** a realistic negative fixture (`sdk_boundary` and the Python Vision tests, no renderer test) over
  tiers, mixed escalation, evidence, plan-only and run lifecycles; controls for the post-build refresh and a valid
  inventory; the review's probe on the real headless inventory.

| Verification | Result |
| --- | --- |
| The author's probe, real headless inventory as Release | Old HEAD: four plans exit 0; two no-op runs start their runner and exit 4 (`ran-other-tests`). Corrected: all six exit 3 before any runner |
| Real Release control | 64 of 769 targeted, all 59 render tests |
| `testing_scope_checker`, both presets | 69/69 and 69/69 |

No product source changed and no full suite ran (HC-11).

**Independent recheck at `5f8c139`.** The prior review's unchanged fixtures now reject all six invalid source-path
scenarios with `no-renderer-coverage` (exit 3) before any runner starts; the genuine Release control still selects
64 of 769, including all 59 render tests. The selector gates pass 69/69 cases each without skips (5.91 s and 5.76 s).

One HC-13 P2 remains: the existing shared renderer scope for the Vision public header/wrapper and assets bypasses
the new check because it lacks `render_only`. With the real headless inventory supplied as Release, shader/header/
wrapper plans still return 0 with no renderer tests, in all tiers; shader lifecycles with and without stubbed builds
also return 0. Required renderer coverage must be independent of render-only routing, while retaining headless
coverage for these shared paths. See the
[current review](architecture/validation/arch-06-review-2026-10-16.md#8-hc-13-recheck-at-5f8c139).
No product build, render rerun, full suite or GUI job was executed. HC-19/20 and all other carryovers remain assigned;
ARCH-06 is not fully accepted and ARCH-07 has not started.

## HC-13 Release selection for renderer changes (2026-10-16, rechecked at 9e66811; one P2 remains)

The ARCH-06 review's P2: a scene, UI or Flow change was planned on `ucrt64-headless` alone, which does not compile it,
so its selection passed without the change being built or tested. The correction is in the test selector; the ARCH-06
record's section 10 has the details.

- **Render-only roots:** the `render-only roots` scope claims everything only the renderer builds, nested CMake files
  included. A change there plans `ucrt64-release` alone and selects the `render`-labelled tests, which are all 59 tests
  only the renderer builds, plus `sdk_boundary` and the Python Vision tests.
- **Compile-database evidence:** independently, any path the presets' compile databases show is compiled only in
  `ucrt64-release` plans that preset.
- **Fail-closed:** a missing Release inventory or a failed Release build is an error, not a headless pass.
- **Regressions:** pure plans, lifecycle and real-build consistency cases (`testing_scope_checker`, 62 cases). On the
  review's probe, HEAD's selector passes UI, scene and Flow changes on headless alone; the corrected one plans them on
  Release.

| Verification | Result |
| --- | --- |
| `testing_scope_checker`, both presets | 62/62 and 62/62 |
| Real inventories, planned only: UI, scene, Flow, nested CMake file, render backend | `ucrt64-release` alone, 64 of 769 tests |
| `render`-labelled tests on `ucrt64-release` | 59/59 |

No product source changed and no full suite ran (HC-11).

**Independent recheck at `9e66811`.** The original preset-routing gap is corrected, but HC-13 remains open:
a required Release inventory with no renderer tests can still pass via generic name matches. Supplying the real
710-test headless inventory as Release selects 5 generic tests for a UI change and returns 0; full/mixed plans
and stubbed run lifecycles also return 0. The genuine Release control selects 64 of 769, including 59 render tests.
The new negative fixture removes the fallback matches, so it misses this case. See the
[current review](architecture/validation/arch-06-review-2026-10-16.md#7-hc-13-correction-recheck-at-9e66811).

Independent selector gates pass on both presets (62 cases each, 5.19 s headless and 5.16 s Release), without a
product build, full suite or GUI rerun. The carryover register now separately assigns HC-19 (mixed changes can
expand both presets to full) and HC-20 (shared build-input Release policy; `--tier full` does not itself add Release).
ARCH-06 is not fully accepted and ARCH-07 has not started.

## HC-10 shared-memory padding (2026-10-16, independently accepted at 565ef3e)

The carryover register's HC-10 is verified and corrected; section 10 of the ARCH-02 record
(`docs/architecture/validation/arch-02-neutral-contracts.md`) has the details.
- **Measured:** a generated probe compiled every member's offset and size for each record the world publisher writes.
  Only `VehicleState` (bytes 391 and 604-607) and `MissionRangeDoppler` (bytes 52-55) have padding.
- **Confirmed:** a raw shared-memory regression publishes records with poisoned padding and maps the segment as a
  viewer does. On the unfixed publisher all 14 padding bytes failed: the caller's padding reached local readers.
- **Corrected:** the publisher zeroes those bytes inside its seqlock window. One shared padding definition in the layout
  contract serves both the publisher and the recording writer. Layouts, member values, publication semantics,
  recording bytes (frozen digest unchanged) and exports are unchanged.
- **Verification:** both builds with 0 warnings; targeted CTest headless 21/21 and Release 9/9; frozen-baseline
  compare 19/0. No full suite.
- **Independent acceptance:** headless `contracts` and `simulation_interface_boundary` passed 2/2 in 3.36 s
  (11 cases, 1,441 assertions), including raw segment bytes and the unchanged recording digest. Architecture and
  document checks pass; no build, full suite or GUI job was rerun.

## Architecture ARCH-01 ownership and policy baseline (2026-10-16, independently accepted at 7625529)

The first package of the architecture roadmap (`docs/architecture/migration/roadmap.md`, in the untracked planning
package) enforces source ownership and the
three-domain dependency policy on the current tree. No domain source moved. The
[ARCH-01 record](architecture/validation/arch-01-ownership-baseline.md) holds the details and the dated
[baseline](architecture/validation/arch-01-baseline.json) taken at `7948dc4`. The architecture planning package
under `docs/architecture` is otherwise untracked: only its ARCH-01 record and baseline are committed here.

- **Policy v2** (`tools/architecture/policy.json`): each native module has a domain, a kind (contract, implementation,
  final assembly, application) and its future destinations; 11 planned owners reserve theirs. The three current
  reverse edges are exact exceptions naming the package that removes them: `ipc -> sim` (ARCH-02), `world -> sim` and
  `ui -> sim` (ARCH-06).
- **Checker**: direction rules on links and includes; longest-prefix ownership with `duplicate-owner`,
  `planned-owner` and domain-root unowned files; `duplicate-source`; `unused-allowance`; stale exceptions; strict
  policy validation. `python_imports.py` checks the Python package: cycles with deferred edges (the two current ones
  are ARCH-07 exceptions), facade backedges from private packages, optional eager imports, unregistered dynamic
  imports and undeclared subpackages.
- **Baseline** (`tools/architecture/baseline.py`): the actual native link, include and external graphs, owners and
  hashes of 327 sources and 40 public headers, the Python imports, and the declared package outputs.
- **Configured-build reconciliation**: the CMake File API procedure for after the moves is defined in
  `tools/architecture/README.md`; nothing was configured.

| Verification | Result |
| --- | --- |
| `check.py` on the repository | Accepted; 19 modules, 367 files; 3 listed exceptions in use; Python 18 modules, 0 eager cycles |
| `test_check.py` | 90 cases passed (51 existing native, 37 new domain/ownership/Python, 2 baseline) |
| Planning document checker | Accepted; 12 documents, links valid |
| Targeted CTest tier (`scope.py --run`) | 5/5 passed in 11.59 s; no build, no full suite |

**Review correction (2026-10-16).** The independent review of `9b6b645`
(`docs/architecture/validation/arch-01-review-2026-10-16.md`) found five P2 issues. All are corrected, each with a
focused regression that fails on `9b6b645`:
1. Exact file claims may no longer override a reserved or foreign destination (`file-claim` input error).
2. Imported and aliased import functions are dynamic-import sites; other uses are unsupported forms.
3. Package-initializer edges join the eager closure, without inventing facade cycles.
4. A legacy Python exception must close its own cycle.
5. The baseline records every declared extension input and link: the helper-added `src/fsim_py.h` and the
   unresolved `${FSIM_PYTHON3_DLL}`, with hashes and branches.

The baseline was refreshed at `9b6b645`; source hashes are unchanged.

| Correction verification | Result |
| --- | --- |
| `test_check.py` | 102 cases passed (12 added) |
| `check.py` on the repository | Accepted; the same 3 exceptions and 2 legacy Python cycles |
| Targeted CTest tier (`scope.py --run`) | 5/5 passed in 13.68 s; no build, no full suite |

**Recheck correction (2026-10-16).** The recheck at `9e0ecc2` closed findings 3-5 and left two gaps; both are
closed now. Each focused regression fails on `9e0ecc2`.
- Path identity: ownership compares case-folded paths, so `src/Training/...` meets the reserved, foreign and
  domain-root rules. Only the policy's own spelling passes (`noncanonical-path`, input errors). The legacy shared
  claims are kept.
- Wildcard imports: a wildcard import from `importlib` or `builtins` is an unsupported dynamic-import form, refused
  even at a registered site.

The baseline was refreshed at `9e0ecc2`; only its HEAD and working-tree list changed.

| Recheck verification | Result |
| --- | --- |
| `test_check.py` | 110 cases passed (8 added; the 6 negative ones fail on `9e0ecc2`) |
| `check.py` on the repository; planning document checker | Accepted; accepted (13 documents) |
| Targeted CTest tier (`scope.py --run`) | 5/5 passed in 14.97 s; no build, no full suite |

ARCH-01 was independently accepted at `7625529`; ARCH-02 through ARCH-05's later acceptances are recorded above.
Pending: ARCH-06 onward and configured File API reconciliation for the source moves.

## MA training M8 correction and change-scoped testing (2026-10-16, awaiting independent review)

The independent review of `3802e7a` and the uncommitted test framework
(`docs/architecture/modules/training/reviews/2026-10-16-m8-3802e7a-test-scoping.md`) left two M8 items partial and
four selector findings open. Each correction has its own pure regression first:

1. **Python contracts.** A record may no longer gain fields - a record is unpacked by position, so a new shape is a new
   record type - and an added parameter's kind and default are read outside quotes and brackets: `(a, b=1, *, c: '=')`
   over `(a, b=1)` is refused, and so is an added `/`. A check on real functions confirms each admitted addition takes
   every old call and each refused one breaks one. All 2,326 frozen signatures classify; no frozen record changed.
   `ma_baseline_checker` has 17 cases.
2. **Installed data.** The expected runtime inventory is what the staging rules give for the flown F-16C and the
   stores (113 files), each required in both packages by hash. The Python consumer checks it before making any
   World, in its normal run and in its probes: a missing `f16c.xml`, a missing `Engines/f16c_engine0.xml` and a
   corrupted `f16c.xml` are refused (exit 4), each naming the installed path; with the presence check alone, the
   corrupted file is refused by the SDK (exit 3). The development resolver is unchanged.
3. **Selector, fail closed (T1).** An unclaimed path, an empty selection and no changes exit 3 with their reasons and
   paths (`--json`). A scope may add tests without claiming paths (`claims = false`), so an unimported `python/fsim`
   module stays unclaimed.
4. **Dependency closure (T2).** Every `python_sdk` test whose module imports a changed file - through modules, shared
   test fixtures and the scripts it runs - is selected, stress cases included. Test sources map to targets through
   `compile_commands.json`, including local headers and CMake-driven executables. Data files map through the sources
   that name them. Legacy `src/env` code escalates to the full suite; the mission episode owner keeps its own scope.
5. **Inventory lifecycle (T3).** The Python test glob is `CONFIGURE_DEPENDS`. With `--build`, `scope.py` builds first,
   lists each inventory afresh and resolves names to `-I` numbers just before running, then requires that exactly the
   selected tests ran (exit 4). Mocked lifecycles and a tiny independent CMake project show a module added after
   configuring being registered and selected by its new number.
6. **Excluded directories (T4).** Source discovery prunes `.codex` (and `.git`, `__pycache__`) before descending; a
   recording test shows no excluded directory is entered.

Measurement: a test's passing duration is kept apart from a failed or timed-out run's. The estimate is a labelled
lower bound: `RUN_SERIAL` tests are added, and the rest are packed by `PROCESSORS`. Acceptance commands now select by label
(`docs/development.md`, `docs/sdk/mission-training.md`): `python_sdk` is one CTest test per module, and the contention
cases of `mission_training` and `mission_c_abi` run as their `_stress` tests; `-L ma-training` still selects all of them.

| Current verification | Result |
| --- | --- |
| Pure tiers (`test_scope.py`, `test_baseline.py ContractTest`) | 43 and 10 cases passed, about 2 s |
| Targeted headless tier through `scope.py --run --build` (`testing_scope_checker`, `ma_baseline_checker`, `mission_package_consumer`) | 3/3 passed; 68 s wall with the build |
| Measurement of the uncommitted snapshot before this correction | full headless 690/690 in 1,121 s; Release `python_sdk`, `ma-training` and `testing` sets 90/91, `testing_scope_checker` failing on selector files being edited during that run |
| Release targeted tier (the same three tests, after a Release build with 0 warnings) | 3/3 passed in 55.66 s |
| Documentation checks (`ma_contract`, `ma_contract_checker`, `architecture_boundary`, `sdk_guard_checker`) | 4/4 passed |
| Full headless suite, run once on the frozen revision (19 files fingerprinted before and verified unchanged after) | 690/690 passed in 1227.65 s; build 0 warnings |

Pending as before: independent M8 generic acceptance; J5, J9, the combat parts of J3, J8 and J10; complete Viewer
acceptance; J6's speed resumption after an override. Logs: `D:/ENV/tmp/testing/logs/` (`r2`, `r3`, `final`).

The third maintenance pass includes bounded A1,
[A2 lifecycle/adapter](architecture/migration/history/2026-10-12-architecture-lifecycle-design.md) and
[A3 control/Mission](architecture/migration/history/2026-10-12-architecture-adapters-design.md) and
[A4 World/Scenario/Environment](architecture/migration/history/2026-10-12-architecture-world-adapters-design.md) and
[A5 VecEnv/Recording](architecture/migration/history/2026-10-12-architecture-batch-recording-design.md) and
[A6 store-binding slices](architecture/migration/history/2026-10-12-architecture-store-binding-design.md).
The remaining [architecture queue](architecture/migration/history/2026-10-11-architecture-maintenance-design.md#subsequent-work)
includes further World state-owner decomposition, a public-history retention contract, retained C World and Python core/type/buffer
ownership, finer control ownership, operational geometry, weapon observations, viewer/platform
boundaries and DLL export ownership. A2 retains map traversal,
controller mappings and post-removal history; it does not bound aggregate State storage or unanswered ended-strike
requests. These candidates require their own acceptance; architecture maintenance does not close a flight,
sensor or weapon-model milestone.

## Known workflow and reporting gaps

The first pass recorded these workflow gaps. The second pass repairs the first three; Python SDK availability remains
an environment-dependent condition. A1 makes architecture acceptance independent of SDK binding discovery.

| Workflow | Current behavior | Acceptance and limits |
| --- | --- | --- |
| Launcher bootstrap/configuration | Explicit `--preset` precedes `FSIM_PRESET`, then `ucrt64-headless`. Configure/build/run/test/dist and Testbench use the selected build. First build/dist configure automatically; help/where work before binaries exist. | `launcher_contract` exercises the real Windows batch entry, argument preservation, failures, first build and configuration isolation. Testbench viewer/profile regressions run inside `python_sdk`. |
| Independent SDK data contract | SDK installs stock JSBSim, designed aircraft/store models, cards, damage/pieces, notices and applicable vision resources. Exports describe the actual relocatable `bin` and `share/flightsim` layout. | `package_consumer` verifies complete runtime-file hashes, installed DLL locations, stock/custom/store flight and poisoned-XML rejection. The development resolver's source fallback remains; probes prove use of existing installed models. Vision resources are checked without GPU rendering. |
| Direct `dist` dependencies and consumers | `dist` builds all enabled installed targets, selects present components and removes inactive components' obsolete generated files. Only viewer maps are retained as reusable data. | `dist_components` builds a small independent fixture directly through dist, checks disabled-component cleanup, CMake exports and cleanup ownership. CTest/CI register both package gates. |
| Optional Python checks | Python discovery can return from `python/CMakeLists.txt` before registering Python, Hangar and `sdk_boundary` checks. | Check that required tests actually exist in the configured tree before interpreting a green CTest summary. |
| Native architecture checks | Three standard-library checks register independently of the Python SDK, using Python 3.11+ or `FSIM_CHECK_PYTHON`. | Repository imports and declaration policy, module checker fixtures and C guard scanner fixtures are exercised. Configure warns when no supported interpreter is available; that configuration has no architecture acceptance. |

## Cleanup decisions

- Removed the old `tactics.bvr` suite and its independent Python sensor/missile/kill-scoring implementation. The
  testbench no longer offers that scene. Native SDK encounter tests remain the engagement acceptance route.
- Removed the unused root `comp.spv`, three agent-process PNGs and seven unreferenced README/viewer screenshots.
  Referenced design/source photographs and dated control/performance evidence remain attached to their scope.
- Corrected strike/store capability descriptions to name the remaining calibrated weapon and launch-zone fidelity
  rather than claiming native guidance, seekers and fuzes do not exist. `Partial` support remains intentional.
- Replaced the maintained showcase, plume-check and viewer `hit` scene's scripted missile motion with SDK
  release and native JSBSim flight. Their scenes use observations and consent; SDK guidance, seekers, fuzes and
  damage determine the outcome. Missing support fails instead of falling back to supplied poses or timed bursts.
  Dated scripted-fixture images and performance records keep their original scope; they are not evidence for
  the replacement scenes.
  The optional native `--live` run publishes and paces the same scene for continuous fullscreen observation;
  captured frames alone do not establish full-flight acceptance. Completed live runs are scoped by the
  [viewer validation record](sdk/viewer-validation.md).
- Clarified the generated effects audit: zero missing entries is a result under its current exclusions, not proof
  that every physical effect exists. Rotorcraft exhaust/wake gaps remain B-59 in the [backlog](backlog.md).

## Verification records and update rules

### First maintenance verification, 2026-10-11

Local checks for the change committed as `2b83f24`:

| Check | Result |
| --- | --- |
| `cmake --build --preset ucrt64-headless -j 10` | Passed; native libraries, tests and Python package restaged |
| `ctest --preset ucrt64-headless -j 10 --timeout 3600` | All 572 tests passed, including 40 Hangar and 18 fleet-labeled cases; elapsed 886.00 seconds |
| Documentation links and commands | Checked all 22 changed/new Markdown files, local file links and anchors; no missing targets. All 13 PowerShell command blocks parsed |
| Development skill | Both frontmatter validations passed; canonical and discovery copies are byte-identical |
| Testbench catalogue | 89 scenarios remain; FA recovery and all 35 stability cases remain registered; no Tactics suite/scenario |
| Generated effects report | Regenerated with its owner; existing inventory rows and totals unchanged. Audit rules and scripted Python fixture behavior unchanged |
| Change scope | Diff formatting clean; no changes under `aircraft/`, `assets/stores/` or `third_party/` |

Raw build and test logs are local artifacts at `D:/ENV/tmp/project-cleanup-build.log` and
`D:/ENV/tmp/project-cleanup-tests.log`. This maintenance check did not rebuild the Vulkan viewer, perform GPU
visual acceptance, reproduce the external browser-client checks, or install/test standalone SDK components.

### Second maintenance verification, 2026-10-11

Local checks for the change committed as `f8cfec9`, based on `2b83f24`, using UCRT64 Release headless and
CPython 3.13.12. All compiler temporary directories use `D:/ENV/tmp`.

| Check | Result |
| --- | --- |
| `.\fsim.cmd --preset ucrt64-headless configure -DFSIM_PYTHON_EXECUTABLE:FILEPATH=D:/ENV/python/3.13/python.exe` and `build -j 10` | Passed; typed CMake flags preserved and current Python entry metadata regenerated |
| `.\fsim.cmd --preset ucrt64-headless test -LE hangar -j 10 --timeout 3600` | All 535 functional cases passed, including 18 fleet cases, Python SDK, SDK boundary, launcher and both package gates; elapsed 346.02 seconds |
| `launcher_contract` | 79 checks passed through real CMD/PowerShell entry points; includes empty/quoted/metacharacter arguments, preset precedence, first-build bootstrap, process failures and stale Python entry invalidation using real CMake |
| `package_consumer` | SDK-only install under a prefix containing spaces; 1,230 runtime-file hashes, installed fsim/JSBSim DLL provenance, stock/custom flight, four Mk 82 stores and native weapon stepping passed. All three poisoned-model probes rejected with exit 42; restored positive run passed |
| `dist_components` | Direct dist compiled an initially unbuilt example; disabling components removed obsolete executables/wheels, retained viewer map data and rejected cleanup outside the owned distribution tree. Independent CMake exports matched actual fixed paths with nondefault GNUInstallDirs cache values |
| Actual launch commands | Headless simulator stepped two C172s; direct configured Python created/stepped an SDK world; synchronous Testbench `fa1.support` passed |
| `.\fsim.cmd --preset ucrt64-headless dist -j 10` | Passed; SDK, tools, examples and Python trees plus wheel produced. Actual SDK distribution matched all 1,230 consumer manifest entries and tested runtime DLL bytes |
| Documentation and review | Nine changed/new Markdown files, local links/anchors, PowerShell blocks, preset JSON and CI YAML checked; skill copies matched. Independent review passed after export-layout and stale-entry fixes |
| Scope | No native implementation/public-header, aircraft, store-source or third-party changes; no architecture refactor |

Logs are `D:/ENV/tmp/preset-sdk-configure.log`, `preset-sdk-build.log`, `preset-sdk-functional-tests.log`,
`preset-sdk-headless-run.log`, `preset-sdk-python-run.log`, `preset-sdk-testbench.log` and `preset-sdk-dist.log`.
Installed-consumer logs and `runtime-data.sha256` are under `build/ucrt64-headless/package-consumer`.
The unchanged 40 Hangar cases retain the first pass's full-suite evidence and were not rerun in this pass.
The renderer/GPU, render SDK installation, CPack ZIP and remote GitHub workflow were not exercised. Headless
package acceptance does not close Platform M5's public-release or GPU target matrix.

### Architecture A1 verification, 2026-10-11

Fresh local checks for A1, based on `f8cfec9`, using UCRT64 Release headless and
CPython 3.13.12. Compiler temporary directories remain under `D:/ENV/tmp`.

| Check | Result |
| --- | --- |
| Headless configure and `build -j 10` through `fsim.cmd` | Passed; libraries, native tests and Python package rebuilt |
| `ctest --preset ucrt64-headless -LE 'hangar\|architecture' -j 10 --timeout 3600` | All 538 functional cases passed, including 18 fleet cases, Python/principal checks, launcher and both installed-package gates; elapsed 325.27 seconds |
| `.\fsim.cmd --preset ucrt64-headless test -L architecture --output-on-failure` | All three checks passed in 2.94 seconds: repository policy covers 19 modules and 332 source/header files, with 33 module fixtures and 22 C guard scanner test methods |
| Architecture checks with `FSIM_BUILD_PYTHON=OFF` | All three passed in 5.24 seconds in an independent headless configuration. This establishes registration without Python SDK bindings; the independent configuration was not used for a native build |
| World launch characterization and focused native acceptance | Before extraction, two new World cases passed with 443 assertions. After extraction, all 17 selected cases passed in 65.97 seconds, covering launch eligibility, stores, quaternion/JSBSim comparisons, C ABI and native engagement/worker determinism |
| Adapter and ABI comparison | The extracted 710-line MS block contains 78 exported definitions and is byte-identical to its baseline. Existing error/guard/copy helpers are unchanged; all 1,338 rebuilt DLL export names, including 466 C exports, match the captured baseline |
| `.\fsim.cmd --preset ucrt64-headless dist -j 10` | Passed; distribution refreshed from the rebuilt SDK. All 1,230 runtime manifest entries and both fsim/JSBSim DLL bytes match the independent installed consumer |
| Independent review | Three checker gaps were reproduced and fixed: target include-search imports, qualified world-handle inputs and non-enforcing guard macros. Final negative fixtures and repository checks passed; no remaining actionable finding in the reviewed A1 scope |
| Documentation | Eight changed/new Markdown files, 164 local links and five anchors checked with no errors; all 11 PowerShell command blocks parsed and development skill copies remained byte-identical |
| Scope | No changes under public `include/`, aircraft, store-source or third-party paths; no generated model changes |

The functional and architecture runs cover 541 distinct CTest cases. Raw logs are local artifacts at
`D:/ENV/tmp/architecture-a1-configure.log`, `architecture-a1-build.log`, `architecture-a1-functional-tests.log`,
`architecture-a1-architecture-checks.log`, `architecture-a1-focused-tests.log` and
`architecture-a1-no-python-sdk-checks.log`. Distribution output is in `D:/ENV/tmp/architecture-a1-dist.log`;
manifest, DLL and scope comparison results are in `D:/ENV/tmp/architecture-a1-final-verification.json`.
Adapter comparison evidence is in
`D:/ENV/tmp/architecture-a1-sdk-extraction-check.json`; installed-consumer logs and runtime hashes are under
`build/ucrt64-headless/package-consumer`.

The first functional command through the batch wrapper failed before CTest started because CMD interpreted the
combined label expression's pipe. The successful recorded run invoked CTest directly with the same preset and
selection; the initial shell failure remains in `D:/ENV/tmp/architecture-a1-functional-tests-shell.log`.
Unchanged Hangar generation retains the first pass's 40-case evidence. Renderer/GPU behavior, render SDK
installation, CPack ZIP and remote CI were not exercised. The dependency gate scans renderer source declarations
in a headless checkout; that is source acceptance, not a renderer build.

### Architecture A2 verification, 2026-10-12

Fresh local checks for A2, committed as `34e5516`, collected during A2 validation and based on A1
`6652584`, using UCRT64 Release headless, warnings as errors and CPython 3.13.12. Compiler temporary directories
remain under `D:/ENV/tmp`.

| Check | Result |
| --- | --- |
| Headless `build -j 10` through `fsim.cmd` | Passed; native libraries/tests and both Python adapter translation units compiled and the Python package restaged |
| `ctest --preset ucrt64-headless -LE 'hangar\|architecture' -j 10 --timeout 3600` | All 547 functional cases passed, including 18 fleet cases, C ABI, Python agent/isolation/thread/buffer checks, native engagement determinism, launcher and both package gates; elapsed 325.12 seconds |
| Architecture gates | All three passed in 2.51 seconds; repository policy covers 19 modules and 334 source/header files, with 33 module fixtures and 22 C guard scanner test methods |
| MA baseline characterization | Before MA edits, three public cases passed with 105 assertions and one borrowed-storage case passed with four assertions. They cover removal/reset history, C2 settlement, finite/NaN overrides, lost communication, slot reuse, first answers and authorized late replies |
| MA storage and public acceptance | The new ledger tests first failed for the absent implementation. After integration, all six internal cases passed with 4,134 assertions, including 512 answer and 512 retirement/reuse cycles; all three public characterization cases passed with 105 assertions |
| C adapter comparison | The 659-line DMS/C2 block with 70 exported definitions is byte-identical to the A1 baseline. The original-file remainder, three conversions and shared guard body are unchanged; only the guard declaration gains an unused-helper annotation |
| Python adapter comparison | All 49 moved handler/converter bodies, six shared helpers, 14 registration tables, WorldObject layout, type registration and 23 existing busy checks match the baseline. No GIL phase is added. All 47 native descriptors retain their names, qualified names, owners, types and documentation; seven compatibility tests passed before extraction, after rebuilding and after final distribution staging |
| Exports and protected scope | All 1,338 SDK DLL export names, including 466 C exports, match A1. The Python native module still exports only `PyInit__native`. SHA-256 checks match all 3,204 captured public-header, Python object-model, aircraft/store/generated, third-party and boundary-inventory files |
| Installed consumer and `.\fsim.cmd --preset ucrt64-headless dist -j 10` | Both package gates passed in the functional suite. Distribution refreshed successfully; all 1,230 runtime manifest entries and both fsim/JSBSim DLL bytes match the tested installed consumer. Distributed `_native.pyd` matches the rebuilt, tested module |
| Independent review and documentation | Complete A2 diff independently reviewed with no actionable findings. Six changed/new Markdown files, 151 local links and six anchors checked with no errors; all five PowerShell blocks parsed. Development skill copies remain byte-identical |

The functional and architecture runs cover 550 distinct CTest cases. Raw logs are local artifacts at
`D:/ENV/tmp/architecture-a2-build.log`, `architecture-a2-functional-tests.log`,
`architecture-a2-architecture-tests.log`, `architecture-a2-ma-characterization.log`,
`architecture-a2-ma-borrowed-characterization.log`, `architecture-a2-ma-ledger-red.log`,
`architecture-a2-ma-ledger-green.log`, `architecture-a2-ma-public-green.log`,
`architecture-a2-python-compatibility.log`, `architecture-a2-python-dist-compatibility.log` and
`architecture-a2-dist.log`. C extraction evidence is in `architecture-a2-c-links-extraction-check.json`;
Python source/runtime comparison evidence is under `D:/ENV/tmp/a2-python-native`.
Final export, scope and distribution comparison results are in
`D:/ENV/tmp/architecture-a2-final-verification.json`. Installed-consumer logs and runtime hashes are under
`build/ucrt64-headless/package-consumer`.

Two initial pre-refactor fixture runs exposed assumptions about message arrival order and cancel success:
network jitter can reorder simultaneous replies, and successful cancellation returns `Canceled`. The fixtures
were corrected before production edits; their original failure logs remain as
`architecture-a2-ma-characterization-baseline-fixture-failure.log` and
`architecture-a2-ma-characterization-baseline-cancel-fixture-failure.log` under `D:/ENV/tmp`.
Final formatting normalized one new Python source file's trailing newline; distribution rebuilt that module,
and the literal body checks plus seven compatibility tests passed again.

A2 reclaims answered private consent records and releases their storage when an entity is removed. It retains
public State/history, borrowed strings, controller mappings and unanswered ended-strike requests needed for late
answers. Retired entries still occupy the map; settled entries skip maintenance, but traversal remains a map scan.
No aggregate history bound or performance improvement was measured. Unchanged Hangar generation retains the first
pass's 40-case evidence and was not rerun. Renderer/GPU behavior, render SDK installation, CPack ZIP and remote CI
were not exercised. This architecture slice does not close a flight, sensor, weapon or public-release milestone.

### Architecture A3 verification, 2026-10-12

Fresh local checks for A3, subsequently committed as `e79f268`, were collected during A3 validation
against A2 commit `34e5516`.
The [A3 design](architecture/migration/history/2026-10-12-architecture-adapters-design.md) and
[implementation plan](architecture/migration/history/2026-10-12-architecture-adapters.md) record the extraction seams and scope.
All commands used the existing Windows x64 UCRT64 headless Release preset and CPython 3.13.12, with compilation
temporary directories under `D:/ENV/tmp` and warnings treated as errors. No dependency was installed.

| Check | Result |
| --- | --- |
| Baseline characterization | Standalone C adapter consumer passed 1/1 and six new Python domain cases passed against A2 before production extraction. Missing-owner extraction checks failed as expected before the new files existed |
| Headless build through `fsim.cmd` | Passed; the C control and Python control/Mission translation units link into the existing binaries. After normalizing two EOF blank lines, the affected Python sources rebuilt and the package was restaged before the full suite |
| `ctest --preset ucrt64-headless -LE 'hangar\|architecture' -j 10 --timeout 3600 --output-on-failure` | Passed 548/548 in 323.33 s, including control/Mission, agent/principal, MA lifecycle, isolation/thread/buffer, determinism, fleet and both package gates |
| Focused C/Python and architecture acceptance | C ABI, Python SDK, SDK boundary and new C compatibility consumer passed 4/4 in 82.72 s. Three architecture checks passed in 2.29 s |
| C extraction comparison | All 233 exported control/VI definitions, 55 local helpers, five layout assertions, 157 first principal guards and 32 source-authorization macros match A2. The parameter helper and original-file remainder retain their bodies/linkage; prior Mission/DMS owners and shared handle/error support are unchanged |
| Python source/runtime comparison | Control has 112 World and 13 module handlers; Mission has 37 World and 12 module handlers. Moved bodies/macros, eight shared helpers, 14 registration initializers, four type specs, PyInit and WorldObject layout match A2. All 229 World descriptors and 32 module functions retain their names, owners, qualified names, types and documentation. Existing busy/GIL/buffer/reference operations retain their positions |
| Exports and protected scope | All 1,338 SDK DLL export names match A2; the Python native module exports only `PyInit__native`. SHA-256 checks match all 3,514 captured public/object-model, resource, native domain, third-party and prior adapter files |
| Installed consumer, dist and distributed Python | Both package gates passed. Dist refreshed; all 1,230 runtime manifest entries and fsim/JSBSim DLL bytes match the tested installed SDK consumer. Distributed Python matches the staged package, and both binding compatibility suites passed 13/13 against dist |
| Independent review and documentation | Complete C/Python/test diff independently reviewed with no actionable regression. Seven changed/new Markdown files, 158 local links, six anchors and five PowerShell blocks checked. English content, exact file endings and diff scope passed; development skill copies remain byte-identical |

The functional and architecture runs cover 551 distinct CTest cases. Raw logs are under `D:/ENV/tmp`:
`architecture-a3-build.log`, `architecture-a3-final-build.log`, `architecture-a3-focused-tests.log`,
`architecture-a3-architecture-tests.log`, `architecture-a3-functional-tests.log`,
`architecture-a3-c-characterization-baseline.log`, `architecture-a3-python-characterization-baseline.log`,
`architecture-a3-c-extraction-check.log`, `architecture-a3-python-source-check.log`,
`architecture-a3-runtime-check.log`, `architecture-a3-dist.log` and `architecture-a3-python-dist-compatibility.log`.
The final export/scope/distribution results are in `architecture-a3-final-verification.json`; source/runtime
baselines are in `a3-baseline` and `a3-c-control`. Installed-consumer evidence remains under
`build/ucrt64-headless/package-consumer`.

Four initial C fixture failures were corrected before production edits: STARTING is not a requestable target;
activities return newest live entries before ended entries; controller zero is an agent's own identity; and
agent_identity returns boolean one on success. Their original logs remain as
`architecture-a3-c-characterization-fixture-{state,order,claims,identity}-failure.log` under `D:/ENV/tmp`.
Root also corrected initial test registration by separating the standalone main from the Catch SDK target,
restoring all existing test discovery. The EOF formatting failure is retained in `architecture-a3-formatting-failure.log`.

A3 preserves direct/guarded error clearing, null/short-result side effects, command readback and borrowed lifetime
distinctions. Mission's existing busy-check policy and simulation/domain behavior are unchanged. The working tree
was left uncommitted for review, then committed at the user's request. Unchanged Hangar generation retains the first
pass's 40-case evidence and was not rerun. Renderer/GPU, render SDK installation, CPack ZIP and remote CI were not exercised. This slice does not close
the separate physics, sensor, weapon or public-release milestones.

### Architecture A4 verification, 2026-10-12

Fresh checks were collected for A4, against committed A3 `e79f268`.
The [A4 design](architecture/migration/history/2026-10-12-architecture-world-adapters-design.md) and
[implementation plan](architecture/migration/history/2026-10-12-architecture-world-adapters.md) record the selected ownership
and stopping point. All builds used the existing UCRT64 headless Release preset, warnings as errors and CPython
3.13.12, with TMP/TEMP/TORCH_EXTENSIONS_DIR under `D:/ENV/tmp`. No dependencies were installed.

| Check | Result |
| --- | --- |
| A3 characterization before extraction | Public C consumer passed 1/1 and six new Python cases passed 6/6. A final C assertion refinement checks borrowed string content instead of unspecified pointer identity; its A3 baseline passed again. Both missing-owner source verifiers failed as expected before the new files existed |
| Headless build through `fsim.cmd` | Passed with warnings as errors; both new C owners and all three new Python owners compiled and linked into the existing SDK/module, and Python staging refreshed |
| Focused C/Python and architecture acceptance | C ABI, Python SDK, SDK boundary and both C adapter compatibility gates passed 5/5 in 83.69 s. Three architecture gates passed in 2.32 s |
| Full applicable functional suite | `ctest --preset ucrt64-headless -LE 'hangar\|architecture' -j 10 --timeout 3600 --output-on-failure` passed 549/549 in 325.02 s, including 18 fleet cases, principal/isolation/thread/buffer checks, lifecycle, native engagement determinism, launcher and both package gates |
| C source comparison | Six Scenario and eight Environment exports are literal extractions, including all five moved first principal guards. World retains 56 definitions and control retains 228. Original remainders and prior Mission/DMS owners, Handles, CAbiSupport and CParameterSupport remain byte-identical to A3 |
| Python source/runtime comparison | The 23 World, four Scenario and eight Environment callbacks, field metadata and shared layouts retain their bodies. Core remainder, eight shared helpers, 14 registration initializers, four type specs and PyInit match A3. All 246 native descriptors across World/Scenario/VecEnv/Recording, 32 module functions and four type layouts/flags match; busy/GIL/buffer operations retain their original positions |
| Exports, protected scope and inventory | All 1,338 SDK export names match A3; Python exports only PyInit__native. SHA-256 matches all 3,692 protected files. The exact 22-file diff scope passes. All 591 A3 CTest names remain; the new standalone compatibility gate brings registration to 592, including 40 unchanged Hangar cases |
| Installed consumer, dist and distributed Python | Both package gates passed. Dist refreshed successfully; all 1,230 resource manifest entries and both SDK/JSBSim DLL bytes match the tested installed consumer. Distributed native/object-model bytes match staging, and all three binding compatibility suites passed 19/19 against the distributed module |
| Independent review and documentation | Complete C/Python/test diff independently reviewed with no actionable regression. English content, local links/anchors, PowerShell examples, exact new-file endings and diff checks pass; development skill copies remain byte-identical |

The functional and architecture runs cover 552 distinct CTest cases. Raw logs are under `D:/ENV/tmp`:
`architecture-a4-build.log`, `architecture-a4-focused-tests.log`, `architecture-a4-architecture-tests.log`,
`architecture-a4-functional-tests.log`, `architecture-a4-c-characterization-baseline.log`,
`architecture-a4-python-characterization-baseline.log`, `architecture-a4-characterization-final-baseline.log`,
`architecture-a4-dist.log` and `architecture-a4-python-dist-compatibility.log`. Final scope/export/resource results
are in `architecture-a4-final-verification.json`. Baselines are under `a4-baseline`; literal extraction evidence
and expected missing-owner failures are under `a4-c-adapters` and `a4-python-adapters`. Installed-consumer logs and
runtime hashes remain under `build/ucrt64-headless/package-consumer`.

No baseline behavior fixture or post-extraction acceptance failed. Existing native Scenario tests cover a later
command error retaining earlier creation/environment side effects; the new C consumer separately covers success,
borrowed strings, versioned options, truncated IDs and principal refusal. Scenario's borrowed C strings, Python
type ownership, partial application, Environment error/NaN distinctions and existing busy/GIL behavior remain
unchanged. Session World state ownership is unchanged. Python runtime construction/destruction, agent
creation/sealing, state buffers, scenario application, VecEnv/Recording and public object identities remain in
their established owners.

A4 was left uncommitted for review, then committed as e708b87 at the user's request after fresh source/runtime,
scope/export/distribution, documentation and focused architecture/C verification.
Unchanged Hangar generation retains first-pass evidence and was not rerun.
Renderer/GPU, render SDK installation, CPack ZIP and remote CI were not exercised. This adapter slice does not close
separate physics, sensor, weapon, history-retention or public-release milestones.

### Architecture A5 verification, 2026-10-12

Fresh checks were collected for A5, against committed A4 `e708b87`.
The [A5 design](architecture/migration/history/2026-10-12-architecture-batch-recording-design.md) and
[implementation plan](architecture/migration/history/2026-10-12-architecture-batch-recording.md) record the selected split and
retained ownership. Builds used the existing UCRT64 headless Release preset with warnings as errors and CPython
3.13.12. Compilation TMP/TEMP/TORCH_EXTENSIONS_DIR remained under `D:/ENV/tmp`; no dependencies were installed.

| Check | Result |
| --- | --- |
| A4 characterization before extraction | New public C consumer passed 1/1 in 0.30 s; six Python cases passed 6/6 in 0.206 s. Both missing-owner source verifiers failed as expected before production moves |
| Headless build through `fsim.cmd` | Passed with warnings as errors. New C/Python owners linked into the existing binaries, C++ wrappers remained in fsim.cpp and the Python package restaged |
| Focused C/Python and architecture acceptance | C ABI, Python SDK, SDK boundary and all three C adapter compatibility gates passed 6/6 in 83.51 s. Three architecture gates passed in 2.41 s |
| Full applicable functional suite | `ctest --preset ucrt64-headless -LE 'hangar\|architecture' -j 10 --timeout 3600 --output-on-failure` passed 550/550 in 324.74 s, including 18 fleet cases, principals, thread/buffer/lifecycle checks, native engagement determinism, launcher and both package gates |
| C source comparison | All 14 VecEnv and nine Recording C definitions retain their original bodies. VecEnv's three local helpers and opaque layout match A4; C++ Impl/methods/toOptions/span/toResult, lastError, log/version/registry and original C linkage are retained. Recording's layout/assertions and borrowed views are preserved. World recording/lifecycle guards remain core; only exposed EOF blank lines were normalized |
| Python source/runtime comparison | All 11 VecEnv and five Recording callbacks, option metadata, names_list and exact private layouts match A4. Core retains three coupled callbacks, 14 registration initializers, four type specs, eight shared helpers and PyInit. All 246 descriptors, 32 module functions and four type layouts/flags match; existing GIL/busy/buffer/reference operations retain their positions |
| Exports, protected scope and inventory | All 1,338 SDK export names match A4; Python exports only PyInit__native. SHA-256 matches all 3,701 protected files. Exact 22-file diff scope passes. All 592 A4 CTest names remain; the new standalone consumer brings registration to 593, including 40 unchanged Hangar cases |
| Installed consumer, dist and distributed Python | Both package gates passed. Dist refreshed; all 1,230 runtime manifest entries and fsim/JSBSim DLL bytes match the tested installed consumer. Staged/distributed native and public Python wrappers, including VecEnv/Recording, match. All four binding compatibility suites passed 25/25 against distributed Python |
| Independent review and documentation | Complete adapter/test diff independently reviewed with no actionable regression, including independent expected/frozen hash checks. English content, links/anchors, PowerShell examples, exact new-file endings and diff checks pass; development skill copies remain byte-identical |

The functional and architecture runs cover 553 distinct CTest cases. Raw logs are under `D:/ENV/tmp`:
`architecture-a5-build.log`, `architecture-a5-c-characterization-baseline.log`, `a5-binding-baseline-final.log`,
`architecture-a5-focused-tests.log`, `architecture-a5-architecture-tests.log`, `architecture-a5-functional-tests.log`,
`architecture-a5-c-source-check.log`, `architecture-a5-python-source-check.log`, `architecture-a5-runtime-check.log`,
`architecture-a5-dist.log` and `architecture-a5-python-dist-compatibility.log`. Final scope/export/resource results
are in `architecture-a5-final-verification.json`. Baselines and exact source expectations are under `a5-baseline`,
`a5-c-adapters` and `a5-python-adapters`. Installed-consumer logs and runtime hashes remain under
`build/ucrt64-headless/package-consumer`.

The first Python fixture used World's nine pointer words as VecEnv's size; A4's VecEnv actually has eight. It was
corrected before production moves; the first failure remains in `a5-binding-baseline-first.log`, followed by
corrected/final baseline logs. Committed tests use standard temporary-directory discovery; local runs select
`D:/ENV/tmp` through the environment. C extraction exposed two extra EOF newlines in World; only those bytes were
normalized before rebuilding. The original formatting failure remains in `architecture-a5-formatting-failure.log`,
with pre-normalization expected bytes/metadata retained by the C verifier. Post-extraction acceptance had no failures.

VecEnv's original void-return guard remains distinct from the shared int-return guard; direct LastError retention
and guarded success clearing are unchanged. The cached borrowed World and zero-copy VecEnv/Recording views retain
their owner lifetime. C++ VecEnv wrappers and shared LastError remain core. Python buffers/borrowed World/sample
callbacks, all runtime type pointers and registration remain core; other callbacks have focused owners. Public
headers/object models, native simulation/domain sources and resource bytes remain unchanged.

A5 was left uncommitted for review, then committed as `2efea05` at the user's request after fresh source/runtime,
scope/export/distribution and documentation checks. Eight focused ABI, boundary, adapter and architecture gates
passed again before commit. Unchanged Hangar generation retains first-pass evidence and was not rerun.
Renderer/GPU, render SDK installation, CPack ZIP and remote CI were not exercised. This adapter slice does not close
separate physics, sensor, weapon, history-retention or public-release milestones.

### Architecture A6 verification, 2026-10-12

Fresh checks were collected for A6, against A5 delivery baseline `39be3c1`.
The [A6 design](architecture/migration/history/2026-10-12-architecture-store-binding-design.md) and
[implementation plan](architecture/migration/history/2026-10-12-architecture-store-binding.md) describe the first World state-owner
slice. Builds used the existing UCRT64 headless Release preset, warnings as errors and CPython 3.13.12, with
TMP/TEMP/TORCH_EXTENSIONS_DIR under `D:/ENV/tmp`. No dependencies were installed.

| Check | Result |
| --- | --- |
| A5 characterization before extraction | Three new production-path cases passed with 2,655 assertions after correcting the fixture's initial Host revision assumption. Eight worker/frameSkip/drag variants recorded reset, reuse, between-step inventory edits, external fuel, tick boundaries and asymmetric release |
| Source extraction | The missing-owner verifier failed before implementation. After extraction, all five owned production files and complete World/CMake remainders match explicit baseline-derived expectations; WorldDamage remains unchanged |
| Headless build | Passed with warnings as errors; the new private owner compiles into the existing session target, without new libraries or external dependencies |
| Post-extraction characterization and replay | The same three cases and 2,655 assertions passed. All eight before/after traces match exactly: 67,553 lines, 2,641,139 bytes, SHA-256 `2d6e061a2dd7b7b84f0ec02ba32d83ff6b1e6ec9a80b99204861d731b7f32df5`. State fields use explicit scalar encodings, including float speedbrake, without structure padding |
| ABI, principal, adapter and architecture gates | All eight passed in 7.41 s: C ABI, SDK boundary, three C adapter compatibility consumers and three architecture checks |
| Full applicable functional suite | `ctest --preset ucrt64-headless -LE 'hangar\|architecture' -j 10 --timeout 3600 --output-on-failure` passed 553/553 in 325.59 s, including 18 fleet cases, lifecycle/principal/thread/buffer checks, native engagement determinism, Python, launcher and both package/installed-consumer gates |
| Exports, protected scope and inventory | SHA-256 matches all 3,720 protected files; all 1,338 SDK export names, sole Python `PyInit__native` export, 246 native descriptors, 32 module functions and four type layouts match A5. The exact 13-file diff scope passes. All 593 existing CTest names remain, with three new store-binding cases bringing registration to 596 |
| Installed consumer, dist and distributed Python | Both package gates passed in the functional suite. `cmake --build --preset ucrt64-headless --target dist -j 10` passed; all 1,230 runtime manifest entries and SDK/JSBSim DLL bytes match the tested installed consumer. Staged/distributed native and public Python wrapper bytes match; all four binding compatibility suites passed 25/25 against the distributed module |
| Independent review and documentation | Complete source/test diff independently reviewed with no actionable findings. Six changed/new Markdown files, 175 local links and five anchors pass; all five PowerShell blocks parse. English text, new-file endings and diff checks pass; development skill copies remain byte-identical |

Raw logs and replay files are under `D:/ENV/tmp`: `architecture-a6-build.log`,
`architecture-a6-characterization-baseline.log`, `architecture-a6-characterization-baseline-corrected.log`,
`architecture-a6-characterization-after.log`, `architecture-a6-replay-baseline.txt`, `architecture-a6-replay-after.txt`,
`architecture-a6-focused-tests.log`, `architecture-a6-functional-tests.log`, `architecture-a6-dist.log` and
`architecture-a6-python-dist-compatibility.log`. Final scope/export/resource results are in
`architecture-a6-final-verification.json`; documentation checks are in `architecture-a6-doc-verification.log` and
`architecture-a6-doc-commands.log`. The functional and architecture runs cover 556 distinct CTest cases.
Baselines are under `a6-baseline`;
explicit extraction expectations, original bytes and RED/GREEN evidence are under `a6-owner`. Independent source
review is in `architecture-a6-independent-review.md`. Installed-consumer evidence remains under
`build/ucrt64-headless/package-consumer`.

The first fixture incorrectly expected zero fresh Host revisions; Host::bind advances storeRevision. Its 18 failed
assertions were corrected against unchanged A5 source by comparing original/fresh Host revisions, then the baseline
passed. The first failure remains in its log. No production initialization or reset behavior was changed to pass;
post-extraction acceptance had no failures.

StoreFlightBinding owns Entry's station property handles, mass/drag revisions, between-step carried-mass stamp,
cached drag points/qbar and load-report revision. It borrows model property nodes and receives Host/model inputs
explicitly, retaining no World, Host or model pointer. World retains model/Entry lifetime, aircraft station-name
cache, traversal, permission checks, loadTick, control publication and release/damage mass transactions.
Separate store/fuel revisions, lazy qbar acquisition, refused-load synchronization, non-finite weight-room return,
fuel dt/threshold/draw/refuel order and force summation remain unchanged. Loaded reset retains inventory and
binding state; same-aircraft reuse creates a fresh Entry/Host/binding around the retained model, including its
original pre-synchronization mass transient.

A6 was initially left uncommitted for review, then delivered at the user's request. This initial acceptance retained
the first pass's unchanged Hangar generation evidence and did not rerun it.
Renderer/GPU, render SDK installation, CPack ZIP and remote CI were not exercised. This slice does not close the
remaining World state-owner work or separate physics, sensor, weapon, history-retention and public-release milestones.

### Architecture A6 post-push validation, 2026-10-12

The user requested delivery followed by fresh validation. Implementation commit
`b57947d75ea85e998e0af40fa9daf7828b5f9cd5` was pushed to origin;
an independent remote-head query matched local HEAD at that delivery.
The checkout was clean. The existing UCRT64 headless Release build retained warnings as errors and CPython 3.13.12.
TMP/TEMP/TORCH_EXTENSIONS_DIR and Matplotlib's configuration/cache directory were under `D:/ENV/tmp`.

| Check | Result |
| --- | --- |
| Before commit/push | `fsim.cmd` build passed; 11 focused CTest cases passed in 7.22 s. Literal extraction, protected files, exports/runtime identities, exact scope and documentation checks passed |
| Build after push | `.\fsim.cmd --preset ucrt64-headless build -j 10` passed |
| Full registered headless suite | `ctest --preset ucrt64-headless -j 10 --timeout 3600 --output-on-failure` passed 596/596 in 887.51 s: 553 functional cases, three architecture checks and all 40 Hangar classes. This includes 18 fleet cases, native engagement determinism, lifecycle/principals, Python, launcher and both installed-consumer/package gates |
| Fresh production-path replay | All three store-binding cases passed with 2,655 assertions. Eight worker/frameSkip/drag variants reproduce the original 67,553-line, 2,641,139-byte baseline exactly, with the same SHA-256 recorded above |
| Distribution after the full suite | `.\fsim.cmd --preset ucrt64-headless dist -j 10` passed. All 1,230 runtime manifest entries and SDK/JSBSim DLL bytes match the freshly tested installed consumer; distributed Python native/wrapper bytes match staging |
| Distributed Python compatibility | All four binding compatibility suites passed 25/25 in 1.195 s against the actual distributed native module |
| Protected scope and documentation | All 3,720 protected hashes, 1,338 SDK export names, sole Python export, 246 descriptors, 32 functions and four type layouts match the A5 baseline. The committed A6 slice retains its exact 13-file scope. Six Markdown files, 175 local links, five anchors and five PowerShell blocks pass |

The Hangar run validates existing geometry/manifests, mass, carriage, effects, vulnerability and temporary-copy
generation/startup cases. It does not rebuild all canonical aircraft assets or validate GPU rendering.
Post-push logs are under `D:/ENV/tmp`: `architecture-a6-delivery-build.log`,
`architecture-a6-delivery-full-tests.log`, `architecture-a6-delivery-characterization.log`,
`architecture-a6-delivery-dist.log` and `architecture-a6-delivery-python-dist-compatibility.log`. Remote identity is in
`architecture-a6-delivery-push.json`; the fresh trace is `architecture-a6-delivery-replay-after.txt`. Committed-scope
results are in `architecture-a6-delivery-final-verification.json`; documentation results are in
`architecture-a6-delivery-doc-verification.log` and `architecture-a6-delivery-doc-commands.log`.

### Main integration, 2026-10-12

At the user's request, the existing `main` was fast-forwarded to the fully validated `03f512f` delivery, bringing
both maintenance passes and Architecture A1 through A6 into `main`. Remote main was an ancestor with no divergent
commits. Before the workflow documentation update, main's complete tree was identical to `03f512f`:
`29fc31b2513fd9e36be5e8b7ac2d15baad8d8c21`.

Only this status page and the [development workflow](development.md) change after integration. Source, tests,
public headers, Python, build configuration and resources retain the exact validated tree. The 596/596 full-suite
and 25/25 distributed Python results above remain applicable; they are not represented as new runs on main.
Fresh ABI, boundary, adapter and architecture gates passed 8/8 in 7.27 seconds. Protected source/resource hashes,
exports, Python identities and distribution provenance match the recorded A6 delivery. Both changed Markdown
files, 82 local links, four anchors and five PowerShell blocks pass, together with source identity and diff checks.
Logs are under `D:/ENV/tmp`: `architecture-a6-main-focused-tests.log`,
`architecture-a6-main-protected-verification.log`, `architecture-a6-main-doc-verification.log` and
`architecture-a6-main-doc-commands.log`.
Future implementation, documentation, commits and pushes use the existing `main`; another branch or worktree
requires an explicit user request.

### Earlier delivery evidence

The [native-engagement validation record](sdk/engagement-validation.md) reports a repaired functional suite, an
unchanged model suite, Python and boundary checks, native encounters, and an external browser integration. It also
records the initial allocation failure and the limits of the final checks. Preserve that distinction rather than
rewriting it as one uninterrupted green run.

The checked-in [CI workflow](../.github/workflows/ci.yml) configures a Windows UCRT64 headless build, runs CTest, and
rebuilds store/effect outputs plus one aircraft. The second maintenance pass adds launcher, distribution and SDK-only
component-install consumer acceptance through the same preset entry point. It does not build the Vulkan viewer.
Its header records that it had not yet run on GitHub when written; no remote run was inspected for this maintenance work.

When updating status:

1. Name the implementation revision, build/preset and the commands actually run.
2. Keep source inspection, recorded checks and fresh measurements separate.
3. Update the SDK reference and affected current-status statements together; mark replaced plans as historical.
4. Close a backlog/stage item only against its own acceptance criteria and evidence.
5. Keep agent/range/referee access, ABI compatibility, deterministic behavior and resource provenance explicit.
