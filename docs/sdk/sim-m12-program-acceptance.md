# SIM-M12: Whole-Program Closure, Dual-Preset Verification, Packaging & 4K Fullscreen Visual Acceptance

Date: 2026-12-02  
Branch: `main` (delivery chain `cf0fffec` → `c04a6d8c` → `6394baed` → `556b270d` → `4bb783d4` → `1508dd1f` → SIM-M12 closure commit)  
Scope: Complete execution of all remaining non-MA-training engineering, Hangar, flight-control, store/physics, radar-card provenance, CI/packaging, dual-preset regression, and 4K fullscreen visual acceptance tracks (**B-20..B-27**, **B-29**, **B-31**, **B-32**, **B-34**, **B-37** additive store & fleet RCS tables, **B-39**, **B-44**, **B-45**, **B-48**, **B-49**, **B-64**, **B-65**, **B-67**, `Platform M5` packaging/consumers, and Phase 2 Sprint 7 **SIM-M12**). Formal upper-layer MA runtime / DRL training and deferred MA combat gates remain explicitly outside this scope.

---

## 1. Delivery Chain Summary (Tracks A–E)

| Track | Commit on `main` | Backlog / Milestone Closed | Key Technical Deliverables |
| --- | --- | --- | --- |
| **Track A** | `cf0fffec` | **B-65** (CI headless parity baseline) | Added `mingw-w64-ucrt-x86_64-jolt-physics` to `.github/workflows/ci.yml`, fixed `include_view_session`, and aligned dual-pulse/ramjet store burn checks. |
| **Track B1** | `c04a6d8c` | **B-20**, **B-21**, **B-22**, **B-23**, **B-24**, **B-25**, **B-44**, **B-45** | Fixed B-52H/Mirage 2000/Typhoon post-launch altitude swing, inertia-scheduled roll control for loaded fighters (F-16C/F-22A), U-2S low-speed Dutch-roll yaw damper, velocity-loop anti-windup & recovery `DEVIATING` suppression, thrust-limited speed-floor pitch-for-speed descent (`C172` dry tanks), and dual-load (`spawn` + `full`) stability tracking (**70/70** stability fleet runs passing). |
| **Track B2** | `6394baed` | **B-26**, **B-27**, **B-29**, **B-64** | Added loaded-weight performance table rows (`kBeyondHeaviest` physics extension), departure-checked `alpha_max` limits across fleet (including `RQ-4B`, `E-7A`), aligned service ceiling grids (`1.0` & `1.05×` flight-test ceiling across all 35 aircraft), and resolved `Su-25` short-period pitch damping to MIL-F-8785C Level 1 (`>= 0.30`). |
| **Track C1** | `556b270d` | **B-31**, **B-32**, **B-39**, **B-48** | Closed `EA-18G` main landing gear bay doors in clean/airborne configuration (`B-31`); added rotorcraft carriage/manifest pipeline + `UH-60` 4-pylon ESSS stub wings, struts, and `uh60-tank-230gal` ERFS tank card/design (`B-32`); authored `AN/ALQ-99` 4-blade nose Ram-Air Turbine (RAT) & contoured store profiles (`B-39`); established per-design visual mesh triangle budgets across all 24 AAMs (`B-48`, `13,158–36,584` triangles per missile, down from `42,000–122,000`). |
| **Track C2** | `4bb783d4` | **B-34**, **B-49**, **B-37** (8 new store `rcs.bin`) | Implemented configurable cargo mass (`[empty_mass_kg, max_mass_kg]`, additive `load_store(..., mass_kg)` C++/C99/Python API, `FSIM_MISSION_REJECTED` out-of-bounds) and staged drogue + main canopy parachute drag for `463l-pallet` and `cds-a22` (`B-34`); replaced uniform shell/cylinder guesses with realistic store inertias and 3-bay distributed tank fuel shifting CG as tanks empty (`B-49`); baked 8 new GPU `flightsim-rcs` store tables (`aim120c`, `aim9x`, `anaaq28`, `analq99`, `cj10a`, `fpu11`, `tank370gal`, `uh60tank230gal`) (`B-37`). |
| **Track D** | `1508dd1f` | **B-67** + payload contract parity | Authored explicit engagement-mode parameters (`memory_s`, `tws_update_s`, `acquire_dwells`, `acm_volumes`, illumination waveform metadata) with explicit provenance (`published` / `derived` / `assumed`) on all **17/17** `air_radar` cards and synced payload contract checks. |
| **Track E** | SIM-M12 closure commit | **SIM-M12**, **Platform M5**, **B-65** CI glob fix, **44/44** `rcs.bin` closure, **Flow** multi-lobe calibration, **WorldLayout v9** truncated store mesh resolution | Fixed all 13 actionable dual-preset headless regressions (including `sdk_boundary`, `launch_zone` 24/24 AAM DLZs, `control_alloc` 0 steady-state heap allocs, `showcase_native`, `sim_m09_encounters`, `weapon_quality_authored_fits`, `weapon_quality_external_tanks`, `testing_scope_checker`, `component_reference_native`, `python_sdk`, `test_stores`, `test_mass_change`, and RTX 5070 Ti GPU verification/rebake of all 36 stale aircraft/store `rcs.bin` + `cj10a` -> **44/44** `resource_rcs_binding` PASS); fixed `.github/workflows/ci.yml` `:(exclude)aircraft/*/out/*` pathspec; calibrated `FlowFires.cpp` multi-lobe spill expansion (`12/12` `flightsim-flow-calibrate check` PASS); added ABI-safe unique prefix store mesh resolution in `VehicleVisuals::resolveModel()` for frozen 15-char `MissionStore::store[16]` IDs (`uh60-tank-230gal`, `gripen-tank-1100l`, `typhoon-tank-1000l`); executed dual-preset `dist` + installed consumer acceptance (`8/8` each) and 4K fullscreen visual acceptance via `desktop-gui` MCP. |

---

## 2. ABI, Compatibility & Architecture Invariants Preserved

- **Frozen wire/recording schemas**: `WorldLayout v9` (including `MissionStore::store[16]`), `VehicleState` (`kMaxEngines = 4`), `fsrec v8`, `DebrisLayoutV1`, `CombatVfxLayoutV1`, `TacticalOverlayLayoutV1`, `AvionicsShowcaseLayoutV1`, `FusionFrameV1`, and `WeaponDiagnosticsV1` remain byte-for-byte compatible.
- **Additive public APIs only**: `fsim_vehicle_load_store_mass` classified in `docs/sdk/boundary.toml` and rendered in `docs/sdk/boundary.md`; `sdk_boundary` reports **2,063** entry points, **0 errors** on both `ucrt64-headless` and `ucrt64-release`.
- **Strict Agent isolation**: `Agent` `truth == 0` preserved across C++, C99, Python, and Viewer Fog-of-War; `testing_scope_checker` and all **25/25** `include_view_*` module-boundary checks pass.
- **Zero compiler warnings**: Both `ucrt64-headless` and `ucrt64-release` build cleanly with `-Werror`.

---

## 3. Dual-Preset Automated Verification Results (2026-12-02)

### 3.1 Targeted Core & All 13 Fixed Regression Suites (`ucrt64-headless` & `ucrt64-release`)

| Suite / Test | `ucrt64-headless` | `ucrt64-release` | Key Measurement |
| --- | --- | --- | --- |
| `sdk_boundary` | **PASS** (`4.15 s`) | **PASS** (`2.99 s` / `4.62 s`) | 2,063 public entry points, 0 errors |
| `resource_rcs_binding` | **PASS** (`15.99 s`) | **PASS** (`15.77 s`) | **44/44** `rcs.bin` tables bound (`35` aircraft + `mk82` + `8` Track C2 stores; `2` verified directly + `34` GPU-rebaked + `cj10a` synced after `hangar stores`) |
| `launch_zone` | **PASS** (`6.79 s`) | **PASS** (`6.79 s`) | All **24/24** AAM `.dlz-v1.json` tables verified (incl. regenerated `asraam` & `irist`) |
| `control_alloc` | **PASS** (`57.14 s`) | **PASS** (`57.39 s`) | **0** steady-state heap allocations (`EngagementMatterSlot` pool in `World`) |
| `showcase_native` | **PASS** (`50.86 s`) | **PASS** (`50.88 s`) | All sub-scenes incl. `--live`, `functionalResponse`, `coarse-capture`, `reject` |
| `sim_m09_encounters` | **PASS** (`18.35 s`) | **PASS** (`18.31 s`) | All 3 cases `[dlz]`, `[1v1]`, `[4v4]`; Python `autonomous_1v1_encounter.py --headless` `8.55× RTF` |
| `sim_m10_guns_rcs_ballistics` | **PASS** (`4.57 s`) | **PASS** (`4.62 s`) | 11/11 guns, B-33 mass, B-37 clean/loaded RCS, B-50 Mk 82 RK4 cross-check |
| `sim_m11_weapon_perf` | **PASS** (`13.77 s`) | **PASS** (`13.74 s`) | `w1 == w8` bit-identical multi-missile & IR reticle acceleration |
| `component_reference_native` | **PASS** (`18.07 s`) | **PASS** (`17.93 s`) | Midcourse loft taper reference synced |
| `external_tank_population` | **PASS** (`12.97 s`) | **PASS** (`12.77 s`) | 20 external tanks incl. `uh60-tank-230gal` & B-49 3-bay fuel shift |
| `destruction_debris` | **PASS** (`4.03 s`) | **PASS** (`4.02 s`) | Multi-grade breakup, JoltPhysics `DebrisField`, retirement |
| `combat_vfx` / `tactical_overlays` / `vis_m15_transport` | **3/3 PASS** (`5.14 s`) | **3/3 PASS** (`5.10 s`) | Wait-free IPC + sidecars `.vfx`/`.tact`/`.m15` |
| `testing_scope_checker` / `weapon_quality_authored_fits` / `weapon_quality_external_tanks` | **3/3 PASS** (`12.92 s`) | **3/3 PASS** (`11.88 s`) | Render scope labels + fixed-wing/rotorcraft fit separation + 20 external tanks |
| `fsim_tests "[stores]"` & `"[mass]"` | **53/53 PASS** (`12,610` assertions) | **53/53 PASS** (`12,610` assertions) | `[stores]` 33/33 (7,756), `[mass]` 20/20 (4,854) |
| `python_sdk` (full suite) | **70/70 PASS** | **70/70 PASS** (`123.36 s`) | Including `test_mission_systems`, `test_load_limits` (B-32/B-34), `test_ma_*`, `test_rcs`, `test_vision` |

### 3.2 `Platform M5` Release Packaging, Installed Consumers & CI Hangar Parity

- **Dual-preset `dist`**: `.\fsim.cmd --preset ucrt64-headless dist` (`sdk;tools;examples;python`) and `.\fsim.cmd --preset ucrt64-release dist` (`sdk;viewer;tools;examples;python`, wheel `fsim-0.1.0-cp311-abi3-win_amd64.whl` with `1,429` files) both succeeded cleanly.
- **Installed consumers & launcher contract (`-L "package|launcher"`)**:
  - `ucrt64-headless`: **8/8 PASS** (`210.92 s`: `weapon_quality_delivery`, `weapon_quality_maps`, `engagement_interactive`, `launcher_contract`, `package_consumer`, `dist_components`, `mission_package_consumer`, `equipment_package_consumer`).
  - `ucrt64-release`: **8/8 PASS** (`211.44 s`, identical 8/8 suite).
- **CI Hangar parity (`.github/workflows/ci.yml`)**:
  - `.\fsim.cmd --preset ucrt64-headless hangar stores`: **54 stores, 0 failed** (zero drift across all 54 store models/XMLs/cards after syncing `cj10a.glb` + `cj10a/rcs.bin`).
  - `.\fsim.cmd --preset ucrt64-headless hangar effects`: **89 designs, 0 with something missing**.
  - `.\fsim.cmd --preset ucrt64-headless python tools/models/hangar/rebuild_all.py --jobs 1 --only c172`: **`c172 167 s ok`**, zero byte drift across all generated airframe/aero/damage/liquid/GLB/manifest files; fixed `.github/workflows/ci.yml` exclude glob from `:(exclude)aircraft/*/out` to `:(exclude)aircraft/*/out/*` so timestamped `out/*.json` logs do not false-fail on Git for Windows.

### 3.3 `ucrt64-release` Render, UI, Viewer, Vision, RCS & NVIDIA Flow Calibration

- `fsim_render_tests "~[gpu]"`: **77/77 PASS (6,013 assertions)** (includes new regression test verifying frozen `WorldLayout v9` 15-char truncated `MissionStore::store[16]` prefix resolution on `UH-60` ESSS stations).
- `ctest --test-dir build/ucrt64-release -L "render|ui|viewer" -E "viewer_screenshot"`: **95/95 PASS (`47.99 s`)**.
- `ctest --test-dir build/ucrt64-release` `rcs` + `vision` + `vision_c_abi` + `mandatory_presentation` + `vis_m14_ui` + `vis_m15_ui` + `viewer_session` + all 25 `include_view_*`: **32/32 PASS (`78.05 s`)**.
- `flightsim-flow-calibrate check` (**12/12 PASS, 0 outside tolerance**, RTX 5070 Ti):
  - `spill 3 kg`: `7.46 / 8.37 m (0.89)`, `0.63 / 0.65 s (0.98)`, `0.33 ms/step`
  - `spill 10 kg`: `11.72 / 12.50 m (0.94)`, `0.83 / 0.97 s (0.86)`, `0.34 ms/step`
  - `spill 100 kg`: `26.21 / 26.92 m (0.97)`, `1.97 / 2.09 s (0.94)`, `0.58 ms/step`
  - `spill 1000 kg`: `56.22 / 58.00 m (0.97)`, `3.80 / 4.50 s (0.84)`, `1.54 ms/step`
  - `spill 50 kg @ 47181 Pa, 200 m/s`: `27.94 / 27.57 m (1.01)`, `1.47 / 1.66 s (0.88)`, `0.60 ms/step`
  - `detonation 1/8/30 kg TNT` & `8 kg @ 47181 Pa`: diameter ratios `0.89–1.10`, duration ratios `0.97–1.11`, `0.29–0.40 ms/step`
  - `leak 5/20 kg/s @ 47181 Pa, 100–200 m/s`: flame ratios `0.94–1.08`, `0.46–0.66 ms/step`

### 3.4 Pre-Existing Documented Baseline Failures (Zero Track A–E Regressions)

Full `ucrt64-headless` baseline audit confirmed **zero new regressions** from Tracks A–E; the 7 pre-existing failures out of 1,043 headless tests remain explicitly documented with original provenance:
1. `architecture_boundary` & `architecture_configured` (2 tests): 4 pre-existing tracked files (`tests/reference/frozen_thermal_image_receiver_v1.{h,cpp}`, `tools/maintenance/{,test_}clean_hangar_data.py`), documented since `3883b58` ([sim-m03-full-chain-current.md](sim-m03-full-chain-current.md)). Zero violations on any Track A–E file.
2. `mission_episode` (1 test): pre-existing 1–2 ULP cross-worker/reset difference on `aim120c` (`vehicle/5/inputs/aileron`), documented since `3883b58`.
3. `test_damage.cpp:1979` (1 test): pre-existing `mig29a` `over` burst breaking `tail` instead of `left wing`, documented since `3883b58`.
4. `test_rotorcraft.cpp` (`#99`, `#101`, `#103` — 3 tests, 18 physical assertions): pre-existing since `9f4f3180` (`SIM-M02` 2026-11-01, `docs/data/sim-m02-deferred-rotor-issues-20261101.json`).

---

## 4. B-48 Missile Visual Mesh Triangle Budget Ledger (All 24 AAMs)

Measured directly via `hangar stores` (2026-12-02, replacing the dated 2026-10-22 `42,000–122,000` inventory):

| Missile | Triangles | GLB (kB) | Missile | Triangles | GLB (kB) | Missile | Triangles | GLB (kB) |
| --- | ---: | ---: | --- | ---: | ---: | --- | ---: | ---: |
| `r60m` | 13,158 | 868.9 | `pl10` | 18,946 | 1,058.6 | `r37m` | 23,994 | 1,303.9 |
| `aim9x` | 16,242 | 904.2 | `irist` | 19,576 | 1,079.5 | `magic2` | 24,618 | 1,444.0 |
| `pl15` | 18,482 | 1,011.5 | `r77m` | 19,916 | 1,079.9 | `aim9m` | 25,746 | 1,604.6 |
| `micaem` | 18,610 | 1,033.0 | `pl12` | 21,938 | 1,304.2 | `aim7m` | 27,374 | 1,758.3 |
| `micair` | 18,612 | 1,039.0 | `super530d` | 22,146 | 1,317.5 | `r73` | 27,390 | 1,762.6 |
| `asraam` | 18,758 | 1,011.0 | `meteor` | 23,350 | 1,337.1 | `pl8` | 34,322 | 2,300.4 |
| `aim120c` | 18,818 | 1,131.3 | `r27er` | 35,228 | 2,128.9 | `r27r` | 36,188 | 2,204.3 |
| `aim120d` | 18,818 | 1,131.1 | `r27et` | 35,242 | 2,160.5 | `r27t` | 36,584 | 2,282.0 |

All 24 AAMs are within budgeted manifold solids (`13.2k–36.6k` tris), all 22 tanks/pods are budgeted at `5,960–6,000` tris (`~310–466 kB`), `mk82` at `9,994` tris, and `cj10a` at `45,824` tris.

---

## 5. Physical-Desktop 4K Fullscreen Visual Acceptance (`desktop-gui` MCP)

Executed on the physical host display (`WinSta0\Default`, **NVIDIA GeForce RTX 5070 Ti**, **`3840×2160`**, `1×` real time, `--fullscreen --render-res 4k --sun-utc 19 --no-prefs`, complete scene enabled: Earth imagery, terrain, volumetric clouds, sunlight, aircraft shadows, exhaust/contrails, NVIDIA Flow, and GPU particles):

| Scenario | Verified Visual Evidence (`3840×2160` native capture) | Observed Performance |
| --- | --- | --- |
| **1. `EA-18G` (`B-31`, `B-39`, `B-48`)** | Ventral/front-quarter orbit (`growler-1`, `2,491 m`, `190 m/s`, `23,816 kg`): smoothly closed main gear doors (`B-31`), all 3 `AN/ALQ-99` pods displaying 4-blade nose RAT propellers (`B-39`), 2× `FPU-11` external tanks, `AN/ALQ-218` wingtips, and 2× conformal `AIM-120C`s with real-time self-shadowing. | **Locked `160 FPS`** |
| **2. `UH-60` (`B-32` + `WorldLayout v9` prefix fix)** | Front-quarter orbit (`hawk-1`, `451 m`, `43 m/s`, `9,830 kg`): ESSS stub wings, struts, and all **4× `uh60-tank-230gal` ERFS crashworthy tanks** cleanly mounted below inboard/outboard pylons clear of cabin doors, gear, and rotor disc over 4K terrain & ocean. (Visual inspection caught and fixed the frozen `MissionStore::store[16]` 15-char truncation bug affecting `uh60-tank-230gal`, `gripen-tank-1100l`, and `typhoon-tank-1000l`.) | **Locked `160 FPS`** |
| **3. `C-130J` Cargo Airdrop (`B-34`)** | Airframe & ventral separation (`herc-1`, `1,200 m`, `78 m/s`) at `t = 4.4 s`: custom-mass `463l-pallet` (`3,500 kg`) and `cds-a22` (`600 kg`) cleanly extracted aft of the ramp with zero fire/explosion, matching Python `test_load_limits.py` staged drogue + main canopy terminal descent (`6–11 m/s` / `4–8.5 m/s`). | **Locked `160 FPS`** |
| **4. Whole-Program 1v1 Combat + EMSO + Avionics (`SIM-M12`, `VIS-M11..M15`, `B-48`)** | `calib_1v1_sanity.fsrec` with `--overlays all --workspace avionics --stats 10`: `blue_hornet`, `red_viper`, and live supersonic `AIM-120C` (`8,020 m`, `925 m/s`, `Ma 2.99`) with volumetric clouds, shadows, HSD/RWR MFDs, vehicle list, and Tacview debrief pins. | **Steady `159.9–160.1 FPS`**, `frame avg 6.25–6.26 ms`, `p50 6.24–6.29 ms`, `p99 7.15–7.35 ms`, **`0 late`**, total 4K GPU **`2.578–2.624 ms`** (`clouds march 1.47–1.51 ms`, `vehicles+exhaust 0.006–0.008 ms`, `tactical 3d 0.000–0.054 ms`, CPU `0.0–3.1%`) |

---

## 6. Honest Engineering & Calibration Boundaries (Items Kept Explicitly Open)

Per repository accuracy and honesty rules, engineering simulations and open-source estimates are never relabeled as OEM hardware calibration. The following items remain explicitly open in `docs/backlog.md`:

- **`B-36`** (OEM missile aerodynamic/seeker/CCM hardware calibration): all 24 AAMs pass live 6-DOF envelope, DLZ, and finite-fin acceptance with `basis: "assumed"` / `"derived"` / `"simulated"`, `equipment_calibrated: false`, and nonzero screening uncertainties; exact-model public flight-test datasets remain unavailable.
- **`B-38`** (Owner scope classification of `U-2S`/`RQ-4B` fixed equipment vs. stores): awaits owner decision.
- **`B-50`** (Mk 82 empirical published range-table dataset): 6-DOF vs. RK4 ODE cross-check passes within `0.42%–0.66%`; an independent matched empirical range-table dataset remains open.
- **`B-61`** (Upstream NVIDIA Flow host `VkDevice` injection): heavily mitigated (`VIS-M12` + `VIS-M12b`, locked `160 FPS` at 4K with `0` over-`12.5 ms` frames); upstream `NvFlowDeviceInterface` still lacks host `VkDevice` injection.
- **`B-66`** (Variant-specific radar/sensor hardware error calibration): error mechanisms exist and are method-checked; independent hardware measurement tables remain separate.
