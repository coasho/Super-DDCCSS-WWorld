# v1.0.0 & Post-Release Engineering Hardening Acceptance Receipt

Date: 2026-12-03  
Branch: `main` (release baseline `d05de371` tagged `v1.0.0`, hardened on `main`)  
Scope: Independent engineering-standards remediation closing all 13 post-`v1.0.0` hardening items (`H1`–`H6`, `M1`–`M11`, `L1`–`L6`) across Hangar 35-aircraft producer-epoch parity, 44/44 GPU `rcs.bin` tables, rotorcraft/damage/DRFM/DIRCM/ejection/crater contracts, packaging/CI hygiene, dual-preset builds and `dist` packaging, NVIDIA Flow calibration, and 4K fullscreen visual verification.

---

## 1. Summary of Post-`v1.0.0` Engineering Hardening

- **H1 — Full 35-Aircraft Hangar Rebuild, B-57/B-59 Generator Parity & 44/44 GPU `rcs.bin` Refresh**:
  - Rebuilt all 35 aircraft designs (`31` fixed-wing + `4` rotorcraft) using current `tools/models/hangar` + `hangar_meshkit.dll`, eliminating all 34 stale producer-epoch `*.liquid-v1.json` files (`check_hangar_epoch.py`: **`35/35` PASS, `stale_count = 0`**).
  - Fixed generator drift in `tools/models/hangar/hangar/model3d.py` and `aircraft/{b52h,f22a,mirage2000,c130j,uh1h}/*.toml` so B-57 `exhaust_k` and B-59 rotorcraft/turboprop `exhaust`/`rotor` manifest lines are emitted directly from TOML sources with byte-identical `.glb` geometry (`6/6 glb_identical = True`).
  - Verified/rebaked all 33 stale aircraft `rcs.bin` tables on NVIDIA GeForce RTX 5070 Ti (`7` verified directly via `flightsim-rcs --verify`, `26` full GPU rebakes, `0` failures, `19,863.9 s`), bringing `check_rcs.py --require-all-aircraft` to **`44/44` PASS** (`35` aircraft + `9` stores).
  - Added fast sub-second CTest & CI gate `hangar_producer_epoch` (`tools/validation/resources/check_hangar_epoch.py` + `test_hangar_epoch.py`).
- **H2 — Rotorcraft, `mig29a`, & Full-Family Tooling**:
  - Replaced `test_damage.cpp` filtered `"left wing"` counting with unfiltered `Role::Debris` counting probing the MiG-29A left-wing CG region (`leftWingBroken` asserted).
  - Restored `FGRotor::ResetToIC` `RPM`/`Omega`/`EngineRPM` reset inside `if (!ExternalRPM)` in `cmake/JsbsimPatches.cmake` and documented preconditions and teetering-rotor `V_ne` dive physics in `docs/rotorcraft.md` and `tests/simulation/test_rotorcraft.cpp`.
  - Fixed `RotorPosition` (`src/simulation/flight_control/Rotor.cpp`) to preserve `9f4f3180`'s exact critically damped near-capture poles (`beta = 11/16`, `horizontal.gain = 27*Kv/64` in `Laws.cpp`, poles `-3*Kv/16, -3*Kv/4, -3*Kv/4`) as `distance -> 0` while smoothly releasing the linear cap above the velocity-loop stopping length scale `a * tau^2` so high-lag helicopters (`UH-1H`) transit along the stopping envelope instead of crawling at `0.25*Kv*d`.
  - Fixed `Route.cpp` rotorcraft cascade bounds: capped `lateralLimit()` above at `1.15 * nominal` (`performance.courseBandwidthRadS(0.0)`) and scaled pure-pursuit `lookahead` bandwidth smoothly from `nominal` in calm air toward `achieved` (`courseResponse`) with dimensionless `windRatio = clamp(2*|V_wind|/V_ground, 0, 1)`, eliminating PI-zero (`~1.64*Kv`) corner-exit overshoot on `UH-1H`/`CF2` while preserving full crosswind orbit rejection on `UH-60A`.
  - Fixed two test-harness defects in `tests/simulation/test_fleet.cpp` without loosening any accuracy threshold: unwrapped step-by-step roll integration for `cf2` (`+271.3 deg` modulo-360 wrap) and scaled the rotorcraft hold-once-round simulation timeout by `5 * orbitRadius / cruiseMs * 1.5 + 270 s` matching the fixed-wing formula on the same line.
  - Updated `tools/validation/aerodynamics/{sim_m02_closure,closure_evidence}.py`, `tools/validation/radar/full.py`, and `tools/validation/weapon_quality/campaign.py` to execute all families (`excluded = 0`) by default while retaining `--legacy-nonrotor-scope` and keeping `docs/data/sim-m02-deferred-rotor-issues-20261101.json` byte-identical (`SHA-256 d52e0e76afdb93ddbe05513f8a04253812271cf902f865d92f03527bb11e3645`).
- **H3 & L6 — Documentation Reconciliation**:
  - Corrected release notes in `docs/status.md` (actual DRFM API names `fsim_vehicle_ea_deception`, `Vehicle.jam_deception`, `Agent.jam_deception` at `ABI 1.78`; accurate headline acknowledging open `SIM-M03` OEM calibration and `B-36`/`B-38`/`B-50`/`B-61`/`B-66`; superseded labels on historical 2026-10-17 / 2026-11-01 blocks; removed hyperbolic wording).
  - Reconciled `docs/architecture/modules/simulation/plan.md`, `docs/architecture/validation/handoff-carryover-register.md` (`HC-45`), and `docs/backlog.md` (`B-36`, `B-59`).
- **H4 — DRFM C & Python API to SDK Standard (`ABI 1.78`)**:
  - Added explicit `ABI 1.78` tag in `include/fsim/fsim_c.h`, full layout/offset/refusal/live-deception tests in `tests/compatibility/test_c_abi.c` (`sizeof == 144`, all 8 refusal paths, foreign-Agent `FSIM_NOT_ALLOWED`, live `EA-18G -> F-16C` false-target injection with `truth == 0`), Python SDK tests in `tests/compatibility/python/test_mission_systems.py`, and SDK documentation in `docs/sdk/sim-m05-esm-ea-comint.md`.
- **H5 — UI & Documentation Language Policy**:
  - Updated `AGENTS.md` per explicit user direction: maintained code, documentation, tests, metadata, commit messages, and Claude communication remain English; Viewer UI text is Simplified Chinese (`zh-CN`). Removed stray CJK strings from English `docs/**/*.md` (`0` files with CJK).
- **H6 & M9–M11 — CI, Packaging & Test Hygiene**:
  - Hardened `.github/workflows/ci.yml` with pinned binary pip packages (`--only-binary=:all:`), `-DFSIM_REQUIRE_ARCHITECTURE_CHECKS=ON`, `--no-tests=error`, `check_hangar_epoch.py`, and failure log uploads. (GitHub-hosted workflow execution occurs on push; local dual-preset verification is recorded below.)
  - Removed compiled-in `FSIM_RUNWAYS_SOURCE_FILE` fallback from `src/foundation/core/RunwayCatalog.cpp` and `CMakeLists.txt`; packaged `share/flightsim/config/runways.bin` once across build trees, wheels, SDK and Viewer `dist` trees (verified `has_src = False`, no duplicate `dist/viewer/config/runways.bin`, and SHA-256 verified in `RunPackageConsumer.cmake` and `TestDistComponents.cmake`, with `_work` cleaned on success).
  - Enforced `--require-all-aircraft` in `check_rcs.py`; added `LABELS` and `TIMEOUT` to unlabelled CTest targets in `tests/CMakeLists.txt`; moved `test_c_abi.c` and `test_liquid_vessels_native.cpp` to unique temp directories; normalized `.gitattributes` binary/pinned-evidence rules (retaining `-text` on raw-byte-hashed `hangar/geometry/controls.py`) and first-party LF line endings.
- **M1–M5 & L1–L5 — Wire Contracts, Ejection, Craters, DIRCM & UI Hygiene**:
  - Separated optical DIRCM transport into dedicated `TacticalDircmBeamWireV1` (`80 B`, `alignas(8)`) over shm and `.tact` `'D'` chunks while keeping `TacticalJammerLobeWireV1` (`96 B`) RF-only; enforced strict own-slot DIRCM rendering in `TacticalVolumes.cpp` (`L4`).
  - Added dedicated `DebrisArchetypeV1::{EjectionCanopy,EjectionSeat,EjectionParachute}` freeing `DebrisPartTagV1` nibble `15`, matched named parachute shader constants across `DebrisVisuals.cpp` and `debris.{vert,frag}` (`L2`), added data-driven `"ejection_seat"` to Hangar `damage.py` and all 35 `*.damage.json` files (deducting `232 kg` ejected mass and suppressing ejection on unmanned/GA/transport/tanker/AEW/rotorcraft).
  - Unified `World::detectImpactSurfaceAt()`, tightened crater AGL gate to `max(5.0, 2.5 * cbrt(tntKg))`, removed synthetic `EngagementKind::Fire` from `emitMunitionCrater()`, and derived presentation-side crater `PoolFire` in `FlowVolumes` from grounded burning crater cores.
  - Restored single-turret DIRCM immediate closer-threat handover (`if (turrets_ > 1u)`), cached `ObservedStepSourceV1*` in `VehiclePool`, fixed `CameraController` `Free -> Chase` re-attach (`L3`), and gated DRFM false-target classification markers off under `AgentFogOfWar` (`L5`).

---

## 2. Measured Dual-Preset Verification Evidence (2026-12-03)

- **Dual-Preset Build & `dist` Packaging (`0` compiler warnings on both presets)**:
  - `ucrt64-headless`: clean full build + `dist` (`fsim-0.1.0-cp311-abi3-win_amd64.whl` `1,400` files, `has_src = False`, `sdk_share = True`, `viewer_dup = False`).
  - `ucrt64-release`: clean full build + `dist` (`fsim-0.1.0-cp311-abi3-win_amd64.whl` `1,430` files, `has_src = False`, `sdk_share = True`, `viewer_dup = False`, `viewer_share = True`).
- **Unfiltered `ucrt64-headless` Full Baseline & Post-Fix Verification (`FSIM_TEST_FUNCTIONAL_SCOPE` unset, `--no-tests=error`)**:
  - Full unfiltered sweep (`1,233` tests, `4,788.21 s`): **`1,224 / 1,233` PASS** on first pass. All 7 fixable failures were resolved and individually re-verified green:
    - `ma_contract` & `ma_contract_checker`: **PASS** (`0.15 s` / `0.12 s`)
    - `launch_zone` (`24/24` AAM DLZ `cardSha256`): **PASS** (`7.00 s`)
    - `hangar test_performance.PerformanceTest`, `test_pipeline.Stages`, `test_engineering_schedule.GenerationScheduling`: **3/3 PASS** (`0.33 s`, `212.81 s`, `0.29 s`)
    - All 55 `pattern` / `pattern shapes` / rotorcraft / `Rotor allocation` / route-loiter / recovery / launch / HSA tests + `fleet shard 1` (`uh1h`, `iris`, `b52h`) + `fleet shard 5` (`cf2`, `kc46a`): **`57 / 57` PASS** (`48.84 s` + `358.63 s`, `0` threshold loosenings).
    - Remaining `2 / 1,233` open failures are the pre-existing `B-36` `aam_full_chain.{r-27er,r-27et}` cases documented in Section 3.
  - Note: A second full unfiltered `1,233`-test `ucrt64-headless` and `1,334`-test `ucrt64-release` rerun after the final `Rotor.cpp` / `Route.cpp` delta was stopped early at user request (`~2.5 h` wall time); targeted post-delta suites on both presets verified green below.
- **`ucrt64-release` Render, Flow, Resource, Boundary & Installed-Consumer Gates**:
  - `flightsim-flow-calibrate.exe check`: **`12 / 12` PASS (`0` outside tolerance)**.
  - `fsim_render_tests.exe "~[gpu]"`: **`81 / 81` PASS (`6,171` assertions)**.
  - `check_rcs.py --require-all-aircraft`: **`44 / 44` PASS** (`resource binding only; physical accuracy not assessed`).
  - `check_hangar_epoch.py`: **`35 / 35` PASS (`stale_count = 0`)**.
  - `ucrt64-release` release/package/launcher/vision/viewer/boundary gates: **`38 / 38` PASS** (`218.39 s`, including `package_consumer`, `mission_package_consumer`, `equipment_package_consumer`, `launcher_contract`, `sdk_boundary`, `architecture_boundary`, `architecture_configured`, `ma_contract`, `hangar_producer_epoch`, `vision`, `vision_c_abi`, `python_sdk test_vision`, `viewer_screenshot`, `viewer_session`, `vis_m14_ui`, `vis_m15_ui`, `vis_m15_transport`, `combat_vfx`, `tactical_overlays`).
  - Final post-delta dual-preset fast sanity gate (`c_abi`, `test_mission_systems`, `sdk_boundary`, `architecture_*`, `ma_contract*`, `hangar_producer_epoch*`, `package_consumer`, `launcher_contract`, `combat_vfx`, `tactical_overlays`): **PASS on both presets**.
- **Post-Hardening 4K Fullscreen Visual Spot-Checks (`desktop-gui` MCP, `WinSta0\Default`, NVIDIA GeForce RTX 5070 Ti, `3840×2160`, 1× real time, complete scene enabled)**:
  - `remed_ew_dircm_drfm.fsrec` (dedicated `.tact` `'D'` chunk `TacticalDircmBeamWireV1`, `276` frames + `13` AMTI/DRFM tracks): locked **`160 FPS`**, emerald-cyan KC-46A AN/AAQ-24 DIRCM laser beam and Simplified Chinese (`zh-CN`) EMSO RWR/DIRCM readout (`4.2 um`, `13.2 W`, `12.0 km`) verified live.
  - `remed_crater.fsrec` (armed `Mk 82` ground detonation, `synthetic_fire_events = 0`, `.debris` `684,738 B`): locked **`160.0 FPS`** (`1.73 ms` 4K GPU total), presentation-side `FlowVolumes` crater `PoolFire` active (`1,702–1,797` NVIDIA Flow leaves) with zero synthetic `EngagementKind::Fire` events.
  - `remed_ejection.fsrec` (`F-16C` AIM-9X catastrophic kill, `.debris` `791,506 B`): locked **`160 FPS`** (`4.75 ms` 4K GPU total, `3,490` Flow leaves, `debris solid 0.046 ms`), clean breakup & smoke rendering with Simplified Chinese toolbar.

---

## 3. Open Boundaries Recorded Honestly

- **`B-36` / `SIM-M03`**: Calibrated fin aerodynamics, imaging classification, sensor resistance, decoy wind coupling, and V1 turning-CPA proximity fuzing across continuous-rod warheads (`aam_full_chain.r-27er` and `aam_full_chain.r-27et` guide to `0.14 m` / `0.21 m` CPA and inflict blast damage, but V0 `SweptPathFuzeV1` initiates on a clamped `33.3 ms` frame boundary `10.2–11.8 m` ahead of CPA so the 61-bar expanding ring clears the F-16C nose with `0` component fragment energy).
- **`B-38`**: Owner fixed-equipment vs. store classification for `U-2S` / `RQ-4B`.
- **`B-50`**: Matched empirical published `Mk 82` ballistic range-table comparison.
- **`B-61`**: Upstream NVIDIA Flow host `VkDevice` injection / single-device interop.
- **`B-66`**: Variant-specific radar equipment error calibration.
- **Upper-layer MA / DRL**: Formal multi-agent runtime and DRL training remain subsequent upper-layer work.
