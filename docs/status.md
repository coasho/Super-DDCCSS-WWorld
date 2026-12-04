# Current capabilities and milestone status

> **v1.0.0 (Non-MA Platform Delivered; OEM Calibration & Upper-Layer MA/DRL Tracked Separately):** The headless and Vulkan simulation/visualization platform (`CMake`/`fsim` package/wheel version `1.0.0`), Phase 1 (**SIM-M04** through **SIM-M10**), Phase 2 (**VIS-M11** through **VIS-M15**, **SIM-M11**, **SIM-M12**, and the **24-AAM Calibration Program**), `SIM-M02` rotorcraft closure, multi-turret DIRCM + additive C99/Python DRFM API (`ABI 1.78`), munition ground/water cratering, manned pilot ejection, dual-preset **Platform M5** packaging, and full **35/35** Hangar / **44/44** GPU RCS parity are delivered on `main`. OEM equipment calibration (`B-36`, `B-50`, `B-66`), owner fixed-equipment disposition (`B-38`), upstream NVIDIA Flow single-device interop (`B-61`), and upper-layer MA runtime / combat extension / DRL training remain explicitly open. See [v1.0.0 Release Acceptance](sdk/v1-release-acceptance.md) and the [historical archive](status-archive.md).

## How to read status

- **Implemented** means the current source provides the named behavior; it does not imply blanket acceptance across every aircraft, load or hardware target.
- **Recorded delivery** means a named validation record reports completed checks on its stated build, not a fresh run on the reader's checkout.
- **Partial** means an implementation exists while original roadmap or physical-calibration criteria remain open.
- **Planned** means an accepted objective exists without delivered runtime evidence here.
- **Historical** identifies dated receipts, plans and migration logs archived in [status-archive.md](status-archive.md).

API contracts belong in [`docs/sdk/`](sdk/README.md); accepted architectural constraints remain in their ADRs. Use the [documentation index](README.md), [development guide](development.md) and [resource guide](resources.md) for procedures and ownership rules.

## Current release summary (`v1.0.0`)

- **Version & packaging (`Platform M5`)**: Project version, CMake package config (`fsimConfigVersion.cmake`), C/C++/Python runtime version (`fsim_version()`, `fsim::version()`, `fsim.__version__`), and `abi3` wheel (`fsim-1.0.0-cp311-abi3-win_amd64.whl`) are unified at `1.0.0`. C99 ABI (`ABI 1.78`) and frozen wire layouts (`WorldLayout v9`, `VehicleState`, `fsrec v8`, `DebrisLayoutV1`, `CombatVfxLayoutV1`, `TacticalOverlayLayoutV1`, `AvionicsShowcaseLayoutV1`) remain backward-compatible.
- **Simulation, weapons & mission systems**: Full 35-aircraft (`31` fixed-wing + `4` rotorcraft) and 53-store (`24` AAMs) source-driven Hangar/JSBSim fleet (`35/35` producer-epoch parity, `44/44` GPU `rcs.bin` binding), closing all `SIM-M02` deferred rotorcraft tests (`28/28` native, `4/4` Python, `4/4` liquid) while preserving `docs/data/sim-m02-deferred-rotor-issues-20261101.json` byte-identical. Includes 5-D flyout DLZ/WEZ (`SIM-M04`), ESM/DF/COMINT/RF jamming/multi-turret DIRCM/DRFM deception (`SIM-M05`, `v1.0.0`), EO/IR/IRST/EOTS/LRF (`SIM-M06`), SAR/weather/PNT/Link 16 (`SIM-M07`), OMS/A-GRA/UCI adapters (`SIM-M08`), autonomous 1v1/4v4 encounters (`SIM-M09`), aircraft guns/ballistics/loaded-store RCS (`SIM-M10`), and deterministic parallel multi-missile acceleration (`SIM-M11`).
- **Visualization, destruction & debrief (`VIS-M11`..`VIS-M15`, `v1.0.0`)**: Multi-tier combat damage & JoltPhysics 6-DOF debris, munition ground/water cratering (`B-59`), data-driven manned pilot ejection (`ejection_seat`), unified Vulkan compute GPU combat particles, 3-D volumetric EMSO & engineering overlays (RCS/X-Ray/Kill-Cam), Avionics MFDs, 3-mode Fog-of-War (`truth == 0` under `AgentFogOfWar`), Tacview replay debrief, and locked `160 FPS` native 4K fullscreen (`3840x2160`, 1x real time, complete scene enabled on RTX 5070 Ti). See [v1.0.0 Release Acceptance](sdk/v1-release-acceptance.md) and [SIM-M12 Program Acceptance](sdk/sim-m12-program-acceptance.md).

## Capability map

| Area | Current state | Contract and evidence | Limits and remaining work |
| --- | --- | --- | --- |
| Native simulation and SDK | Implemented: caller-driven `World`, JSBSim flight, environment, effects, scenarios, recording, C++/C99/Python interfaces and `VecEnv`. | [SDK index](sdk/README.md), [world](sdk/world.md), [c_abi](sdk/c_abi.md), [python](sdk/python.md), [VecEnv](sdk/vecenv.md). | Public interfaces live under `include/fsim`; only the C99 ABI and `abi3` wheel are cross-toolchain ABI-stable. |
| Vehicle Interface and Flight Autonomy | Implemented control stack, activities, grants, performance/navigation reports, routes, patterns, launch and recovery across 35 aircraft. | [Control API](sdk/control.md), [Vehicle Interface](architecture/modules/simulation/vehicle-interface.md), [Flight Autonomy](architecture/modules/simulation/flight-autonomy.md), [testbench](../src/applications/testbench/README.md). | Applicability varies by aircraft; open stability/tuning notes remain in [backlog](backlog.md). |
| Agent, MA core, range and referee separation | Implemented scoped Agent handles, service bindings, legal reports, authority checks, mission episodes/batches and process proxies (AB-1..AB-6, M0..M8 generic). | [Agent API](sdk/agents.md), [ADR-31](architecture/design/agent-boundary.md), [mission training](sdk/mission-training.md), [boundary table](sdk/boundary.md). | `Agent` `truth == 0` enforced across `2,068` entry points. Combat MA extension handlers and full J5/J9/Viewer joint acceptance remain pending. |
| Mission Systems, RF, RCS, Radar, EW & OMS | Implemented payloads, RF/P.528, GPU-baked RCS (`44/44`), detection & signal radars, ESM/DF/COMINT, RF noise + DRFM deception, multi-turret DIRCM, EO/IR, SAR/weather/PNT, Link 16, guns and OMS adapters. | [Mission Systems API](sdk/mission-systems.md), [ADR-30](architecture/modules/simulation/adr-30-mission-systems.md), [SIM-M05](sdk/sim-m05-esm-ea-comint.md). | Unpublished jammer ERP, ESM floors and seeker/radar tuning remain `basis: assumed` (`equipment_calibrated: false`). |
| Aircraft and store generation (Hangar) | Implemented unified source-driven geometry, mass, shared VLM, JSBSim generation and meshes across 35 aircraft and 53 stores (`35/35` producer-epoch parity). | [Resource ownership](resources.md), [Hangar guide](hangar-system.md), [SIM-M02 receipt](data/sim-m02-final-closure-20261101.json). | All 88 engineering designs are `engineering-complete-uncalibrated`; OEM flight-test calibration is not claimed (`B-36`, `B-50`, `B-66`). |
| Native missile engagements, DLZ/WEZ & damage | Implemented 24-AAM native 6-DOF flight, finite fins, radio/imaging-IR/reticle seekers, 5-D flyout DLZ/WEZ (`SIM-M04`), countermeasures, fuzes, 5-grade damage, JoltPhysics debris, craters and ejection. | [Engagement contract](sdk/engagement.md), [SIM-M04](sdk/sim-m04-dlz-wez.md), [weapon controls](sdk/weapon-controls.md), [SIM-M11](sdk/sim-m11-weapon-sensor-perf.md). | All 24 AAMs pass live 6-DOF acceptance (`headon 24/24`, `nom70 21/24`, `evade 7g 20/24`, `hobs 6/6`); parameters remain engineering estimates (`equipment_calibrated: false`). |
| Native viewer, VFX, overlays & vision | Optional Vulkan/VSG viewer and `fsim_vision.dll`: terrain, shadows, clouds, NVIDIA Flow, compute GPU particles, 3-D EMSO/engineering overlays, Avionics MFDs, Fog-of-War and Tacview debrief. | [Viewer](sdk/viewer.md), [vision](sdk/vision.md), [VIS-M13](sdk/vis-m13-gpu-particles-combat-vfx.md), [VIS-M14](sdk/vis-m14-emso-overlays-cameras.md), [VIS-M15](sdk/vis-m15-avionics-showcase-debrief.md), [v1.0.0](sdk/v1-release-acceptance.md). | Native 4K fullscreen verified at `155-160 FPS` on RTX 5070 Ti; upstream NVIDIA Flow single-device interop tracked under `B-61`. |
| Testbench & validation | Flight Autonomy, platform and stability scenarios active; legacy `tactics.bvr` prototype retired. | [Testbench guide](../src/applications/testbench/README.md), [development guide](development.md). | Wall-clock RTF/timing gates are split under the `perf` CTest label (`-LE perf` in shared CI; runnable locally via `ctest -L perf`). |

## Milestones

Use domain-qualified milestone names in all status reports. Detailed dated receipts live in [status-archive.md](status-archive.md).

| Milestone | Scope | Current disposition |
| --- | --- | --- |
| **Platform M0-M5** | Simulation, terrain, SDK/RL, viewer, vision, packaging and `v1.0.0` release. | **Delivered (`v1.0.0`, `d05de371` + hardening)**; dual-preset `dist`, installed C++/C99/Python consumers, `35/35` Hangar and `44/44` RCS verified. See [v1.0.0 Release Acceptance](sdk/v1-release-acceptance.md). |
| **Architecture A1-A6 / ARCH-01..10** | Three-domain native module boundaries, executable policy checks and SDK adapter separation. | **Delivered and enforced** via `architecture_boundary`, `architecture_configured` and `sdk_boundary` (`0` violations). |
| **SIM-M01 / SIM-M02** | Unified VLM/Hangar engineering completeness across 31 fixed-wing, 4 rotorcraft and 53 stores. | **Closed uncalibrated**: fixed-wing/stores 2026-11-01; all 4 rotorcraft populations closed 2026-12-03 (`d6b54d75`). Historical deferral JSON preserved byte-identical. |
| **SIM-M03** | Independent native weapon physics, finite fins, seekers, fuzes, liquid/fragment damage and variant calibration. | **Partial (native physics delivered; OEM calibration open)**: native physics gates and 24-AAM calibration delivered; OEM equipment calibration remains open (`B-36`, `B-50`, `B-66`). |
| **SIM-M04..SIM-M12** | 5-D DLZ/WEZ, ESM/EA/COMINT, EO/IR, SAR/PNT/comm, OMS, 1v1/4v4 encounters, guns/RCS, multi-missile perf, whole-program closure. | **Delivered on `main`**; see [SIM-M12 Program Acceptance](sdk/sim-m12-program-acceptance.md) and [v1.0.0 Release Acceptance](sdk/v1-release-acceptance.md). |
| **VIS-M11..VIS-M15** | Multi-tier destruction/debris, 4K optimization, GPU particles/VFX, 3-D EMSO overlays, Avionics MFDs, Fog-of-War, X-Ray/Kill-Cam, debrief, craters & ejection. | **Delivered on `main`**; verified at native 4K fullscreen (`155-160 FPS`, RTX 5070 Ti). |
| **MA Training M0-M8 (Generic)** | Frozen generic schemas, service binding (M1), noncombat reports (M2), equipment reports, episode lifecycle (M4), public gateway (M5 core), noncombat composition (M6), batch training (M7 core) and generic joint checks (M8 generic). | **Generic/noncombat foundations delivered on `main`** (`M4`, `M6` noncombat, `M7` core independently accepted; `M5` core & `M8` generic implemented). See [MA validation](sdk/ma-training-validation.md). |
| **MA Training Full (Combat & Upper Layer)** | Combat gateway extension handlers, full M5/M6/M7, J5/J9/combat J3/J8/J10, complete joint Viewer acceptance, formal upper-layer MA runtime and DRL training. | **Pending / subsequent upper-layer track**; requires owner extension contracts and joint acceptance. |

## Open boundaries

| ID / Track | Status | Reason and boundary |
| --- | --- | --- |
| `B-36`, `B-50`, `B-66` | Open | OEM/flight-test calibration for aircraft/AAM/Mk 82 equipment parameters (`equipment_calibrated: false`; no unverified real-world performance claims). |
| `B-38` | Open | Owner disposition of fixed-equipment authoring rules. |
| `B-61` | Open | Upstream NVIDIA Flow single-device Vulkan interop (host-owned Flow device remains by design). |
| Full MA combat extensions & upper-layer DRL | Pending | Combat gateway extension handlers (`M5` full), full `M6`/`M7`/`M8` combat joint cases (`J5`, `J9`, Viewer joint acceptance), and formal upper-layer MA/DRL runtime. |

## Historical delivery and verification archive

All dated milestone receipts, Phase 1/2 delivery blocks, architecture A1-A6 / ARCH-01..10 verification logs, HC-xx review corrections, workflow gap notes and cleanup records are preserved in [status-archive.md](status-archive.md).
