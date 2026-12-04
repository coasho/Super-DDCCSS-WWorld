# Native Viewer 4K Vulkan Validation, B-61 Zero-Copy Interop & Interactive Acceptance (2026-12-03)

- **Date:** 2026-12-03
- **Branch:** `main` (post-`v1.0.0` 20-item non-MA engineering completion track)
- **GPU / Validation Layer:** NVIDIA GeForce RTX 5070 Ti (`apiVersion 1.4.357`, driver `621.14`), Khronos Vulkan Validation Layers `1.4.357.0` (`D:/ENV/DevLanguages/Cpp/msys2/ucrt64/bin/VkLayer_khronos_validation.dll` via `VK_LAYER_PATH`)
- **Capture Mechanism:** Host interactive desktop `desktop-gui` MCP (`WinSta0\Default`, `dxcam-dxgi`), fullscreen at primary display resolution (`3840x2160`), real time (`1x`), complete scene enabled (Earth imagery, elevation, ocean, volumetric clouds, sunlight, shadows, exhaust/condensation/contrails, NVIDIA Flow combustion, debris, combat VFX, EMSO/Avionics overlays)

---

## 1. Vulkan Validation Layer (`--debug-layer`) Acceptance

### 1.1 Defects Caught and Repaired on First Live `--debug-layer` Sweep

| VUID | Root Cause | Fix |
| --- | --- | --- |
| `VUID-VkDeviceCreateInfo-enabledLayerCount-12384` | VSG forwarded `traits->requestedLayers` to `vkCreateDevice` after instance creation; `Offscreen.cpp` passed `layers` to `vsg::Device::create`. Vulkan deprecates device layers. | Cleared `traits->requestedLayers` in `Viewer::create()` immediately after `window_->getOrCreatePhysicalDevice()` (preserving `VK_LAYER_KHRONOS_validation` on `VkInstance`), and passed `vsg::Names{}` for device layers in `Offscreen.cpp`. |
| `VUID-vkCmdWriteTimestamp-None-00830` | `vsg::ViewDependentState::preRenderCommandGraph` traversed the shared scene subgraph (containing `GpuTimer::Mark` queries `4..13`) on a separate shadow-map command buffer prior to `beforePass`'s `GpuTimer::Reset`. | Guarded `GpuTimer::Mark::record()` in `src/visualization/render/GpuTimer.cpp` to emit `vkCmdWriteTimestamp` only on the command buffer that executed `Reset::record()` and at most once per reset generation. |

### 1.2 Post-Fix Clean Validation Runs

- **Live `--demo` (`--debug-layer --fullscreen --render-res 4k --demo --stats 6`, log `flightsim-viewer-20261203-223623.log`):**
  - Confirmed `validation on, external_memory_win32`, `NVIDIA Flow B-61 GPU external-memory interop armed: 378x200x200 RGBA16F (115 MB x2 VRAM, 0 B PCIe readback)`, and `NVIDIA Flow B-61 zero-copy Vulkan external-memory unpack pipeline ready (0 B PCIe readback)`.
  - **`0` Vulkan validation errors, `0` validation warnings.**
- **Live Combat Explosion Replay (`--debug-layer --fullscreen --replay midair_kill.fsrec --stats 3.5`, log `flightsim-viewer-20261203-223746.log`):**
  - Native `3840x2160` fullscreen across live `t = 1.4 s` detonation (`8.14 kg TNT` + `332.9 kg` fuel spills), saturating up to **`3,086` active Flow leaves / `21` pages** through `flow_interop_unpack.comp` -> `flow_light.comp` -> `flow_march.comp` -> `flow_composite`.
  - **`0` Vulkan validation errors, `0` validation warnings** (`ValidationErrors=0`).
- **Post-SparseTable-Fix Validation Replay (`--debug-layer --fullscreen --render-res 4k --replay midair_kill.fsrec --screenshot b61_val_midair_2_5.png --screenshot-clock replay --screenshot-after 2.5`, log `flightsim-viewer-20261203-225022.log`):**
  - **`0` render-loop / B-61 validation errors** across full `3840x2160` detonation playback (`b61_val_midair_2_5.png` verified crisp billowing fireball & clouds).
  - Note: one informational `UNASSIGNED-non-acquired-swapchain-image-used` message occurred strictly during offline post-present swapchain readback in `Viewer::screenshot()` (not present during normal interactive rendering).

---

## 2. `B-61` NVIDIA Flow Zero-Copy Vulkan External-Memory Interop Verification

- **Architecture:** `Viewer` enables `VK_KHR_external_memory_win32` + `VK_KHR_external_semaphore_win32` and passes its physical device UUID to `FlowSolver`. `FlowSolver` matches the GPU UUID, enables `enableExternalUsage = NV_FLOW_TRUE`, disables CPU NanoVDB export & PCIe readback (`nanoVdbExport.enabled = readbackEnabled = NV_FLOW_FALSE`), allocates double-buffered `OPAQUE_WIN32` GPU device buffers (`378x200x200 RGBA16F` + `sparseTable` level-0 global block pool map, `115 MB x 2 VRAM`), and copies `render.densityTexture` + `render.sparseBuffer` (`lv.blockLevelOffsetGlobal`) purely on-GPU. `FlowVolumes::InteropUnpack` imports both Win32 external buffers into VSG's `VkDevice` (`VkImportMemoryWin32HandleInfoKHR` + `VkMemoryDedicatedAllocateInfo`), explicitly registers dynamic `brickMeta_` and `unpackParams_` buffers with `vsg::TransferTask`, and dispatches `assets/clouds/shaders/flow_interop_unpack.comp` (decoding Flow's exact `NvFlowTableValueToIndexRead` sparse-pool coordinates) directly into the pure-GPU `144^3 RG16F` `flowAtlas` image.
- **Visual & Calibration Parity:**
  - `b61_strike_10_6_fixed.png` (`3840x2160`, `strike.fsrec` replay `t = 10.6 s`, `159 FPS`): visually inspected — billowing incandescent fireball and turbulent smoke plume over sunlit ocean with zero seams or block artifacts.
  - `flightsim-flow-calibrate.exe check`: **`0 of 12 cases outside their tolerance`** (`12/12 PASS`).
  - `fsim_render_tests.exe "[b61]"`: **`22/22 assertions PASS`** (double-buffer slot `0 -> 1` ping-pong, `fields().bytes == 0`).
- **Measured Performance (`strike.fsrec`, `--follow 0 --chase-distance 160 --stats 14 --stats-budget 12.5`, log `flightsim-viewer-20261203-223845.log`):**
  - Peak fireball (`t = 10..11 s`, `3,786–4,096` active leaves, `28–32` pages): **`160.0–160.1 fps`** (`frame avg 6.25 ms`, `0 of 322` frames over `12.5 ms`).
  - `frame thread avg`: **`0.013–0.014 ms`** (eliminating 12 MB/step CPU atlas staging); `packing avg`: **`0.04–0.16 ms`**; `flow light + unpack`: **`0.012–0.020 ms`**; **`0 B` PCIe CPU readback**.

---

## 3. Full Interactive 4K Viewer Acceptance

| Flow | Evidence & Observed Result |
| --- | --- |
| Live Avionics MFD & 3-D EMSO Overlays (`vis_m15_showcase.fsrec`, `--overlays all --workspace avionics --fog-of-war truth`) | `accept_01_avionics_4k.jpg` (`3840x2160`, `152–157 FPS`): live 3-D AN/APG-68(V)9 radar scan cone + ESM rays, Range-Doppler PRF `9.9 kHz` matrix, jamming burn-through `23.9 km`, 360-deg RWR threat ring (`+26.1 dB`), HSD tactical scope, gun ammo (`500/500`), CG readout, and 4-aircraft roster. |
| Interactive Camera, Replay Controls & Fog-of-War (`vis_m15_showcase.fsrec`, `--workspace emso --fog-of-war split --camera orbit`) | `accept_02_camera_fow_4k.jpg` (`3840x2160`, `157 FPS`) & `accept_04_emso_split_4k.jpg` (`161 FPS`): verified Orbit camera, live Split Fog-of-War (`Referee Truth` vs `Agent Fog-of-War truth == 0`), active ARH terminal seeker lock cone (`20 km, +-60 deg`), Missile Seeker MFD (`1.8 km`, `0.6 G`), replay pause (`Space`), and single-step (`.`). |
| Top-Bar Scheme B Studio Header & Window Controls (Minimize / Windowed-Fullscreen Toggle / Close) | Verified at `3840x2160` fullscreen and bordered dark-chrome windowed mode (`scheme_b_final_full.jpg`, `scheme_b_final_win.jpg`, `accept_01..04`); clean `exit_code = 0` shutdown via `desktop_stop` and interactive controls. |
| Mandatory Presentation CLI Contract (`HC-46`) | Legacy `--no-gui`, `--no-effects`, `--no-sun`, `--elevation none`, and `--time-factor` explicitly rejected with nonzero exit code (`mandatory_presentation` CTest PASS). |

*Scope note: this record covers non-MA native Viewer Vulkan validation, B-61 zero-copy GPU interop, and interactive 4K workstation acceptance. Generic/combat MA joint Viewer acceptance remains tracked under the upper-layer MA program.*
