# B-50 Mk 82 Free-Fall Bomb Multi-Profile Ballistic Audit

Date: 2026-12-03. Scope: native 6-DOF JSBSim `jsbsim:mk82` (`assets/stores/mk82.json`, `aircraft/mk82/mk82.xml`) released from `jsbsim:f16c` across level, dive, headwind, and tailwind envelopes compared against a standard-atmosphere point-mass RK4 exterior-ballistics reference (`tests/simulation/test_sim_m10_guns_rcs_ballistics.cpp`, `[sim-m10][ms][b50][matrix]`).

## Measured 7-Profile Verification Matrix (`ucrt64-headless`, `2026-12-03`)

Authored store anchors (`assets/stores/mk82.json`): mass `226.8 kg` (500 lb nominal Mk 82 LDGP), `drag_area_m2 = 0.00952846 m²` (Mach-0.6 subsonic $C_{D0} \cdot S_{\text{ref}}$ derived from Hangar aerodynamic model).

| Release Profile | Release $h_0$ (m) | Sim TOF (s) | RK4 TOF (s) | TOF Err (%) | Sim Range (m) | RK4 Range (m) | Range Err (%) | Sim $V_{\text{imp}}$ (m/s) | RK4 $V_{\text{imp}}$ (m/s) | $V_{\text{imp}}$ Err (%) | Impact Angle (°) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Level 1,500 m, 220 m/s, calm | 1,499.32 | 17.24 | 17.255 | 0.087 | 3,629.70 | 3,634.82 | 0.141 | 261.16 | 260.01 | 0.440 | 39.28 |
| Level 3,000 m, 250 m/s, calm | 2,999.33 | 24.76 | 24.787 | 0.109 | 5,816.35 | 5,809.60 | 0.116 | 317.77 | 315.41 | 0.750 | 46.23 |
| Level 4,500 m, 240 m/s, calm | 4,499.31 | 30.64 | 30.612 | 0.090 | 6,872.80 | 6,851.07 | 0.317 | 340.56 | 343.71 | 0.917 | 53.38 |
| 30° Dive 3,000 m, 230 m/s, calm | 2,972.11 | 15.68 | 15.687 | 0.045 | 2,982.66 | 2,980.72 | 0.065 | 314.42 | 312.55 | 0.601 | 54.48 |
| 45° Dive 3,500 m, 220 m/s, calm | 3,462.57 | 15.28 | 15.288 | 0.055 | 2,270.38 | 2,266.36 | 0.177 | 322.82 | 321.26 | 0.486 | 63.74 |
| Level 3,000 m, 250 m/s, headwind -20 m/s | 2,999.33 | 24.74 | 24.774 | 0.136 | 5,753.74 | 5,745.85 | 0.137 | 313.59 | 311.79 | 0.576 | 46.77 |
| Level 3,000 m, 250 m/s, tailwind +20 m/s | 2,999.31 | 24.78 | 24.782 | 0.006 | 5,873.46 | 5,864.81 | 0.147 | 321.14 | 318.85 | 0.719 | 45.78 |

Additional calm + 20 m/s crosswind check (`[sim-m10][ms][b50]`, 3,000 m, 220 m/s) confirms positive downwind lateral drift (`15 m < drift < 400 m`), while headwind/tailwind profiles shift horizontal range monotonically (`5,753.74 m < 5,816.35 m < 5,873.46 m`).

Across all seven profiles spanning subsonic to high-transonic impact speeds (`Mach ~0.77–1.01`), native 6-DOF JSBSim trajectories agree with the ISA standard-atmosphere RK4 reference to **≤ 0.14% in time of flight**, **≤ 0.32% in horizontal range**, and **≤ 0.92% in impact speed**.

## Public Literature Provenance & Honest Calibration Boundary

- **Publicly documented aerodynamic references**:
  - U.S. Army Ballistic Research Laboratory / DTIC **`AD486328`** & **`ADA329921`** (Mk 82 low-drag general-purpose store aerodynamic drag/stability wind-tunnel and spark-range studies) establish the conical-fin Mk 82 low-drag subsonic $C_{D0}$ class (`~0.14–0.17` referenced to cross-sectional area $\pi d^2 / 4 \approx 0.0585\text{ m}^2$, i.e. $C_{D0} S \approx 0.0082\text{–}0.010\text{ m}^2$, matching the Hangar-authored `0.00953 m²`) and transonic drag rise near Mach 0.95–1.05.
  - **USAF T.O. 1-1M-34 / Joint Munitions Effectiveness Manuals (JMEM)** define operational ballistic range-table formats (level, dive, toss, loft, wind-effect factors, fuze arming times).
- **Honest calibration status (`uncalibrated` vs. official bomb tables)**:
  - Raw restricted USAF T.O. 1-1M-34 / USN NAVAIR 00-130-series tactical bomb-table pages and fuze-specific (MAU-93 / FMU-139 / BSU-49 high-drag) release-disturbance tables are not publicly distributable and remain external.
  - Therefore, this audit establishes **multi-profile 6-DOF numerical accuracy and physical wind/dive consistency** (`< 0.32%` range error vs. ISA RK4) without fabricating or claiming OEM bomb-table calibration.
