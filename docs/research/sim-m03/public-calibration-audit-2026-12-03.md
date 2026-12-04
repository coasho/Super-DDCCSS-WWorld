# B-36 / SIM-M03 Public Primary-Source Calibration Audit (2026-12-03)

Date: 2026-12-03. Scope: all **24 maintained AAM store cards** (`assets/stores/*.json`) following the 2026-12-03 engineering fidelity updates (`d5ddf9ca`: R-27 family `turning_cpa.v1` proximity fuze, imaging-IR flare classification, ARH Doppler/range-gate chaff CCM, non-imaging IR rise-rate surge CCM, and 3-D decoy gust/turbulence coupling).

## Executive Summary

- **Engineering completion (24/24 AAMs)**: All **24/24** `aam_full_chain.*` native end-to-end engagement tests **PASS** (including `r-27er`, `r-27et`, `r-27r`, and `r-27t`), alongside `launch_zone`, `representative_weapon_models` (including `[b36-ccm]`), `weapon_sensor_engineering`, and all 19 `weapon_quality_*` repository checks.
- **Honest equipment calibration count**: **0 calibrated / 24 uncalibrated**. Engineering fidelity upgrades and passing full-chain regressions do **not** constitute OEM hardware calibration. Per [calibration-ledger.md](calibration-ledger.md), calibration admission requires a same-model independent held-out hardware dataset, measured before-to-after error reduction, and nonzero uncertainty.
- **Public primary-source audit findings** (see [missile-public-source-search.md](../../sdk/missile-public-source-search.md) and [aim7m-drev-validation.md](../../sdk/aim7m-drev-validation.md)):
  - **AIM-7M (`aim-7m`)**: Public unclassified wind-tunnel dataset **`DREV-TM-1999-050`** (1:7 scale, Mach 1.5–4.0, alpha -10° to +10°, roll 0°/45°, wing deflections 0°/10°/20°) remains the sole public exact-model aerodynamic force/moment table across the 24 AAMs; drag balance failed during wing-deflection runs and sting interference is 10–15%. Baseline VLM error (`CNalpha` NRMSE 38.03%, `CMalpha` 29.78%, `XCP` 22.81% at 0° roll/wing) is recorded honestly without overfitting.
  - **AIM-9M / AIM-9X (`aim-9m`, `aim-9x`)**: NAVAIR/USAF fact sheets and NTSP documents confirm bulk mass/dimensions and Hercules Mk 36 solid-rocket motor family (`~5 s` reduced-smoke burn class; secondary Mk 36 Mod 5 references note ~`2,740 lbf`, `4.7 s`, `14,250 lbf·s` total impulse), while exact focal-plane/reticle noise, servo transfer functions, and WDU-17/B fragment velocity distributions remain restricted.
  - **AIM-120C-7 / D (`aim-120c`, `aim-120d`)**: USAF/USN fact sheets, DTIC `ADA355385`, and USMC Yellow Book (`VA49` WDU-41/B NEWQD `15.80 lb = 7.17 kg`) bound bulk mass and hazard classification, while actual seeker RF/ECCM parameters, motor thrust-time traces, and FZU-49 fuze timing are classified.
  - **R-27ER / ET / R / T (`r-27er`, `r-27et`, `r-27r`, `r-27t`)**: Upgraded in `d5ddf9ca` from swept-path V0 to `native.fuze.turning_cpa.v1` with continuous-rod warhead initiation geometry, closing the final 2 failing `aam_full_chain` tests. All four remain `status: "uncalibrated"` because no public primary hardware test traces exist.
  - **Other 16 AAMs (`asraam`, `iris-t`, `magic-2`, `meteor`, `mica-em`, `mica-ir`, `pl-10`, `pl-12`, `pl-15`, `pl-8`, `r-37m`, `r-60m`, `r-73`, `r-77m`, `super-530d`, plus `aim-120d`)**: Open manufacturer brochures (MBDA, Saab, Rosoboronexport) and government fact sheets bound bulk dimensions/mass only; exact propulsion thrust-time curves, seeker optical/RF noise, actuator transfer functions, and warhead fragment spectra remain classified or unavailable in public sources.

## Live 24-AAM Card Hash & Calibration Status Sync (2026-12-03)

| Model | Designation | Fuze Mechanism | 2026-11-03 Ledger SHA-256 (12) | Live 2026-12-03 SHA-256 (12) | Delta Note | Calibration Status |
| --- | --- | --- | --- | --- | --- | --- |
| `aim-120c` | AIM-120C-7 AMRAAM | `native.fuze.turning_cpa.v1` | `6aa631953aa6` | `c065ff0f640f` | post-2026-11-03 card updates | `uncalibrated` |
| `aim-120d` | AIM-120D AMRAAM | `native.fuze.turning_cpa.v1` | `f30853668be6` | `3f3a7f541553` | post-2026-11-03 card updates | `uncalibrated` |
| `aim-7m` | AIM-7M Sparrow | `native.fuze.swept_path.v1` | `e519f6910746` | `29a03f854ae3` | post-2026-11-03 card updates | `uncalibrated` |
| `aim-9m` | AIM-9M Sidewinder | `native.fuze.swept_path.v1` | `7ac716b181d1` | `71a111c05853` | post-2026-11-03 card updates | `uncalibrated` |
| `aim-9x` | AIM-9X Block I Sidewinder | `native.fuze.swept_path.v1` | `fa4b32d3a6d5` | `c7644d021202` | post-2026-11-03 card updates | `uncalibrated` |
| `asraam` | AIM-132 ASRAAM | `native.fuze.swept_path.v1` | `b0a6ec612eba` | `2a523add43e8` | post-2026-11-03 card updates | `uncalibrated` |
| `iris-t` | IRIS-T | `native.fuze.swept_path.v1` | `52d72334ba01` | `60e1cad3480c` | post-2026-11-03 card updates | `uncalibrated` |
| `magic-2` | R.550 Magic 2 | `native.fuze.swept_path.v1` | `130d994604d4` | `a6e42f5c1f61` | post-2026-11-03 card updates | `uncalibrated` |
| `meteor` | Meteor | `native.fuze.swept_path.v1` | `907518e56ecf` | `00cb81471a8e` | post-2026-11-03 card updates | `uncalibrated` |
| `mica-em` | MICA EM | `native.fuze.swept_path.v1` | `1a45742f8ee4` | `4035da3f222f` | post-2026-11-03 card updates | `uncalibrated` |
| `mica-ir` | MICA IR | `native.fuze.swept_path.v1` | `63977039f783` | `a06c95f8c985` | post-2026-11-03 card updates | `uncalibrated` |
| `pl-10` | PL-10 | `native.fuze.swept_path.v1` | `e75c6c13f4d6` | `6237bb084862` | post-2026-11-03 card updates | `uncalibrated` |
| `pl-12` | PL-12 | `native.fuze.swept_path.v1` | `3512f1b1d67d` | `45c408632ba8` | post-2026-11-03 card updates | `uncalibrated` |
| `pl-15` | PL-15 | `native.fuze.swept_path.v1` | `83c4977d617b` | `a1e827ef2819` | post-2026-11-03 card updates | `uncalibrated` |
| `pl-8` | PL-8 | `native.fuze.turning_cpa.v1` | `64472aa18f28` | `20f42741ab72` | post-2026-11-03 card updates | `uncalibrated` |
| `r-27er` | R-27ER | `native.fuze.turning_cpa.v1` | `da22c5e7c583` | `26a6fcf55138` | R-27 turning-CPA fuze (`d5ddf9ca`) | `uncalibrated` |
| `r-27et` | R-27ET | `native.fuze.turning_cpa.v1` | `fb3cb3786a4e` | `70af7d9b397c` | R-27 turning-CPA fuze (`d5ddf9ca`) | `uncalibrated` |
| `r-27r` | R-27R | `native.fuze.turning_cpa.v1` | `a8e17178310d` | `7d052fcb9bdb` | R-27 turning-CPA fuze (`d5ddf9ca`) | `uncalibrated` |
| `r-27t` | R-27T | `native.fuze.turning_cpa.v1` | `42342516e7b1` | `408e158c5eda` | R-27 turning-CPA fuze (`d5ddf9ca`) | `uncalibrated` |
| `r-37m` | R-37M | `native.fuze.swept_path.v1` | `8b90aa63c66e` | `746373b96169` | post-2026-11-03 card updates | `uncalibrated` |
| `r-60m` | R-60M | `native.fuze.swept_path.v1` | `7f1759838df2` | `c99dddb0dff0` | post-2026-11-03 card updates | `uncalibrated` |
| `r-73` | R-73 | `native.fuze.swept_path.v1` | `1854d9219de1` | `a53689cd7e99` | post-2026-11-03 card updates | `uncalibrated` |
| `r-77m` | R-77M | `native.fuze.swept_path.v1` | `cfa514cc0cdf` | `4f171f4d5788` | post-2026-11-03 card updates | `uncalibrated` |
| `super-530d` | Super 530D | `native.fuze.swept_path.v1` | `178515594f7c` | `6a799d3b47d0` | post-2026-11-03 card updates | `uncalibrated` |

All 24 cards remain honestly `status: "uncalibrated"` with `equipment_specific_heldout_receipt: null` until external OEM/range held-out datasets are supplied.
