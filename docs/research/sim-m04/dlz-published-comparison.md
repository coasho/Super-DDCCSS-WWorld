# SIM-M04 (MS-8) Flyout-Derived DLZ vs. Published Range Comparison

- **Basis**: `simulated` (native 6-DOF JSBSim flyouts, `dt = 1/120 s` with authored integration-v1 substeps, `frameSkip = 4`, `equipment_calibrated = false`)
- **Reference high-altitude head-on condition**: `12 km MSL`, launch `M 1.2`, co-altitude target `M 0.9`, `0 deg` head-on aspect
- **Mid-altitude condition**: `6 km MSL`, launch `M 0.9`, co-altitude target `M 0.9`
- **Sea-level condition**: `1 km MSL`, launch `M 0.9`, co-altitude target `M 0.9`, `0 deg` head-on
- **No-escape maneuver**: immediate sustained `7 g` level break turn to `180 deg` tail-away escape
- **Closed-loop & seeker envelope**: closed-loop 6-DOF PN + 7 g evasion efficiency calibration (`eta_max`, `eta_ne`), terminal speed floor `max(210 m/s, M 0.72)` (`max(230 m/s, M 0.80, v_T + 60 m/s)` for `R_ne`), and physical radiometric LOBL seeker acquisition cap for non-midcourse missiles
- **Uncertainty propagation**: RMS half-spread across perturbed native 6-DOF flyouts (`+/-10%` thrust, `-/+15%` drag, `+/-5%` battery life)
- **Honesty notice**: All aerodynamics follow universal first-principles Fleeman/DATCOM/Hoerner/Ackeret equations from authored geometry and all seeker ranges follow physical RF/thermal receiver equations without per-missile range fitting.

| Card | Designation | Seeker | Published (km) | High-Alt R_max (km) | High-Alt R_ne (km) | Mid-Alt R_max (km) | Mid-Alt R_ne (km) | Low-Alt R_max (km) | Tail R_max (km) | Ratio | Residual (%) | Unc R_max (1σ) |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `aim-120c` | AIM-120C-7 AMRAAM | `active_radar` | 90.0 ± 15.0 | 115.8 | 48.8 | 51.8 | 21.2 | 34.8 | 18.6 | 1.29 | +28.6% | 24.2% |
| `aim-120d` | AIM-120D AMRAAM | `active_radar` | 145.0 ± 15.0 | 163.3 | 75.5 | 103.8 | 27.6 | 43.6 | 26.3 | 1.13 | +12.7% | 26.6% |
| `aim-7m` | AIM-7M Sparrow | `semi_active_radar` | 70.0 ± 15.0 | 56.4 | 46.9 | 55.3 | 20.9 | 35.5 | 17.0 | 0.81 | -19.4% | 22.5% |
| `aim-9m` | AIM-9M Sidewinder | `infrared` | 35.0 ± 10.0 | 12.5 | 12.5 | 16.8 | 9.0 | 11.1 | 4.9 | 0.36 | -64.3% | 21.7% |
| `aim-9x` | AIM-9X Block I Sidewinder | `imaging_infrared` | 35.0 ± 10.0 | 23.5 | 17.7 | 25.1 | 7.5 | 14.7 | 5.4 | 0.67 | -33.0% | 21.7% |
| `asraam` | AIM-132 ASRAAM | `imaging_infrared` | 25.0 ± 5.0 | 49.6 | 18.6 | 31.7 | 7.4 | 20.8 | 7.2 | 1.99 | +98.6% | 22.1% |
| `iris-t` | IRIS-T | `imaging_infrared` | 25.0 ± 5.0 | 50.1 | 21.8 | 38.9 | 8.1 | 26.3 | 9.1 | 2.00 | +100.3% | 21.2% |
| `magic-2` | R.550 Magic 2 | `infrared` | 20.0 ± 5.0 | 12.7 | 10.9 | 17.1 | 5.6 | 11.2 | 3.0 | 0.63 | -36.8% | 23.0% |
| `meteor` | Meteor | `active_radar` | 200.0 ± 50.0 | 305.4 | 188.3 | 227.6 | 136.3 | 61.8 | 132.9 | 1.53 | +52.7% | 26.2% |
| `mica-em` | MICA EM | `active_radar` | 80.0 ± 15.0 | 96.9 | 40.1 | 46.9 | 19.0 | 31.5 | 16.0 | 1.21 | +21.1% | 23.6% |
| `mica-ir` | MICA IR | `imaging_infrared` | 60.0 ± 15.0 | 66.8 | 28.4 | 35.5 | 13.7 | 24.1 | 11.0 | 1.11 | +11.3% | 23.4% |
| `pl-10` | PL-10 | `imaging_infrared` | 20.0 ± 5.0 | 46.1 | 18.6 | 30.4 | 7.7 | 19.6 | 6.6 | 2.30 | +130.3% | 22.2% |
| `pl-12` | PL-12 | `active_radar` | 85.0 ± 15.0 | 119.0 | 47.2 | 51.2 | 20.3 | 33.2 | 18.2 | 1.40 | +40.1% | 24.7% |
| `pl-15` | PL-15 | `active_radar` | 175.0 ± 25.0 | 243.8 | 141.7 | 134.8 | 36.5 | 52.9 | 40.6 | 1.39 | +39.3% | 25.8% |
| `pl-8` | PL-8 | `infrared` | 20.0 ± 5.0 | 13.1 | 13.1 | 17.5 | 11.3 | 11.4 | 6.6 | 0.66 | -34.4% | 21.4% |
| `r-27er` | R-27ER | `semi_active_radar` | 130.0 ± 20.0 | 166.8 | 57.3 | 65.2 | 25.2 | 39.4 | 24.4 | 1.28 | +28.3% | 24.6% |
| `r-27et` | R-27ET | `infrared` | 120.0 ± 20.0 | 16.9 | 16.9 | 21.1 | 18.2 | 12.7 | 12.8 | 0.14 | -85.9% | 22.4% |
| `r-27r` | R-27R | `semi_active_radar` | 73.0 ± 10.0 | 114.7 | 48.9 | 53.8 | 21.9 | 34.2 | 19.9 | 1.57 | +57.1% | 23.6% |
| `r-27t` | R-27T | `infrared` | 40.0 ± 10.0 | 16.2 | 16.2 | 20.3 | 16.1 | 12.5 | 10.8 | 0.40 | -59.6% | 21.8% |
| `r-37m` | R-37M | `active_radar` | 350.0 ± 50.0 | 489.8 | 312.7 | 298.8 | 77.3 | 136.7 | 146.4 | 1.40 | +39.9% | 31.9% |
| `r-60m` | R-60M | `infrared` | 8.0 ± 2.0 | 10.0 | 9.3 | 14.0 | 5.1 | 9.7 | 4.3 | 1.24 | +24.4% | 20.0% |
| `r-73` | R-73 | `infrared` | 30.0 ± 5.0 | 13.4 | 12.8 | 17.8 | 7.8 | 11.5 | 4.6 | 0.45 | -55.4% | 23.0% |
| `r-77m` | R-77M | `active_radar` | 190.0 ± 30.0 | 170.0 | 71.4 | 111.7 | 29.9 | 51.4 | 29.7 | 0.90 | -10.5% | 29.9% |
| `super-530d` | Super 530D | `semi_active_radar` | 40.0 ± 8.0 | 51.7 | 45.9 | 50.9 | 22.0 | 35.3 | 18.9 | 1.29 | +29.3% | 21.8% |

## Provenance Checksums

| Card | Model | Table SHA-256 (prefix) | XML SHA-256 (prefix) | Card SHA-256 (prefix) | Gen Time (s) |
|---|---|---|---|---|---:|
| `aim-120c` | `aim120c` | `46f88ce31f2d9f4d` | `352295868f224cd2` | `dafdcfd251e60172` | 74.4 |
| `aim-120d` | `aim120d` | `120d1e71a74d2024` | `c576efd8a74280e2` | `dd1bca480833f900` | 102.7 |
| `aim-7m` | `aim7m` | `5fb3c80e043c4e52` | `4421f03ef061b9c7` | `2accf25c2ce95104` | 90.7 |
| `aim-9m` | `aim9m` | `b8d0cb0535ab9218` | `0df2a48ec51e52b7` | `378e527b8de05fe9` | 79.1 |
| `aim-9x` | `aim9x` | `f8e25cb87b28622e` | `d271e0f518dda4ad` | `1b629364554cd9df` | 60.2 |
| `asraam` | `asraam` | `c7cf98957e1b8da7` | `cac39f279224ee75` | `f0c97d16eeebaedb` | 46.0 |
| `iris-t` | `irist` | `0f0d5653c84cfde3` | `157da2384cd8b0dc` | `3eb4fba6437927cc` | 63.6 |
| `magic-2` | `magic2` | `82e15ad32de0a563` | `6a5b8c240ab816b5` | `3715a5f8005856e3` | 49.4 |
| `meteor` | `meteor` | `3be994b605e3c2a2` | `97ce6d390ef4d68b` | `97d8744fcfe3aea0` | 183.7 |
| `mica-em` | `micaem` | `3920f4ef48e62bdd` | `3c036dd975ae456d` | `9fd75ac238270ec5` | 82.3 |
| `mica-ir` | `micair` | `76d96263f58142b0` | `80e96e89d7d7990d` | `670c80bcdf7a0a34` | 63.4 |
| `pl-10` | `pl10` | `50c9e46af12e0ccf` | `dbf8a504810801a8` | `92241a615f3961d4` | 46.2 |
| `pl-12` | `pl12` | `4d6988ee265c1b32` | `03c763918b0fad3b` | `4746ec502a3e6141` | 80.3 |
| `pl-15` | `pl15` | `25dbdf012643f1ea` | `25d0cabf67b7d946` | `adac9b02f35324d9` | 122.0 |
| `pl-8` | `pl8` | `7be155c73831d0c1` | `2927357020e16c2f` | `f722302f62618f17` | 76.0 |
| `r-27er` | `r27er` | `449f4533862dfa6d` | `6eae2367131036c4` | `8cc716f7c7366739` | 110.7 |
| `r-27et` | `r27et` | `4308e4c4c8f1824d` | `fa2f046e98951ce3` | `ade8d17ab353205d` | 75.6 |
| `r-27r` | `r27r` | `d2918fd3815cef74` | `cd479eaaf93076bc` | `736f83cec70fd4f7` | 83.8 |
| `r-27t` | `r27t` | `c00f51cfb9fe10d6` | `b4ad44d9c9914c69` | `c28bbcc4f6cf66c2` | 62.2 |
| `r-37m` | `r37m` | `2b367fa2e74e5af0` | `b18467c4846fc307` | `429bcb8a8c365d17` | 117.9 |
| `r-60m` | `r60m` | `4a92ba23042291c2` | `1c813f30f7114f23` | `859a04622ca6830f` | 29.6 |
| `r-73` | `r73` | `bc57bca3446d2f5b` | `d89af9f8f319fdb1` | `9c2b011754eeb413` | 57.4 |
| `r-77m` | `r77m` | `48690ce7dfa3e8e0` | `90c75cca1b867394` | `ca333016ec572e8b` | 126.6 |
| `super-530d` | `super530d` | `6bd0121fa8f364a0` | `427b86666404b7f3` | `c7c1a3be94cc57d8` | 40.9 |
