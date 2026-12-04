# SIM-M05 Public Provenance & Classification Boundary Audit (EA / ESM / DIRCM)

Date: 2026-12-03. Scope: open-source public bounds for maintained `Family::ElectronicAttack`, `Family::Esm`, and optical `DIRCM` payload cards under `assets/payloads/*.json` and `src/simulation/mission_systems/ea/Jammer.cpp`.

## Honest Calibration Boundary

All RF electronic-attack transmitter parameters (`power_w`, `peak_gain_dbi`, `sidelobe_dbi`, `band_min_hz`, `band_max_hz`, `spot_bandwidth_hz`) and ESM/RWR sensitivity and bearing-accuracy floors remain explicitly labelled `basis: assumed` engineering class defaults wherever primary manufacturer/government flight-test curves are unavailable or classified. This audit documents what open-source government and defense-handbook sources do establish, and where classification/ITAR boundaries prohibit claiming OEM calibration.

## Public Primary-Source Bounds

| Subsystem / Card | Publicly Documented Physical Anchors | Classified / ITAR Boundary (Kept `basis: assumed`) |
| --- | --- | --- |
| `an-alq-99` (EA-18G Tactical Jamming System pods) | U.S. Navy / GAO / open avionics literature document pod-mounted ram-air turbine (RAT) electrical generation (~`27 kVA` total pod prime power; open engineering analyses bound dual-band transmitter output power in the `6.8–10.8 kW` prime/RF class across low/mid/high band pod variants). Physical pod dimensions and weight (`~430–475 kg`) are published in USN fact sheets. | Actual per-band effective radiated power (ERP) vs. frequency, antenna beamwidth/sidelobe patterns, exciter modulation libraries, receiver look-through timing, and Next Generation Jammer (NGJ) AESA gain tables remain classified. |
| `an-alr-56m` (F-16C / C-130J RWR) | BAE Systems / USAF public brochures identify `AN/ALR-56M` as an amplitude-comparison superheterodyne/crystal-video RWR operating across standard tactical threat bands (`2–18 GHz` nominal open-literature class) with 4-quadrant spiral/cavity-backed antenna direction finding (~`10°` RMS class amplitude-comparison DF accuracy in textbook analyses such as Adamy / Pace). | Exact receiver tangential sensitivity (dBm), instantaneous dynamic range, pulse-density handling limits, emitter library thresholds, and installed aircraft-masking calibration tables are ITAR/classified. |
| `an-alq-218` / `rivet-joint` / `an-alr-94` / `an-asq-239` (Interferometric EW / SIGINT) | Open radar/EW textbooks (Adamy, Wiley, O'Donoughue 2019 *Emitter Detection and Geolocation for Electronic Warfare*) establish that phase-interferometric arrays achieve `0.5°–1.0°` RMS single-look bearing accuracy at high SNR and enable moving-platform 3-D bearing-only geolocation bounded by the Cramér-Rao Lower Bound (CRLB / Fisher Information Matrix). | Exact baseline lengths, receiver phase-matching budgets, calibration tables, and COMINT demodulator sensitivity are classified. |
| `an-aaq-24` (LAIRCM / Nemesis DIRCM) | Northrop Grumman / USAF public releases confirm multi-band closed-loop IR jam-head turret(s) paired with missile warning sensors (`AAR-54`) defeating MANPADS / legacy IR seekers via modulated IR laser energy; multi-turret installations carry 1–3+ jam heads depending on host platform. | Laser output power, jam-code waveform sequences, break-lock dwell times, and atmospheric/seeker-specific defeat probabilities are classified. |
| `compass-call` (`ec130h`) | USAF fact sheets identify EC-130H Compass Call as a tactical communications jamming and offensive counter-information platform targeting command-and-control RF nets. | Exact VHF/UHF/SHF transmitter ERP, antenna array patterns, and tactical link-jamming margins (`10 dB` assumed in `Dms`) are classified. |

## Verification Status

- Physical mathematical parity against textbook literature (Skolnik/Adamy self-screening burn-through $R^{-2}$ vs. $R^{-4}$ scaling, O'Donoughue `ewgeo.triang` Stansfield + Gauss-Newton ML + CRLB $\text{CEP}_{50}$ proportionality, out-of-band zero-degradation immunity, and DRFM deception ABI 1.78 contracts) is verified by `esm_ea_comint` (8 test cases) and `fsim_tests "[esm]"`.
- No payload card's `basis: assumed` tag is promoted to `published` or `calibrated` by this provenance audit.
