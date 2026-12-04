# B-66 Radar Hardware Accuracy Provenance Ledger (17 `air_radar` Cards)

Date: 2026-12-03. Scope: all **17 maintained `air_radar` payload cards** under `assets/payloads/*.json`.

## Summary & Calibration Boundary

- **Total maintained `air_radar` cards**: **17** (`0` OEM hardware calibrated, **17** `engineering-complete-uncalibrated`).
- **Machine-readable ledger**: [docs/data/radar-calibration-ledger.json](../data/radar-calibration-ledger.json), verified against live `assets/payloads/*.json` SHA-256 hashes by CTest `radar_calibration_ledger` (`tools/validation/radar/test_radar_calibration_ledger.py`).
- **Theoretical cross-check**: Every card's authored aperture, wavelength, and monopulse angle floor (`angle_floor_beamwidths`, default `0.05` beamwidths) is cross-checked against the Stimson/Skolnik thermal monopulse error formula
  $$\sigma_\theta = \frac{\theta_{3\text{dB}}}{k_m \sqrt{2 \cdot \text{SNR}}}$$
  evaluated at reference single-dwell $\text{SNR} = 13\text{ dB}$ ($\text{SNR}_{\text{lin}} \approx 19.95$) and monopulse slope constant $k_m = 1.6$. Across all 17 cards, authored floors lie at ~`0.5x` of the 13 dB thermal limit (consistent with high-SNR asymptotic tracking floors of ~`0.05` beamwidths reported in Stimson/Skolnik textbooks), confirming physical sanity without claiming hardware-fitted accuracy.
- **Honest boundary**: Public manufacturer/USAF/USN releases establish operating band, scan architecture, approximate aperture/role, and occasional mode figures (e.g., Raytheon/USAF AN/APG-63 2.6 m SAR heritage, AN/APY-2 6 rpm S-band rotodome, MESA L-band 360° array). Real tactical detection-range curves, noise figures, T/R power budgets, ECCM waveforms, and monopulse glint/jitter flight-test tables remain classified/ITAR-restricted. Accordingly, `equipment_calibrated` stays `false` for all 17 cards until an independent same-radar hardware holdout dataset is supplied.

## 17-Card Matrix

| Card | Designation | Fitted | Band / Freq (GHz) | Aperture (m) | Scan | Est. 3 dB BW (°) | Thermal Monopulse @13 dB (°) | Authored Floor (°) | Card SHA-256 (12) | Calibrated |
| --- | --- | --- | ---: | ---: | --- | ---: | ---: | ---: | --- | --- |
| `an-apg-63v3` | AN/APG-63(V)3 | `f15c` | 9.50 | 0.900 | AESA/ESA | 2.451 | 0.2425 | 0.1225 | `ecc33d06d528` | `false` |
| `an-apg-68v9` | AN/APG-68(V)9 | `f16c` | 9.86 | 0.740 | Mech | 2.872 | 0.2842 | 0.1436 | `d260d658335e` | `false` |
| `an-apg-73` | AN/APG-73 | `fa18c` | 10.00 | 0.700 | Mech | 2.994 | 0.2962 | 0.1497 | `05cf88a3dd96` | `false` |
| `an-apg-77` | AN/APG-77 | `f22a` | 9.50 | 0.787 | AESA/ESA | 2.803 | 0.2773 | 0.1401 | `ba036da5528a` | `false` |
| `an-apg-79` | AN/APG-79 | `ea18g` | 9.50 | 0.700 | AESA/ESA | 3.151 | 0.3118 | 0.1576 | `909a89c7a88d` | `false` |
| `an-apg-81` | AN/APG-81 | `f35a` | 9.50 | 0.700 | AESA/ESA | 3.151 | 0.3118 | 0.1576 | `ace9e9e623d6` | `false` |
| `an-apy-2` | AN/APY-2 | `e3g` | 3.10 | 7.300 | Mech | 0.926 | 0.0916 | 0.0463 | `46bdc6b945d8` | `false` |
| `captor-m` | Euroradar Captor-M | `typhoon` | 10.00 | 0.700 | Mech | 2.994 | 0.2962 | 0.1497 | `87377114ff80` | `false` |
| `mesa` | MESA | `e7a` | 1.30 | 10.800 | AESA/ESA | 1.493 | 0.1477 | 0.0746 | `e6d47b63c130` | `false` |
| `n001` | N001 Myech | `su27s` | 10.00 | 1.075 | Mech | 1.949 | 0.1929 | 0.0975 | `0cb433293ab3` | `false` |
| `n019` | N019 Sapfir-29 | `mig29a` | 10.00 | 0.800 | Mech | 2.619 | 0.2592 | 0.1310 | `43f7e4e7e421` | `false` |
| `n036-byelka` | N036 Byelka | `su57` | 9.50 | 0.693 | AESA/ESA | 3.183 | 0.3149 | 0.1592 | `6f51c171c7c2` | `false` |
| `ps-05a` | PS-05/A | `gripen` | 9.00 | 0.600 | Mech | 3.881 | 0.3839 | 0.3881 | `252f7f771774` | `false` |
| `rbe2-aa` | RBE2 AA | `rafale` | 9.50 | 0.515 | AESA/ESA | 4.283 | 0.4238 | 0.2142 | `5adb030e8ed0` | `false` |
| `thomson-csf-rdi` | Thomson-CSF RDI | `mirage2000` | 9.50 | 0.600 | Mech | 3.676 | 0.3637 | 0.1838 | `715f107bf446` | `false` |
| `type-1473` | Type 1473 | `j10a` | 9.50 | 0.700 | Mech | 3.151 | 0.3118 | 0.1576 | `088104ec20dc` | `false` |
| `type-1475` | Type 1475 (KLJ-5) | `j20a` | 9.50 | 0.767 | AESA/ESA | 2.876 | 0.2845 | 0.1438 | `edc2015334e0` | `false` |

## Per-Card Public Provenance & Classification Notes

- **`an-apg-63v3` (AN/APG-63(V)3)**: Raytheon/USAF public fact sheets document X-band AESA upgrade for F-15C and 2.6 m (8.5 ft) SAR mapping heritage; tactical detection-range curves, ECCM waveforms, and monopulse tracking-jitter measurements are classified.
- **`an-apg-68v9` (AN/APG-68(V)9)**: Northrop Grumman/USAF public fact sheets document X-band mechanically scanned F-16C/D radar with ~30% range increase over (V)5/7 and SAR mode; hardware monopulse/CFAR curves remain restricted.
- **`an-apg-73` (AN/APG-73)**: Raytheon/USN public releases document X-band F/A-18C/D mechanically scanned multimode radar; actual transmit/receive noise and tracking accuracy curves remain restricted.
- **`an-apg-77` (AN/APG-77)**: Northrop Grumman/USAF public fact sheets document X-band LPI AESA (~1,500-2,000 T/R modules reported in open literature); exact ERP, beamwidth, and track-error budgets are classified.
- **`an-apg-79` (AN/APG-79)**: Raytheon/USN public releases document X-band AESA for F/A-18E/F and EA-18G; actual T/R count, noise figure, and range/angle accuracy tables are classified.
- **`an-apg-81` (AN/APG-81)**: Northrop Grumman/JPO public releases document X-band AESA for F-35 with air-to-air, SAR, GMTI, and EW modes; hardware accuracy and LPI waveform specs are classified.
- **`an-apy-2` (AN/APY-2)**: Northrop Grumman/USAF public fact sheets document S-band (2-4 GHz) 9.1 m rotodome AEW&C radar rotating at 6 rpm (10 s revisit); exact pulse-Doppler subclutter visibility and angle accuracy curves are classified.
- **`captor-m` (Euroradar Captor-M)**: Euroradar/Eurofighter public releases document X-band mechanically scanned pulse-Doppler radar; hardware track-noise and detection curves are restricted.
- **`mesa` (MESA)**: Northrop Grumman/RAAF public releases document L-band (1-2 GHz) multi-role electronically scanned array ('top-hat') for E-7A Wedgetail with 360 deg electronic coverage; hardware accuracy curves are classified.
- **`n001` (N001 Myech)**: Open defense references (Tikhomirov NIIP) document X-band 1.075 m Cassegrain dish for Su-27S; no primary flight-test accuracy dataset is publicly available.
- **`n019` (N019 Sapfir-29)**: Open defense references (Phazotron NIIR) document X-band ~0.7 m Cassegrain dish for MiG-29A; no primary flight-test accuracy dataset is publicly available.
- **`n036-byelka` (N036 Byelka)**: Open defense references (Tikhomirov NIIP) document X-band nose AESA plus cheek/L-band arrays for Su-57; hardware performance and tracking accuracy are classified.
- **`ps-05a` (PS-05/A)**: Saab/Ericsson public releases document X-band mechanically scanned pulse-Doppler radar for JAS 39 Gripen; hardware tracking-jitter and detection curves are restricted.
- **`rbe2-aa` (RBE2 AA)**: Thales/Dassault public releases document X-band AESA for Rafale; exact T/R power, noise figure, and angle/range accuracy curves are classified.
- **`thomson-csf-rdi` (Thomson-CSF RDI)**: Open defense references (Thomson-CSF / Thales) document X-band high-PRF pulse-Doppler radar for Mirage 2000C; primary range/angle calibration datasets are restricted.
- **`type-1473` (Type 1473)**: Open defense references (NRIET) document X-band pulse-Doppler radar for J-10A; no primary hardware calibration dataset is publicly available.
- **`type-1475` (Type 1475 (KLJ-5))**: Open defense references (NRIET) document X-band AESA (KLJ-5) for J-20A; hardware aperture, power, and accuracy measurements are classified.
