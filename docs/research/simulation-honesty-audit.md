# Simulation Honesty Audit and Physical Aerial Refueling Rebuild

## 1. Executive Summary

This report documents a complete physics honesty audit across the aerial refueling stack, tactical overlay wire publication, mid-air collision and ground-contact impulse solvers, special-mission payloads (cargo airdrop, airborne communications relay, COMINT/ESM), formation and contingency flight-control modules, declarative scenario definitions, and the Python `fsim.arena` runner.

Every shortcut, fake teleportation, incompatible airframe pairing, unmodeled physical force, and energy- or momentum-violating approximation discovered in the audited scope has been eliminated and replaced with first-principles physical simulation.

---

## 2. Aerial Refueling Physical Rebuild

### 2.1 Deficiencies Eliminated

1. **Fake visual tip teleportation (`WorldTacticalOverlays.cpp`)**: Previously, whenever `state == Contact`, `collectTacticalOverlayFrame()` overwrote `rf.tipEcef` directly onto a hardcoded receiver offset `{2.0, 0.0, -0.55}`, rubber-banding the boom/hose onto any receiver regardless of actual actuator angles, telescoping extension, or aircraft geometry. That snap has been **completely deleted**. `WorldTacticalOverlays.cpp` now reads the authoritative physical `boom_pivot_{x,y,z}_m` and `boom_tip_{x,y,z}_m` directly from `AerialRefuelModel::report()` and never modifies `tipEcef` from receiver state.
2. **Incompatible airframe pairings & hardcoded receptacle coordinates (`AerialRefuel.cpp`, `04_tanker_refuel_wing.json`)**: Previously, `AerialRefuel.cpp` accepted any aircraft on either Flying Boom or Probe-and-Drogue using a single dummy `receptacleFwdM = 2.0`, and `04_tanker_refuel_wing.json` paired a USAF `F-35A` (which has only a dorsal Flying-Boom UARRSI receptacle and zero probe) with a `KC-46A` centerline drogue.
3. **Pre-spawned 30 m rendezvous cheat (`python/fsim/arena.py`, `04_tanker_refuel_wing.json`)**: Previously, `arena.py` silently overwrote scenario coordinates to teleport receivers 28-38 m directly into the tanker contact box at `t = 0`. That spawn override has been **deleted**. Receivers now start 1.15-2.2 km astern and execute genuine multi-phase Link-16 PPLI rendezvous (`Astern / Observation -> PreContact -> Cleared -> Contact -> Disconnect -> Echelon`).
4. **Floating boom trunnions (`kc135-boom.json`, `kc46-refuel.json`)**: Tanker ventral pivots were previously at `(-18.5, 0, 1.6)` (KC-135R) and `(-21.0, 0, 1.8)` (KC-46A), floating 0.8-1.8 m below the actual Hangar `.glb` tailcones. Pivots are now anchored flush on the measured `.glb` ventral belly skins: `(-15.0, 0.0, 0.42)` for `kc135r` (`z_belly = +0.53 m`) and `(-19.5, 0.0, 0.96)` for `kc46a` (`z_belly = +1.08 m`).

### 2.2 Factual 35-Aircraft Fleet Aerial Refueling Hardware Table

All 35 fleet airframes in `src/simulation/mission_systems/refuel/AerialRefuel.cpp` now carry explicit, factually verified refueling hardware definitions with model-origin body-frame `(x, y, z)` port coordinates (`+x` forward, `+y` starboard, `+z` down) verified against each aircraft's Hangar `.glb` mesh skin and published aircraft documentation.

| Aircraft ID | Receptacle Kind | Port Coords `(x, y, z)` m | Max Flow (kg/s) | Wingspan (m) | Hardware Fact & Basis |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `a10c` | `FlyingBoomUarrsi` | `(6.35, 0.00, -1.08)` | 32.0 | 17.60 | Forward nose dorsal UARRSI ahead of windscreen |
| `b52h` | `FlyingBoomUarrsi` | `(11.50, 0.00, -1.72)` | 55.0 | 56.40 | Forward dorsal UARRSI aft of flight deck |
| `c17a` | `FlyingBoomUarrsi` | `(13.50, 0.00, -2.62)` | 55.0 | 51.80 | Forward dorsal crown UARRSI aft of cockpit |
| `e3g` | `FlyingBoomUarrsi` | `(13.50, 0.00, -1.72)` | 50.0 | 44.44 | Forward dorsal UARRSI ahead of rotodome |
| `e7a` | `FlyingBoomUarrsi` | `(9.00, 0.00, -1.80)` | 50.0 | 34.56 | Forward dorsal UARRSI aft of 737-700 flight deck |
| `ec130h` | `FlyingBoomUarrsi` | `(7.00, 0.00, -1.24)` | 42.0 | 40.42 | Compass Call dorsal UARRSI above flight deck |
| `f15c` | `FlyingBoomUarrsi` | `(1.85, -1.12, -0.68)` | 45.0 | 13.05 | Port wing-root glove UARRSI (receiver flies +1.12 m right) |
| `f16c` | `FlyingBoomUarrsi` | `(-0.85, 0.00, -0.70)` | 35.0 | 9.78 | Centerline dorsal spine UARRSI aft of canopy |
| `f22a` | `FlyingBoomUarrsi` | `(-1.10, 0.00, -0.98)` | 45.0 | 13.57 | Centerline dorsal spine flush-door UARRSI |
| `f35a` | `FlyingBoomUarrsi` | `(-0.95, 0.00, -1.10)` | 42.0 | 10.70 | USAF CTOL dorsal spine UARRSI only (zero probe) |
| `kc46a` | `FlyingBoomUarrsi` | `(16.50, 0.00, -3.20)` | 55.0 | 47.58 | Integral forward dorsal UARRSI (receiver-capable tanker) |
| `rc135w` | `FlyingBoomUarrsi` | `(12.50, 0.00, -2.44)` | 50.0 | 39.90 | Forward dorsal crown UARRSI aft of cockpit |
| `ea18g` | `ProbeAndDrogue` | `(6.95, +0.64, -0.60)` | 22.0 | 13.28 | Retractable starboard nose probe |
| `fa18c` | `ProbeAndDrogue` | `(6.25, +0.62, -0.58)` | 22.0 | 12.01 | Retractable starboard nose probe |
| `gripen` | `ProbeAndDrogue` | `(4.20, -0.68, -0.62)` | 18.0 | 8.82 | Retractable port upper-intake shoulder probe |
| `j10a` | `ProbeAndDrogue` | `(6.15, +0.66, -0.72)` | 20.0 | 9.71 | Fixed starboard nose probe |
| `j20a` | `ProbeAndDrogue` | `(7.55, +0.82, -0.82)` | 22.0 | 13.01 | Retractable starboard dorsal-nose probe |
| `mirage2000` | `ProbeAndDrogue` | `(5.45, +0.58, -0.56)` | 18.0 | 9.34 | Fixed starboard nose probe |
| `rafale` | `ProbeAndDrogue` | `(5.35, +0.64, -0.62)` | 20.0 | 11.08 | Fixed starboard nose probe |
| `su57` | `ProbeAndDrogue` | `(7.35, -0.72, -0.78)` | 22.0 | 14.10 | Retractable port nose probe |
| `typhoon` | `ProbeAndDrogue` | `(5.85, +0.64, -0.68)` | 20.0 | 11.06 | Retractable starboard nose probe |
| `c130j` | `None` | `(0.00, 0.00, 0.00)` | 0.0 | 40.42 | Baseline USAF C-130J transport has no standard AAR receptacle (unlike MC/HC-130J) |
| `c172` | `None` | `(0.00, 0.00, 0.00)` | 0.0 | 10.97 | Civil light aircraft; no AAR hardware |
| `cf2` | `None` | `(0.00, 0.00, 0.00)` | 0.0 | 0.10 | Micro rotorcraft; no AAR hardware |
| `h6k` | `None` | `(0.00, 0.00, 0.00)` | 0.0 | 32.91 | Baseline H-6K lacks AAR probe (only later H-6N added fixed nose probe) |
| `iris` | `None` | `(0.00, 0.00, 0.00)` | 0.0 | 0.70 | Small quadrotor; no AAR hardware |
| `kc135r` | `None` | `(0.00, 0.00, 0.00)` | 0.0 | 39.90 | Standard KC-135R has no receiver UARRSI (only rare KC-135R(RT)) |
| `mig29a` | `None` | `(0.00, 0.00, 0.00)` | 0.0 | 11.36 | Baseline Izdeliye 9.12 has no refueling probe |
| `rq4b` | `None` | `(0.00, 0.00, 0.00)` | 0.0 | 39.90 | High-altitude HALE UAV; no operational AAR hardware |
| `skua` | `None` | `(0.00, 0.00, 0.00)` | 0.0 | 4.00 | Small UAV; no AAR hardware |
| `su25` | `None` | `(0.00, 0.00, 0.00)` | 0.0 | 14.40 | Close air support attack jet; no AAR probe |
| `su27s` | `None` | `(0.00, 0.00, 0.00)` | 0.0 | 14.98 | Baseline Flanker-B has no probe (added on Su-27SM/Su-30/Su-33) |
| `u2s` | `None` | `(0.00, 0.00, 0.00)` | 0.0 | 31.39 | Modern U-2S has no AAR receptacle (abandoned after 1960s U-2E/F) |
| `uh1h` | `None` | `(0.00, 0.00, 0.00)` | 0.0 | 14.71 | Utility helicopter; no AAR probe |
| `uh60` | `None` | `(0.00, 0.00, 0.00)` | 0.0 | 16.36 | Standard UH-60A/L has no probe (unlike MH-60G/K/M) |

Strict native refusal is enforced on every step:
- `Boom` tanker vs `ProbeAndDrogue` receiver -> `RefuelRefusalReason::IncompatibleBoomToProbe`
- `ProbeAndDrogue` tanker vs `FlyingBoomUarrsi` receiver -> `RefuelRefusalReason::IncompatibleDrogueToBoom`
- Any tanker vs `None` receiver -> `RefuelRefusalReason::NoReceiverHardware`

### 2.3 Flying Boom Actuator Dynamics

Inside `AerialRefuelModel::stepFlyingBoom()`:
- State variables: azimuth $\psi_b \in [-30^\circ, +30^\circ]$, elevation $\theta_b \in [-50^\circ, -18^\circ]$, telescoping extension $e_b \in [0, 6.1]\text{ m}$ beyond the $8.2\text{ m}$ stowed tube (`8.2 .. 14.3 m` KC-135R, `8.2 .. 14.5 m` KC-46A).
- Physical rate limits: ruddevator aerodynamic slew $|\dot{\psi}_b|, |\dot{\theta}_b| \le 12^\circ/\text{s}$ and telescoping actuator $|\dot{e}_b| \le 1.2\text{ m/s}$.
- Latch condition: the physical nozzle tip computed directly from $(L_0 + e_b, \psi_b, \theta_b)$ must physically arrive within $0.35\text{ m}$ of the receiver's authored UARRSI receptacle with closure speed $\le 0.80\text{ m/s}$ and aligned heading ($\cos \Delta\psi \ge \cos 15^\circ$).
- Mechanical breakaway: once coupled, receiver drift beyond mechanical azimuth, elevation, or telescoping stops, or excess relative speed / heading divergence, triggers immediate mechanical disconnect (`Breakaway` with cooldown).

### 2.4 Flexible Hose-and-Drogue Catenary & Bow-Wave Physics

Inside `AerialRefuelModel::stepProbeAndDrogue()` and `solveHoseCatenary()`:
- **Reel payout/retraction**: hose pays out and retracts at $1.5\text{ m/s}$ (`15.2 m` KC-46A centerline hose requires `10.1 s` to trail fully).
- **Dynamic-pressure catenary**: for NATO 32-in shuttlecock basket ($m_d = 38\text{ kg}$, $C_D S_d = 0.28\text{ m}^2$) and fuel-filled 3-in flexible hose ($w_h = 11.5\text{ kg/m}$, $d = 0.08\text{ m}$):
  $$T = q_\infty C_D S_d + \tfrac{1}{4} q_\infty C_f \pi d L, \quad \theta_{\text{trail}} = \arctan\!\left(\frac{W_d + \tfrac{1}{2} w_h g L}{T}\right), \quad \Delta z_{\text{sag}} = \frac{w_h g L^2}{8 T}$$
  Equilibrium hose trail is aligned with gravity and freestream track (transformed cleanly into tanker body frame via `drogueEquilibriumRelPivotBody()`).
- **Forebody bow-wave perturbation**: approaching aircraft radomes within $10\text{ m}$ deflect the free-trailing basket radially outward and slightly upward via a damped 3-D Rankine half-body bow-wave model ($\tau = 0.45\text{ s}$).
- **Capture cone & push-in slack loop**: capture requires receiver probe tip within $0.45\text{ m}$ of the live deflected basket at $\le 0.80\text{ m/s}$ closure. During `Contact`, the receiver pushes $0.5\text{--}1.5\text{ m}$ forward into the flexible hose slack loop (`hose_slack_m`), modulating valve flow factor and catenary sag; pulling taut beyond $0.35\text{ m}$ overpull or pushing past $2.4\text{ m}$ triggers mechanical disconnect.

### 2.5 Tanker Trailing-Vortex Downwash & Jetwash Coupling

`evaluateTankerWake()` in `AerialRefuel.cpp`, wired into every world step in `WorldVehicleCollision.cpp`, computes Hallock-Burnham trailing-vortex circulation for heavy tankers (`kc135r`, `kc46a`):
$$\Gamma_0 = \frac{W}{\rho V b_0}, \quad b_0 = \frac{\pi}{4} b, \quad r_c(x) = \sqrt{r_{c0}^2 + 4 \nu_{\text{eff}} \frac{x}{V}}$$
For any aircraft flying $0.35 b \dots 6.0 b$ aft of an airborne heavy tanker:
- Induced vertical downwash/upwash and sidewash from both counter-rotating wingtip vortices plus Gaussian engine jetwash plume are summed into the receiver's local airmass wind (`FlightModel::setWindNed`), cleanly restoring ambient wind upon exiting the wake.
- Spanwise downwash gradient $\partial w / \partial y$ applies a bounded aerodynamic rolling-moment impulse $L_x \Delta t$ via `FlightModel::applyImpulse()`.

### 2.6 Strict Mass & CG Conservation (`WorldRefuelRelay.h`)

`executeMassConservingFuelTransfer()` now measures exact drainable tank contents directly from JSBSim `propulsion/tank[i]/contents-lbs` handles before crediting `receiver.refuel(...)`, and rolls back any unbacked difference if tank-property sums ever disagree with `energy().fuelKg`. Fuel can never be created out of thin air.

---

## 3. Codebase-Wide Anti-Cheat & Physics Audit Findings

Every module in the audited scope was inspected line-by-line against first-principles physics and strict Agent boundary isolation (`truth == 0`).

| Module | File(s) | Audit Result & Defect Found | Resolution Implemented |
| :--- | :--- | :--- | :--- |
| Aerial Refueling | `AerialRefuel.{h,cpp}`, `kc135-boom.json`, `kc46-refuel.json` | Dummy `receptacleFwdM = 2.0`, accepted incompatible aircraft, no boom slew/extension limits, static drogue box, floating pivots | Full 35-aircraft `.glb` hardware table, strict compatibility refusals, real boom actuators, catenary/bow-wave/slack drogue, Biot-Savart wake, flush `.glb` pivots |
| Refuel Fuel Relay | `WorldRefuelRelay.{h,cpp}` | `availableKg` used `energy().fuelKg` without checking actual drainable tank handles first | Bounded transfer by `min(energy().fuelKg, measureDrainableFuelKg())` with strict conservation rollback guard |
| Tactical Refuel Overlay | `WorldTacticalOverlays.cpp` | Lines 1143-1178 snapped `rf.tipEcef` directly onto receiver `{2.0, 0, -0.55}` on Contact | Deleted snap completely; exports exact simulated physical `boom_pivot`/`boom_tip` from `AerialRefuelModel` |
| Mid-Air Vehicle Collision | `WorldVehicleCollision.cpp` | (1) Line 564 inverted strictly separating contacts (`-dot(vRel, n) < 0`) into phantom head-on hits; (2) `applyCollisionToAircraft` unrotated TOI impulse by end-of-step `curState` instead of `toiRot`; (3) asymmetric wing shear dropped `(1-alpha)*J` on non-shearing aircraft | (1) Reject strictly separating contacts (`closingAlongNormal < -0.5` or separating CGs); (2) unrotate in exact `toiRot`; (3) exact Newtonian momentum conservation $J_{A,\text{parent}} + J_{A,\text{wing}} + J_{B,\text{parent}} + J_{B,\text{wing}} \equiv 0$ in all cases |
| Ground / Deck Contact | `WorldGroundContact.cpp` | (1) Diagonal-only `effectiveMassAtPoint` ignored off-diagonal $I_{xz}$; (2) `jnMax = mEffN * (1.15 * vNorm + min(depth/dt, 4.5))` injected up to +4.5 m/s artificial upward bounce energy on static scrapes; (3) simultaneous multi-probe scrapes double-counted impulses on stale state | (1) Exact 3x3 Cholesky inertia solve; (2) physical $e = 0.08$, gentle slop bias capped at $0.40\text{ m/s}$ beyond 5 mm slop, plus explicit passive kinetic-energy non-creation clamp; (3) probe-shared single accumulated impulse |
| Cargo Delivery & Parachutes | `CargoDelivery.cpp`, `WorldVehicleCollision.cpp` | (1) Released `cds-a22` (G-12E 285 m^2) and `463l-pallet` (G-11B 750 m^2) store cards declared staged parachutes, but zero runtime code applied parachute drag — dropped pallets fell like unbraked bricks; (2) ramp envelope checked TAS only with no attitude/G-load interlock | (1) Implemented 8-substep unconditionally stable Strang-split quadratic parachute drag + wind drift + riser pendulum damping reading exact FM 4-20.142 / FM 4-20.102 store card parameters (`~7.5 m/s` G-12E terminal descent); (2) added CAS dynamic-pressure check plus bank (`<= 20 deg`), pitch (`<= 18 deg`), and `0.5..1.8 g` interlocks |
| Airborne Comm Relay | `CommRelay.cpp` | Passed full 990 MHz tuning span (`activeBandMax - activeBandMin`) into `ea::spectralOverlap`, diluting a 20 MHz spot jammer by ~17 dB and inflating `jamPowerDbm_` by ~25 dB while double-counting FHSS `processingGainDb_` | Replaced with exact Friis in-band jammer power $P_{J,\text{in}} = P_{\text{rx}} \cdot (\text{ovHz} / B_J)$, channel PSD $J_0 = P_{J,\text{in}} / \max(B_{\text{chan}}, \text{ovHz})$, and single application of FHSS `processingGainDb_` |
| COMINT / ESM Receiver | `ComintReceiver.cpp` | Ignored `bandwidthHz` and `powerW` in `classifyComintNetwork`, did not enforce `bandMinHz_..bandMaxHz_` passband filtering, and omitted DF uncertainty/geolocation counters | Enforced RF passband filter, used `bandwidthHz` and `powerW` in network classification, and exported `comint_last_bearing_sigma_rad` and `comint_geolocated_contacts` |
| Tight Formation Control | `FormationTemplates.{h,cpp}` | Hardcoded legacy `-28.4, 7.3` boom offset and no multi-km kinematic braking profile | Added `RefuelObservation`, `RefuelDroguePreContact`, `RefuelDrogueContact`, `RefuelEchelon` modes, exact `computeRefuelFormationSlot()`, distance-scheduled `sqrt(2 a d)` closure braking, and wake-trimming integral window |
| Contingency Flight Autonomy | `ContingencyFa.cpp` | When fuel-starved (`availableFuelKg == 0`, `burnPerM == 0`), `0 <= 0` marked every airfield on Earth `reachable = true`, suppressing `HardDitch` | Replaced zero-fuel reachability with conservative aerodynamic glide-ratio reachability `(altMsl - (elev + 150)) * L/D` (`L/D = 9`) |
| Safety Flight Autonomy | `SafetyFa.cpp` | Line 398 turned LEFT (`-1`) into port-quarter intruders (`relBearing in [-45, -36] deg`) | Fixed ICAO Annex 2 lateral escape sign: starboard intruders (`0 < relBearing <= 135 deg`) break left (`-1`), port intruders break right (`+1`), head-on (`|relBearing| < 36 deg`) both break right (`+1`) |
| Scenarios & Arena Runner | `scenarios/04_tanker_refuel_wing.json`, `python/fsim/arena.py` | (1) `F-35A` paired with `KC-46A` drogue; (2) `arena.py:564-580` teleport-spawned receivers 30 m behind tankers; (3) `relay_enabled` and `jamming_support` scenario flags were ignored | (1) Rebuilt scenario with factual `KC-135R` Boom -> `F-15C`/`F-35A` and `KC-46A` Drogue -> `F/A-18C`/`EA-18G` starting 1.15-2.2 km astern; (2) deleted spawn cheat and implemented multi-phase Link-16 PPLI rendezvous (`truth == 0`); (3) wired `relay_enabled` and `jamming_support` payload activation |

### 3.1 Clean Modules Verified (Zero Shortcuts Found)

- `scenarios/01_bvr_1v1.json`, `scenarios/03_carrier_ops.json`, `scenarios/05_dogfight_wvr.json`, `scenarios/06_rcs_proving_ground.json`: Audited for spawn integrity, loadout compatibility, and strict Agent boundary usage. No teleportation or truth leaks found. `scenarios/02_bvr_4v4_awacs_ew.json` had unactivated `relay_enabled`/`jamming_support` flags, now wired in `arena.py`.
- `SafetyFa.cpp` AGCAS terrain avoidance & flight-envelope protection: Uses finite terrain elevation sampling, real climb/turn kinematics, and zero omniscient shortcuts.
- `ContingencyFa.cpp` lost-link timer & fuel-leak rate detection: Uses real fuel-flow vs mass-loss divergence and deterministic lost-link state transitions.

---

## 4. Verification Scope

All fixes are verified by fast, targeted native and Python test suites (without launching GUI windows):
- `fsim_tests` Catch2 `[special_agra]`: 35-aircraft hardware lookup, strict Boom/Drogue/`None` refusals, physical boom actuator rate limits and mechanical stop breakaway, drogue catenary scaling, bow-wave deflection, slack loop and taut breakaway, tanker Biot-Savart wake downwash/roll coupling, live JSBSim mass/CG-conserving transfer, staged `cds-a22` parachute terminal descent (`~7.5 m/s`), `CommRelay` exact FHSS link budget, `ComintReceiver` band/bandwidth/power classification, `ContingencyFa` glide reachability, and `SafetyFa` port-intruder escape.
- `fsim_contact_collision_test` Catch2 `[contact_collision]`: full 3x3 inertia effective mass, passive scrape kinetic-energy non-creation, separating-contact non-collision, and asymmetric wing-shear momentum conservation.
- `tests/python/test_arena.py`: honest multi-phase Link-16 PPLI aerial refueling rendezvous from `> 1 km` separation (`KC-135R` Boom + `KC-46A` Drogue) with strict `truth == 0` enforcement.
