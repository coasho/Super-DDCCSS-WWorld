# Operational US Navy and PLA Navy Aircraft Carrier Fleet Specifications

This technical reference consolidates public engineering specifications, flight-deck geometry, launch and recovery systems, superstructure layouts, and hull rosters for all operational and sea-trialing aircraft carrier classes of the United States Navy (USN) and People's Liberation Army Navy (PLAN). All coordinate conventions match the simulation ship-body frame (`+x` forward toward bow, `+y` starboard, `+z` down from calm waterline center of gravity).

---

## 1. Comparative Master Specification Table

| Parameter | USN Nimitz Early/Mid (`CVN-68`..`CVN-75`) | USN Nimitz Modernized (`CVN-76`, `CVN-77`) | USN Gerald R. Ford (`CVN-78`, `CVN-79`) | PLAN Type 001 Liaoning (`CV-16`) | PLAN Type 002 Shandong (`CV-17`) | PLAN Type 003 Fujian (`CV-18`) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Propulsion** | 2x A4W nuclear reactors, 4 shafts | 2x A4W nuclear reactors, 4 shafts | 2x A1B nuclear reactors, 4 shafts | Conventional steam turbines, 4 shafts | Conventional steam turbines, 4 shafts | Conventional steam turbines + MVDC IPS, 4 shafts |
| **Full-Load Displacement** | ~100,000-104,000 tonnes | ~101,000-104,000 tonnes | ~100,000 tonnes | ~60,000-66,000 tonnes | ~66,000-70,000 tonnes | ~80,000-85,000 tonnes |
| **Length Overall (LOA)** | 332.8 m (1,092 ft) | 332.8 m (1,092 ft) | 337.0 m (1,106 ft) | 304.5 m (999 ft) | 305.0-312.0 m (modeled 308.0 m) | 316.0 m (1,037 ft) |
| **Waterline Length (LWL)** | 317.0 m (1,040 ft) | 317.0 m (1,040 ft) | 317.0 m (1,040 ft) | 270.0 m (886 ft) | 272.0 m (892 ft) | 300.0 m (984 ft) |
| **Flight-Deck Max Beam** | 76.8 m (252 ft) | 76.8 m (252 ft) | 78.0 m (256 ft) | 75.0 m (246 ft) | 75.0 m (246 ft) | 76.0-78.0 m (modeled 76.5 m) |
| **Waterline Beam** | 40.8 m (134 ft) | 40.8 m (134 ft) | 41.0 m (134.5 ft) | 35.4 m (116 ft) | 35.4 m (116 ft) | 39.5 m (130 ft) |
| **Flight-Deck Height (MSL)** | 20.1 m (~66 ft) | 20.1 m (~66 ft) | 20.1 m (~66 ft) | 17.5 m flat (+5.6 m ramp lip = 23.1 m) | 17.5 m flat (+4.8 m ramp lip = 22.3 m) | 19.2 m (~63 ft) |
| **Bow Form** | Conventional raked bow | Hydrodynamic bulbous bow | Redesigned bulbous bow | Flared Kuznetsov-derived bow | Flared Kuznetsov-derived bow | High-freeboard supercarrier bow |
| **Launch Architecture** | CATOBAR (Steam) | CATOBAR (Steam) | CATOBAR (EMALS) | STOBAR (14.0 deg ski-jump) | STOBAR (12.0 deg ski-jump) | CATOBAR (EMALS, MVDC) |
| **Catapult / Spot Count** | 4x C-13-1 / C-13-2 steam | 4x C-13-2 steam | 4x EMALS (122 MJ LIM) | 0 catapults / 3 STOBAR spots (`C1`, `C2`, `C3`) | 0 catapults / 3 STOBAR spots (`C1`, `C2`, `C3`) | **3x EMALS** (2 bow + 1 angled waist) |
| **Power Stroke / Run Length** | 94.5 m (310 ft) stroke | 94.5 m (310 ft) stroke | 91.4 m (300 ft) power stroke | `C1`/`C2`: 105 m; `C3`: 195 m | `C1`/`C2`: 105 m; `C3`: 195 m | ~96.0 m power stroke (~105-108 m track) |
| **Ski-Jump Exit Angle / Curve** | Flat deck (0.0 deg) | Flat deck (0.0 deg) | Flat deck (0.0 deg) | 14.0 deg curved ramp (54 m length) | 12.0 deg curved ramp (54 m length) | Flat deck (0.0 deg) |
| **Jet Blast Deflectors (JBDs)** | 4 (water-cooled hydraulic) | 4 (water-cooled hydraulic) | 4 (active-cooled panels) | 3 (water-cooled, aft of `C1`/`C2`/`C3`) | 3 (water-cooled, aft of `C1`/`C2`/`C3`) | 3 (flush hydraulic, aft of Cats 1-3) |
| **Angled Deck Angle** | -9.15 deg (port) | -9.15 deg (port) | -9.0 deg (port) | -7.0 deg (port) | -7.0 deg (port) | -8.5 deg (public estimates 6.0-8.5 deg) |
| **Angled Deck Length / Width** | 238.0 m / 26.5 m | 238.0 m / 26.5 m | 242.0 m / 27.0 m | 205.0 m / 24.0 m | 208.0 m / 24.5 m | 224.0 m / 25.5 m |
| **Arresting Gear Type** | Mk 7 Mod 3 hydraulic | Mk 7 Mod 3 hydraulic | Advanced Arresting Gear (AAG) | Hydraulic constant-runout | Hydraulic constant-runout | Electromagnetic arresting gear |
| **Arresting Wire Count** | **4** (#1-#4, target #3) | **3** (#1-#3, target #2) | **3** (#1-#3, target #2) | **4** (#1-#4, target #2/#3) | **4** (#1-#4, target #2/#3) | **4** (#1-#4, target #3) |
| **Wire Spacing** | 12.2 m (40 ft) | 12.2 m (40 ft) | 12.2 m (40 ft) | 12.0 m | 12.0 m | 12.0 m |
| **Aircraft Elevators** | **4** (2 stbd fwd, 1 stbd aft, 1 port aft) | **4** (2 stbd fwd, 1 stbd aft, 1 port aft) | **3** (2 stbd fwd, 1 port aft, **0 stbd aft**) | **2** (1 stbd fwd, 1 stbd aft, 0 port) | **2** (1 stbd fwd, 1 stbd aft, 0 port) | **2** (1 stbd fwd, 1 stbd aft, 0 port) |
| **Optical Landing System** | IFLOLS (3.5 deg glideslope) | IFLOLS (3.5 deg glideslope) | IFLOLS + JPALS / PLM (3.5 deg) | PLAN Fresnel OLS (3.5 deg) | PLAN Fresnel OLS (3.5 deg) | PLAN Fresnel OLS (3.5 deg) |

---

## 2. Active Hull Rosters and Variant Breakdown

### 2.1 United States Navy (USN)

#### Nimitz-Class Early and Mid Sub-Class (4 Arresting Wires, Legacy Island)
- **CVN-68** USS *Nimitz* (commissioned 1975; C-13-1 steam catapults)
- **CVN-69** USS *Dwight D. Eisenhower* (commissioned 1977; C-13-1 steam catapults)
- **CVN-70** USS *Carl Vinson* (commissioned 1982; C-13-1 steam catapults)
- **CVN-71** USS *Theodore Roosevelt* (commissioned 1986; C-13-1 steam catapults)
- **CVN-72** USS *Abraham Lincoln* (commissioned 1989; C-13-2 steam catapults)
- **CVN-73** USS *George Washington* (commissioned 1992; C-13-2 steam catapults)
- **CVN-74** USS *John C. Stennis* (commissioned 1995; C-13-2 steam catapults)
- **CVN-75** USS *Harry S. Truman* (commissioned 1998; C-13-2 steam catapults)

Key distinguishing architecture:
- **Flight deck and elevators**: 4 deck-edge elevators arranged as 2 starboard forward of the island (#1 and #2), 1 starboard aft of the island (#3), and 1 port aft behind the angled waist (#4).
- **Arresting gear**: 4 Mk 7 Mod 3 cross-deck pendants spaced 12.2 m (40 ft) apart (`36.7 m`, `48.9 m`, `61.1 m`, `73.3 m` forward of the stern ramp). Target wire is Wire #3 (`61.1 m`).
- **Island and sensors**: Multi-tier mid-aft starboard island with separate forward main lattice mast and aft radar tower housing rotating AN/SPS-48E/G 3-D and AN/SPS-49 2-D air-search radars, topped by Primary Flight Control (PriFly) overlooking the flight deck.

#### Nimitz-Class Modernized Sub-Class (3 Arresting Wires, Bulbous Bow, Modernized Island)
- **CVN-76** USS *Ronald Reagan* (commissioned 2003; first Nimitz hull fitted with hydrodynamic bulbous bow, redesigned stepped island with single integrated main mast, and 3-wire Mk 7 Mod 3 recovery)
- **CVN-77** USS *George H.W. Bush* (commissioned 2009; transition hull with bulbous bow, curved flight-deck bow edge, compact stealth-faceted island shifted slightly aft, and 3-wire Mk 7 Mod 3 recovery)

Key distinguishing architecture:
- Retains 332.8 m LOA, 76.8 m flight-deck beam, 4x C-13-2 steam catapults (94.5 m stroke), 4 JBDs, and 4 elevators (2 starboard forward of island, 1 starboard aft of island, 1 port aft).
- Reduces arresting wires from 4 to **3** Mk 7 Mod 3 cross-deck pendants (`42.8 m`, `55.0 m`, `67.2 m` forward of stern ramp; center target Wire #2 at `55.0 m`) to save internal machinery space and maintenance overhead.

#### Gerald R. Ford-Class (EMALS, 3 AAG Wires, 3 Elevators, Far-Aft Stealth Island)
- **CVN-78** USS *Gerald R. Ford* (commissioned 2017; Dual Band Radar suite: 3x AN/SPY-3 X-band + 3x AN/SPY-4 S-band fixed faces)
- **CVN-79** USS *John F. Kennedy* (fitting out / trials; transitions to AN/SPY-6(V)3 Enterprise Air Surveillance Radar with 3 fixed AESA faces)
- *(Under construction: CVN-80 USS Enterprise, CVN-81 USS Doris Miller — identical flight-deck architecture.)*

Key distinguishing architecture:
- **Flight deck**: 337.0 m LOA, 78.0 m max beam, angled deck at -9.0 deg, expanded forward/midships aircraft servicing ("pit-stop") stations.
- **Launch system**: 4x EMALS linear-induction-motor tracks (2 bow, 2 angled waist) with 122 MJ launch energy capacity and ~91.4 m (300 ft) active power stroke, backed by 4 JBDs.
- **Arresting gear**: **3x AAG** (Advanced Arresting Gear) electro-mechanical water-twister / induction-motor arresting engines, spaced 12.2 m apart (`42.8 m`, `55.0 m`, `67.2 m` forward of stern ramp; target Wire #2 at `55.0 m`).
- **Elevators**: **3 deck-edge elevators** — 2 starboard forward of the island and 1 port aft. **There is ZERO elevator aft of the island on the starboard side**, allowing the compact stealth island to sit ~43 m further aft and outboard than on Nimitz-class carriers.

---

### 2.2 People's Liberation Army Navy (PLAN)

#### Type 001 Liaoning (`CV-16`)
- **CV-16** *Liaoning* (commissioned September 2012; completed from ex-Project 1143.5 *Varyag* hull).
- **Hull & deck**: 304.5 m LOA, 270.0 m LWL, 75.0 m flight-deck beam, 35.4 m waterline beam, 17.5 m calm-water flat flight-deck height.
- **STOBAR bow ski-jump**: Smooth upward-curved **14.0 deg** exit-angle bow ramp spanning the forward ~54.0 m of the bow (`x = +98.25 m` to `+152.25 m`), raising the bow lip ~5.6 m above the flat deck (~23.1 m MSL).
- **Takeoff spots and holdbacks**: 3 STOBAR takeoff spots equipped with flush retractable **hydraulic wheel-chock holdbacks** (restraining main landing gear tires at full afterburner until pilot/shooter release) and 3 water-cooled Jet Blast Deflectors:
  - **Spot C1** (Bow Starboard, short run): **105 m** run to bow lip (`startX = +47.25 m`, `startY = +5.5 m`).
  - **Spot C2** (Bow Port, short run): **105 m** run to bow lip (`startX = +47.25 m`, `startY = -9.5 m`, angled `+2.2 deg` starboard toward bow lane).
  - **Spot C3** (Waist Port, heavy max-weight run): **195 m** run to bow lip (`startX = -42.75 m`, `startY = -16.0 m`, angled `+3.2 deg` starboard along port waist onto bow ramp).
- **Recovery deck**: -7.0 deg angled landing strip (205.0 m length, 24.0 m width) with **4 hydraulic arresting wires** spaced 12.0 m apart (`42.0 m`, `54.0 m`, `66.0 m`, `78.0 m` forward of stern ramp).
- **Elevators**: **2 starboard deck-edge elevators** (1 forward of island, 1 aft of island; zero port elevators).
- **Island**: Kuznetsov-derived elongated starboard island incorporating 4 angled Type 346 S-band AESA radar panels, main funnel uptake, top radar mast, bridge, and PriFly.

#### Type 002 Shandong (`CV-17`)
- **CV-17** *Shandong* (commissioned December 2019; first indigenously built Chinese carrier).
- **Hull & deck**: ~305-312 m LOA (modeled at 308.0 m), 272.0 m LWL, 75.0 m flight-deck beam, 35.4 m waterline beam, 17.5 m flat flight-deck height.
- **STOBAR bow ski-jump**: Re-engineered **12.0 deg** exit-angle curved bow ramp (~54.0 m length, ~4.8 m lip rise to ~22.3 m MSL), optimized for J-15 aerodynamic departure margins and lower nose-gear compression transients at heavy takeoff weights.
- **Takeoff spots and holdbacks**: 3 STOBAR launch spots (`C1` 105 m, `C2` 105 m, `C3` 195 m) with retractable hydraulic wheel-chock holdbacks and 3 water-cooled JBDs.
- **Recovery deck**: -7.0 deg angled landing strip (208.0 m length, 24.5 m width) with **4 hydraulic arresting wires** spaced 12.0 m apart.
- **Elevators**: **2 starboard deck-edge elevators** (1 forward of island, 1 aft of island).
- **Island**: ~10% shorter indigenous superstructure featuring twin glazed bridge tiers (navigation bridge + fleet/aviation command bridge) and 4 flush flat Type 346A AESA panels, freeing additional aft-starboard flight-deck parking area.

#### Type 003 Fujian (`CV-18`)
- **CV-18** *Fujian* (launched June 2022, sea trials 2024-2025; China's first CATOBAR supercarrier).
- **Hull & deck**: 316.0 m LOA, 300.0 m LWL, 76.0-78.0 m flight-deck beam (modeled 76.5 m), 39.5 m waterline beam, 19.2 m flat flight-deck height.
- **Launch system**: Flat CATOBAR flight deck equipped with **EXACTLY 3 electromagnetic catapults** (Medium-Voltage Direct Current integrated power architecture; **never 4**):
  - **Cat 1** (Bow Starboard): ~96 m active stroke (~105-108 m track).
  - **Cat 2** (Bow Port): ~96 m active stroke (~105-108 m track).
  - **Cat 3** (Angled Waist): ~96 m active stroke (~105-108 m track).
  - Backed by **3 flush hydraulic JBDs**.
- **Recovery deck**: Angled landing strip (-8.5 deg modeled; open-source satellite estimates range from -6.0 deg to -8.5 deg), 224.0 m length, 25.5 m width, fitted with **4 electromagnetic arresting wires** spaced 12.0 m apart (`40.0 m`, `52.0 m`, `64.0 m`, `76.0 m` forward of stern ramp).
- **Elevators**: **2 large starboard deck-edge elevators** (1 forward of island, 1 aft of island; zero port elevators), sized to handle two J-15T/J-35 fighters per lift cycle.
- **Island**: Compact, stealth-faceted starboard superstructure positioned aft with a clean slanted composite integrated mast housing flush dual-band (S/X-band) AESA panels and combined bridge / PriFly.

---

## 3. Physical Flight-Deck Launch and Recovery Engineering Models

### 3.1 6-DOF Moving Deck Contact and Ski-Jump Surface Geometry
- Every landing-gear wheel contact point queries the instantaneous 6-DOF carrier deck pose in WGS-84 ECEF via `MovingGroundProviderV1` inside JSBSim's `ProviderGroundCallback::GetAGLevel`:
  - **Geodetic surface height**: exact 6-DOF heaved, pitched, rolled deck elevation plus local curved ski-jump ramp height $h_{\text{ramp}}(x)$ for STOBAR carriers.
  - **3-D surface unit normal**: exact tilted deck-plus-ramp upward normal in ECEF, $\mathbf{n}_{\text{ship}} = (-\sin\theta_{\text{ramp}}, 0, -\cos\theta_{\text{ramp}})^T$ rotated by $R_{\text{ship}\to\text{ECEF}}$.
  - **Contact-point ECEF linear & angular velocity**: $\mathbf{v}_{\text{ECEF}} = \mathbf{v}_{\text{ship,ECEF}} + R_{\text{ship}\to\text{ECEF}}(\boldsymbol{\omega}_{\text{ship}} \times \mathbf{r}_{\text{contact}})$ converted to ft/s, and $\boldsymbol{\omega}_{\text{ECEF}} = R_{\text{ship}\to\text{ECEF}}\boldsymbol{\omega}_{\text{ship}}$ in rad/s.
- With exact surface height, normal, linear velocity, and angular velocity supplied natively to JSBSim's `FGLGear` and `FGAccelerations` PGS friction solver, aircraft tires rest motionless under wheel brakes on a 30-kt pitching deck, roll with true tire friction during bolters and STOBAR takeoff runs, and physically compress and pitch up the 12 deg / 14 deg ski-jump curve via Newtonian landing-gear strut forces.

### 3.2 Ski-Jump Ramp Profile ($C^1$ Smooth Convex Curve)
For STOBAR carriers (`CV-16` 14.0 deg, `CV-17` 12.0 deg), over normalized longitudinal coordinate $u = \text{clamp}((x - x_{\text{ramp0}}) / L_{\text{ramp}}, 0, 1)$ with $L_{\text{ramp}} = 54.0\text{ m}$:
- Height above flat deck:
  $$h(u) = L_{\text{ramp}} \tan(\theta_{\text{exit}}) \left(\frac{1}{4} u^2 + \frac{1}{6} u^3\right)$$
- Local longitudinal slope:
  $$\frac{dh}{dx}(u) = \tan(\theta_{\text{exit}}) \left(\frac{1}{2} u + \frac{1}{2} u^2\right), \quad \theta_{\text{ramp}}(u) = \arctan\left(\frac{dh}{dx}\right)$$
- Properties: $h(0) = 0$, $\theta_{\text{ramp}}(0) = 0^\circ$ (tangent to flat deck with mild entry curvature $R_0 > 430\text{ m}$), $\theta_{\text{ramp}}(1) = \theta_{\text{exit}}$ exact (`14.0 deg` on CV-16, `12.0 deg` on CV-17), lip height `5.61 m` (CV-16) / `4.78 m` (CV-17), and bounded peak centripetal strut acceleration (~2 g at 55 m/s).

### 3.3 CATOBAR Steam (C-13-2) vs. EMALS Launch Physics
- **Holdback bar tension and release threshold**: While hooked up on the catapult shuttle, a mechanical holdback fitting restrains the nose gear against the ship's deck structure while engines spool to MIL / MAX AB. Upon launch valve opening / EMALS energization, shuttle thrust builds rapidly; once net axial tension (engine thrust + shuttle force) exceeds the mass-calibrated holdback release load $F_{\text{release}}$ (typically ~220-340 kN for a 15-22 tonne naval fighter), the holdback bar snaps cleanly to zero and the stroke begins.
- **Steam C-13-2 thermodynamic pressure profile**: Open-loop physical steam cylinder force $F_{\text{steam}}(s)$ calibrated by aircraft gross weight (steam accumulator pressure set by the catapult officer / Weight Board before firing): sharp initial valve-opening pressure rise (~0.10 s), early-stroke peak (~1.18x mean stroke force), and gradual adiabatic expansion decay (~0.86x mean force near stroke end) plus realistic shuttle/piston friction and aerodynamic drag overcome naturally by Newton's second law.
- **EMALS linear induction motor (LIM) profile**: Digitally regulated linear-synchronous/induction-motor thrust $F_{\text{EMALS}}(s)$ capped by 122 MJ stroke energy and maximum rail thrust: smooth 0.14 s current ramp-in, flat constant-force plateau (~1.02x mean force) minimizing airframe peak-G stress, and clean current taper into the water/eddy-current brake zone.

### 3.4 STOBAR Hydraulic Wheel-Chock Holdbacks
- On `CV-16` and `CV-17`, there is no catapult shuttle force. Retractable steel wheel-chock blocks behind/ahead of the main landing gear hold the aircraft stationary on Spot `C1`, `C2`, or `C3` while engines spool to full afterburner (`> 92%` throttle / thrust threshold).
- When released, the wheel chocks drop flush into the flight deck (zero external thrust boost is applied). The aircraft accelerates strictly under its own jet engines along the 105 m or 195 m deck run, climbs the 3-D curved 12 deg / 14 deg ski-jump ramp via native `FGLGear` tire/strut contact, and launches off the bow lip on a positive upward flight path.

### 3.5 Arresting Gear Physics (Mk 7 Mod 3, AAG, and PLAN Hydraulic/EM)
- Swept 3-D tailhook shoe intersection checks against all active cross-deck pendants (`3` on `CVN-76`/`77`/`78`/`79`, `4` on `CVN-68`..`75` and `CV-16`/`17`/`18`).
- Upon wire engagement, twin V-deflected purchase-cable legs apply physical constant-runout hydraulic orifice / electro-mechanical water-twister tension $T_{\text{leg}}(x_{\text{run}}, v_{\text{rel}})$ governed by the cam/valve pressure schedule over the ~92 m runout stroke, with initial cable elasticity ramp-in, velocity-squared hydraulic damping, and natural zero-crossing transition as relative speed falls to rest.
- Once arrested (`v_rel < 0.8 m/s`), cable tension smoothly retracts/releases slack and the aircraft holds stationary on the moving 6-DOF deck strictly through its own JSBSim wheel brakes and tire friction on the moving deck (zero synthetic holding forces).

---

## 4. Public Reference Sources
- U.S. Navy Official Fact Files: *Aircraft Carriers - CVN* (`navy.mil`), *USS Gerald R. Ford (CVN-78)*, *USS Nimitz (CVN-68)*, *EMALS & AAG Program Briefs* (NAVAIR / General Atomics).
- Director, Operational Test and Evaluation (DOT&E) Annual Reports: *CVN-78 Gerald R. Ford Class* (EMALS 122 MJ, 3-wire AAG, 3 elevators, DBR vs. AN/SPY-6(V)3 EASR on CVN-79).
- Center for Strategic and International Studies (CSIS) ChinaPower Project: *How Advanced Is China's Third Aircraft Carrier (Type 003 Fujian)*, *Liaoning (CV-16)*, and *Shandong (CV-17)* imagery analyses.
- Naval Technology & Seaforces Online carrier engineering profiles (`CVN-68`..`CVN-79`, `CV-16`, `CV-17`, `CV-18`).
- Open literature on Project 1143.5 / STOBAR ski-jump ramp aerodynamics and C-13 steam / Mk 7 Mod 3 arresting-engine dynamics.
