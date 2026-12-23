# Batteries, supercapacitors and fuel storage design

Detailed physical specification for Kinetic's energy-storage core (`kn-storage` plus `kn-net-dc` / `kn-net-fluid`
element adapters, Phase 1e; plan sections 5.2, 5.5, 17.6, 17.6a, 23.1 and 24; catalogue
[`docs/catalogue/energy-storage.md`](../catalogue/energy-storage.md)).

See [`machines.md`](machines.md) for the master machines architecture, `kn-net` and `kn-physics` coupling pipeline,
monster scenes and budgets, determinism rules, crate layers and lab benches.

**Clean-room rule:** Every electrochemical, electrical and fluid-slosh model below comes from published engineering
literature and standards (Plett, Linden & Reddy, Doerffel & Sharkh, Manwell & McGowan, Wang et al., Zubieta & Bonert,
Abramson / NASA SP-106, Dodge, EN 50342, SAE J537, IEEE 485, UN ECE R100). Nothing is derived from any other game.

---

## 1. Equivalent-circuit battery cell model (2-RC Thevenin ECM)

`crates/kn-net-dc/src/battery.rs` currently models a 1-node linear lead-acid OCV behind fixed `R_int`. Plan §5.5,
§17.6a and §24 require cell-by-cell modelling across lead-acid (flooded, EFB, AGM, VRLA) and lithium-ion (NMC, NCA,
LFP, LTO), capturing transient voltage sag & recovery, cold cranking, Peukert high-rate capacity loss, temperature
derating, hysteresis, ageing, balancing and thermal runaway.

### 1.1 Electrical circuit equations (Plett 2015, vol. 1, ch. 2)

Every cell `i` is represented by a **second-order Thevenin equivalent circuit** (`OCV + R_0 + R_1∥C_1 + R_2∥C_2`)
plus a one-state open-circuit voltage hysteresis term `h_i` (essential for LFP's flat `3.2–3.3 V` plateau and
lead-acid rest recovery):

```text
Terminal voltage:    V_cell = OCV(z, T) + M · h − R_0(z, T, SoH) · I − V_1 − V_2
State of charge:     dz/dt  = −η_c(I) · I / (3600 · Q_nom · SoH_Q) − k_sd(T) · z
RC branches:         dV_1/dt = −V_1 / τ_1 + I / C_1,        τ_1 = R_1 C_1 ≈ 1–15 s   (charge transfer / double layer)
                     dV_2/dt = −V_2 / τ_2 + I / C_2,        τ_2 = R_2 C_2 ≈ 30–300 s (solid/electrolyte diffusion)
Hysteresis:          dh/dt   = −|κ_h · I / Q_cell| · (h + sign(I))     (h ∈ [−1, +1])
```

(`I > 0` for discharge; coulombic efficiency `η_c = 1.0` on discharge, `0.85–0.92` lead-acid / `0.995` Li-ion on charge.)

**Exact discrete ZOH step (unconditionally stable at 240 Hz and across hours-long time skips!):**
Because `τ_1, τ_2` are piecewise constant over a step `Δt`, both RC branches integrate analytically:
```text
a_k = exp(−Δt / τ_k),      V_k(t + Δt) = a_k · V_k(t) + R_k · (1 − a_k) · I
```
Inside `kn-net-dc`'s MNA stamp (`Element<f64>`), a cell (or series string) presents exact linear companion EMF
`E_eq = OCV(z, T) + M · h − a_1 V_1 − a_2 V_2` behind effective step resistance
`R_eq = R_0 + R_1 (1 − a_1) + R_2 (1 − a_2)` — keeping the sparse nodal matrix strictly linear and diagonally dominant
in a single Newton pass!

### 1.2 Temperature dependence & OCV tables

- **Open-circuit voltage `OCV(z, T)`:** Stored as a 21-point monotone cubic Hermite (Fritsch–Carlson) table per
  chemistry (`z ∈ [0, 1]` in `0.05` steps) plus entropic temperature coefficient `dE/dT` (`+0.2 to +0.4 mV/K` lead-acid;
  chemistry-dependent `−0.1 to +0.2 mV/K` Li-ion).
- **Arrhenius internal resistance scaling (Linden & Reddy §23.4; Plett ch. 2):**
  ```text
  R_k(z, T, SoH) = R_k,25(z) · exp((E_a,R / R_u) · (1 / T − 1 / 298.15)) · (1 + α_age · (1 − SoH_R))
  ```
  For lead-acid (`E_a,R / R_u ≈ 2,100 K`), `R_0` rises `~1.9×` at `0 °C` and `~3.8×` at `−18 °C`, reproducing the exact
  voltage sag of `DC-07` and authentic sluggish winter engine cranking!
- **Joule + entropic heat generation (Bernardi et al. 1985):**
  ```text
  Q̇_cell = I² · R_0 + V_1² / R_1 + V_2² / R_2 + I · T · (dOCV/dT) + Q̇_side(gassing / runaway)
  ```
  Injected directly into the cell/module node in `kn-net-heat` (`HeatCapacity` + conduction to cold plate or air).

---

## 2. Lead-acid cranking, Peukert capacity and ageing

### 2.1 Kinetic Battery Model (KiBaM) / dynamic Peukert capacity (`DC-06`, `DC-07`)

Simple Peukert formulas `t = H (C / (I H))^k` apply only to constant-current discharge (Doerffel & Sharkh 2006). To
handle **variable loads** (cranking bursts, solar cycles, trailer breakaway) while still matching the exact Peukert
law at constant current (`DC-06` within `2%`), lead-acid cells split charge into an **available well** `q_1` (fraction
`c`, immediately accessible at the plates) and a **bound well** `q_2` (fraction `1 − c`, acid in bulk electrolyte
diffusing across conductance `k_d(T)` — Manwell & McGowan 1993):

```text
dq_1/dt = −I + k_d(T) · (q_2 / (1 − c) − q_1 / c)
dq_2/dt = −k_d(T) · (q_2 / (1 − c) − q_1 / c)
```

- At high discharge rate (`50 A` on a `100 Ah` battery, `C/2`), `q_1` depletes before `q_2` can diffuse across,
  cutting off early at `~63.1 Ah` (`k ≈ 1.20` Peukert behaviour); resting the battery allows `q_2 → q_1` diffusion so
  terminal voltage genuinely recovers!
- **Cold cranking (EN 50342-1 / SAE J537):** Parameter `CCA` (e.g., `760 A` at `−18 °C`) anchors `R_0(−18 °C)` so a
  fully charged healthy battery holds `≥ 7.2 V` after 30 s (SAE J537) or `≥ 7.5 V` at 10 s (EN 50342-1) at rated CCA,
  while a cold, half-flat or aged battery sags below starter solenoid hold-in voltage (`~6–7 V`) and clicks.
- **Lead-acid failure & chemistry modes:**
  - *Gassing & water loss:* Above `2.38 V/cell` (`14.3 V` on 12 V at `25 °C`), a parallel Tafel gassing branch draws
    overcharge current `I_gas = I_0 exp((V − V_gas)/V_t)`, heating the cell, evolving hydrogen, and depleting flooded
    electrolyte (raising `R_0` and cutting `Q`).
  - *Sulphation:* Prolonged storage below `z < 0.70` permanently grows sulphation state `s_sulf`, raising `R_0` and
    reducing usable capacity.
  - *Electrolyte freezing:* Acid specific gravity drops linearly from `1.28` (`T_freeze ≈ −65 °C`) at `z = 1.0` to
    `1.10` (`T_freeze ≈ −7 °C`) at `z = 0.0` (Linden & Reddy §23.3) — a flat battery left outside in winter freezes
    solid and cracks its case!
  - Built in `kn-storage`'s `lead_acid/abuse.rs`, with a charge law of its own so a full battery takes only its gassing (`docs/decisions.md` §591);
    its hydrogen gathers in a closed box and a spark bursts it (`kn_fire::blast`, §705).

### 2.2 Lithium-ion chemistries and ageing (NMC, NCA, LFP, LTO)

| Chemistry | Nominal / min / max `V_cell` | Typical `R_0` (25 °C, 1 Ah norm) | Low-T charge plating threshold | Thermal runaway onset `T_onset` |
| --- | --- | --- | --- | --- |
| **NMC / NCA** | `3.65 / 2.80 / 4.20 V` | `~40 mΩ·Ah` | `< 0 °C` (high C-rate `< 5 °C`) | `140–160 °C` (high exothermic energy) |
| **LFP (`LiFePO₄`)** | `3.25 / 2.50 / 3.65 V` | `~35 mΩ·Ah` | `< 0 °C` (strict BMS cutoff) | `210–250 °C` (mild exothermic energy) |
| **LTO** | `2.35 / 1.50 / 2.80 V` | `~25 mΩ·Ah` | `−30 °C` (plating-resistant) | `> 250 °C` |

- **Calendar & cycle ageing (Wang et al. 2011; Schmalstieg et al. 2014):**
  ```text
  ΔQ_cal = k_cal · exp(−E_cal / (R_u T)) · f_V(OCV) · √t          (accelerated at high SoC & high temperature)
  ΔQ_cyc = k_cyc(C_rate) · exp(−E_cyc / (R_u T)) · (Ah_thru)^z_p  (z_p ≈ 0.55–0.75)
  ΔQ_plt = k_plt · max(0, −I_chg − I_plate_lim(T, z)) · Δt        (cold charging lithium plating!)
  ```
  Capacity fade `SoH_Q = 1 − ΔQ_tot` and resistance growth `SoH_R` advance naturally in real time **and** across game
  time skips (§5.2).

---

## 3. Pack architecture, BMS and thermal runaway

### 3.1 Cell-by-cell packs (`battery_lithium`, `battery_lead_acid`)

A battery pack of `N_s` series groups × `N_p` parallel cells (`energy-storage.md`) is simulated at **individual series
group resolution** (e.g., 6 cells for a 12 V lead-acid battery; 96S for a 350 V PHEV pack; 16S for a 48 V LFP rack
module; 200S for an 800 V EV pack):
- Within a single `Element<f64>` pack interface to `kn-net-dc`, all `N_s` series cells carry the exact same string
  current `I_pack` (plus individual passive balancing bleed currents `I_bal,i`), so stamping the whole pack into the
  sparse DC matrix adds **only 2 external terminals** (`+`, `−`) — keeping `kn-net-dc` fast even with 100 EVs — while
  still updating **every single cell's** `(z_i, V_1,i, V_2,i, h_i, T_i, SoH_i)` in tight SIMD-friendly SoA loops!
- **One bad cell shows (`energy-storage.md`):** Manufacturing variance (`±1%` capacity / `±3%` `R_0` seeded
  deterministically) or a damaged/shorted cell (`R_short,i` internal shunt) drops pack voltage by `2.1 V` (lead-acid)
  or hits the BMS single-cell UV/OV limit early, cutting pack usable capacity until balanced or replaced!

### 3.2 Battery Management System (BMS)

Lives inside `battery_lithium` as a real supervisory controller wired via `E-CONN` / `D-CAN`:
- **Protection contactors:** Main positive/negative contactors (`kn-net-dc` switches) + pre-charge relay & resistor
  (`R_pre ≈ 20–50 Ω` charging inverter `C_dc` over `~200–500 ms` before closing main contactor; skipping pre-charge
  welds contactor tips!). Opens contactors immediately on: any cell `V_i > V_ov` or `V_i < V_uv`, over-current `|I| > I_oc`,
  cell over-temp `T_i > T_ot`, cold charge `T_i < 0 °C` (LFP/NMC), HVIL interlock open, or insulation fault (`< 500 Ω/V`
  to chassis per UN ECE R100). Built: the welds, the watched pre-charge and the insulation (`decisions.md` §612), the interlock (§705), what
  they lose breaking a current and the main fuse behind them (§811). That fuse opens only on the voltage it is made for:
  on more it burns on at about that voltage, and the short with it (§1023).
- **Dynamic current limits:** Publishes `I_chg_max(T, z_max)` and `I_dis_max(T, z_min)` over `D-CAN` to
  `charger_onboard`, `inverter_traction` and `dcdc_converter` so CC/CV charging tapers smoothly as the highest cell
  approaches `V_max`.
- **Cell balancing:** Passive bleed resistor (`R_bleed ≈ 20–50 Ω`, dissipating heat into BMS board) activated on cells
  above `min(V_i) + ΔV_bal` near top of charge, or optional active cell-to-cell flyback balancer.

### 3.3 Thermal runaway propagation (plan §17.6a)

If an individual cell exceeds `T_onset` (via external fire, crush/puncture internal short `R_short`, overcharge with
bypassed BMS, or cooling failure), a 3-stage Arrhenius exothermic decomposition heat release (Hatchard et al. 2001)
activates:
```text
Q̇_runaway,i = m_cell · ΔH_rxn · A_rxn · exp(−E_rxn / (R_u T_i)) · c_react,i,      dc_react,i/dt = −A_rxn · exp(−E_rxn / (R_u T_i)) · c_react,i
```
- Vents flammable gas & smoke (feeding the damage/fire model in Phase 1g) and conducts heat through inter-cell thermal
  conductance `G_adj` to neighbouring cells `i ± 1` in `kn-net-heat`, propagating cell-to-cell unless a placed fire
  barrier (`battery_lithium` option) and active liquid cooling keep adjacent cells below `T_onset`.

---

## 4. Supercapacitors (EDLC)

Used for high-power pulse buffering, regenerative capture and engine start-assist banks:
- **Voltage-dependent capacitance (Zubieta & Bonert 2000):**
  ```text
  C(V) = C_0 + k_V · |V|,       q(V) = C_0 V + ½ k_V V²
  ```
  Series ESR `R_esr(T)` + parallel leakage resistance `R_leak` (self-discharge time constant days–weeks) + optional
  second slow redistribution RC branch (`R_d, C_d`) for voltage rebound after fast discharge.
- **Series strings:** Modelled cell-by-cell (`V_cell,max = 2.7 V` typical) with balancing resistors/active clamp;
  over-voltage past `2.85 V/cell` rapidly accelerates ESR growth and electrolyte venting.
- **Stamping:** Exact companion conductance `G = C(V_prev) / Δt` in series with `R_esr` in `kn-net-dc`.

**As built** (`decisions.md` §1146): `SupercapString` holds cells that differ, with nothing, resistors or clamps across them, and a truck's start module of
six cells is on the cold start's jump leads. A cell keeps its voltage as it ages, not its charge.

---

## 5. Fuel and liquid tanks with dynamic slosh hand-off (`tank_liquid`)

Plan §17.6a requires liquid mass to **slosh dynamically**, damped by placed baffles, and to starve pick-up tubes on
steep slopes or low fill (`energy-storage.md` — especially critical on a part-filled `95 m³` rail tank wagon or
`400 L` crane/tractor tank!).

### 5.1 Free-surface geometry, pick-up starvation and vapour headspace

- **Tank volume & fill fraction `f ∈ [0, 1]`:** Computed from the placed tank's arbitrary convex/lofted geometry
  (bounding extents `L_x, L_y, L_z` and volume-vs-height lookup `V(h)` precomputed once at build/load time).
- **Effective free-surface tilt plane:** Given local tank body acceleration `a_body` (world acceleration minus gravity,
  rotated into tank frame) plus dynamic slosh wave tilt `(θ_sx, θ_sy)` (§5.2), the instantaneous liquid surface normal
  in tank coordinates is `n_surf = normalize(−a_eff + g · [θ_sx, 0, θ_sy])`.
- **Pick-up immersion check:** Evaluating the signed depth `d_pickup` of the placed `F-PORT` pick-up tube tip below the
  tilted free-surface plane determines whether liquid or air/vapour is drawn: when `d_pickup ≤ 0`, the tank's
  `kn-net-fluid` outlet switches smoothly to air entrainment, starving the engine fuel pump on steep grades or hard
  cornering at low fuel!
- **Vapour pressure, vents & freezing:** Sealed tanks (pressurised coolant expansion tanks with `1.1 bar` relief cap,
  or fuel tanks with rollover vent valve) track headspace gas pressure via ideal gas law; diesel tanks condense
  atmospheric moisture over diurnal thermal cycles (caught by the fuel water separator); water and 32.5% urea DEF
  freeze below `0 °C` / `−11 °C` until thawed by tank heaters. Built: the air, its cap's valves, the rollover ball, and the water in a
  diesel's tank, line, filter bowl and injectors (`docs/decisions.md` §706).

### 5.2 Equivalent mechanical slosh model & `kn-physics` hand-off (Abramson / NASA SP-106; Dodge 2000)

Simulating SPH or multi-particle fluids inside 100 moving vehicles at 240 Hz is far too slow. Instead, each partially
filled `tank_liquid` uses the classic aerospace/rail **equivalent mechanical slosh model** (Abramson 1966, NASA SP-106
ch. 6; Dodge 2000 ch. 3; Ibrahim 2005):

1. **Mass partition (`m_liq = m_0 + m_1`):**
   Total liquid mass `m_liq = ρ V_liq` splits into a **rigidly moving mass** `m_0` (fixed at the static liquid CoM)
   and a **first-mode sloshing mass** `m_1` oscillating along tank longitudinal (`x`) and lateral (`z`) axes:
   ```text
   Modal frequency (rectangular / baffled span L_b, depth h):
       ω_s,x = √((π g_eff / L_b,x) · tanh(π h / L_b,x)),      ω_s,z = √((π g_eff / L_b,z) · tanh(π h / L_b,z))
   Sloshing mass ratio:
       m_1,x / m_liq = (8 / π³) · (L_b,x / h) · tanh(π h / L_b,x)      (capped smoothly for cylindrical/barrel tanks)
   ```
   Placing `N_baf` transverse baffle planes cuts effective span `L_b,x = L_x / (N_baf + 1)`, raising `ω_s,x`, shrinking
   slosh amplitude, and boosting damping ratio `ζ_baffle` from `~0.015` (unbaffled steel barrel — violent braking
   surge!) to `~0.18–0.35` (perforated baffles per ADR/RID 6.8).
   *As built* (`decisions.md` §684): a lying cylinder's sideways mode is worked from the potential flow (`Shape::Lying`), and the
   liquid's weight goes with each mode.
2. **2-DOF damped oscillator per tank (integrated analytically / semi-implicitly at 240 Hz):**
   For each axis `α ∈ {x, z}` with displacement `q_α` (bounded to tank half-span `±q_max` with soft wall impact
   damping when hitting bulkheads):
   ```text
   q̈_α + 2 ζ_α ω_s,α q̇_α + ω_s,α² q_α = −a_tank,α − g_eff · tilt_α
   ```
3. **Hand-off to `kn-physics`:**
   - **Static mass & inertia update:** As fuel burns, fills or leaks (thresholded at `Δm / m_body > 0.2%` or every
     10 steps when filling/draining), `kn-couple-machines` updates the fuel's mass, CoM and inertia carried by the parent rigid body
     via `World::set_body_payload` (the one hook for carried contents, [`consistency.md`](consistency.md) §2; `World::set_mass` stays for the body's own mass).
   - **Dynamic slosh reaction force & moment:** Each 240 Hz step, the oscillator reaction force
     `F_slosh,α = m_1,α (ω_s,α² q_α + 2 ζ_α ω_s,α q̇_α)` applies at the modal height `h_1` on the tank's rigid body
     via `World::apply_force` (with implicit velocity damping `2 ζ m_1 ω_s` when `m_1 / m_body > 0.15`, e.g., a
     half-full 95 m³ rail tank wagon carrying 40 t of sloshing diesel!).
   - **Flow-view visual (`§14.4a`):** Exposes exact free-surface height `h` and wave tilt `(θ_sx, θ_sy) = (q_x / L_eq, q_z / L_eq)`
     so translucent tanks show genuine liquid slosh directly from the solver state.

### 5.3 Time-skip advancement (`PLAN.md` §17.6a)

When the player sleeps or skips hours/days (`12.3`), `kn-storage` advances slow chemistry analytically over `Δt_skip`
(e.g., 60 s sub-chunks for solar/charger curves, exact exponential step for RC relaxation, self-discharge, sulphation,
calendar ageing, thermal cool-down to ambient and tank water condensation) without stepping `kn-physics` at 240 Hz.

---

## 6. Data layout, validation cases and edge cases

### 6.1 SoA data layout (`StorageBank`)

| Buffer | Contents | Bytes / unit |
| --- | --- | --- |
| `BatteryCellBank` | `(z, q_1, q_2, V_1, V_2, h, T, SoH_Q, SoH_R, s_sulf, c_react, R_short, bal_on)` | 104 B / cell |
| `BatteryPackBank` | `(cell_range, N_p, chem, V_pack, I_pack, bms_state, contactor_closed, I_chg_lim, I_dis_lim)` | 96 B / pack |
| `SupercapBank` | `(C_0, k_V, R_esr, R_leak, V_cell, T)` | 64 B / cell |
| `TankSloshBank` | `(V_liq, ρ, m_0, m_1x, m_1z, q_x, q̇_x, q_z, q̇_z, ω_sx, ω_sz, ζ_x, ζ_z, p_vap, T_liq, d_pickup)` | 144 B / tank |

*Memory footprint:* 1,000 vehicles (e.g., 100 PHEVs with 96S packs = 9,600 cells + 900 lead-acid 6S = 5,400 cells +
1,000 sloshing tanks) ≈ **1.8 MB total**.

### 6.2 Validation cases (tied into `docs/design/validation.md`)

| ID | Description | Reference / Standard | Stated tolerance | Tier |
| --- | --- | --- | --- | --- |
| **`DC-06`** | 12 V 100 Ah lead-acid at `50 A`: initial sag (`12.220 V`), Peukert runtime `75.71 min` (`63.10 Ah` effective) | `validation.md` §2.1; Linden & Reddy §23.3; Doerffel & Sharkh (2006) | `0.5%` terminal voltage; `2%` runtime | **Gate** |
| **`DC-07`** | Lead-acid temperature derating at `25 °C`, `0 °C` (`K_T = 1.30`, `76.9 Ah`), `−18 °C` (`50–55%` cap, `≥ 0.4 V` deeper sag) | `validation.md` §2.1; IEEE Std 485-2020 Table 1 | `±5%` capacity factor; monotonic `R_0` rise | **Gate** |
| **`MKR-01`** | 24-hour off-grid solar + 24 V 200 Ah LFP pack (`50% → 61.5%` SoC, `0.97 V` peak sag) | `validation.md` §4; IEC 61724-1 | `2%` Wh balance; `±1.5%` SoC; `1%` sag | **Gate** |
| **`MKR-05`** | Utility trailer 7 Ah AGM breakaway hold (`12.03 A` → `20.5 min ≥ 15 min`) | `validation.md` §4; 49 CFR §393.43(d); SAE J2632 | `1%` current; `5%` hold time | **Gate** |
| **`ST-01`** | 2-RC Thevenin pulse-discharge step & rest recovery (ZOH exactness at 240 Hz vs analytical exponential) | Plett (2015) vol. 1 ch. 2 | `0.05%` voltage trace across pulse & recovery | **CI** |
| **`ST-02`** | Lead-acid cold cranking (`EN 50342-1` / `SAE J537`, 760 CCA at `−18 °C`) & electrolyte freezing at `z = 0.05` (`−10 °C`) | EN 50342-1; SAE J537; Linden & Reddy §23.3 | Holds `≥ 7.2 V` at 30 s healthy; freezes & opens below `T_freeze(SG)` | **CI** |
| **`ST-03`** | Li-ion pack single bad cell (`−15%` capacity), BMS UV cut-off, passive balancing convergence & cold-charge lockout (`< 0 °C`) | Plett vol. 2; UN ECE R100 | Cuts off when weak cell hits `V_uv`; balancing narrows `ΔV` to `< 10 mV`; blocks `< 0 °C` charge | **CI** |
| **`ST-04`** | Thermal runaway propagation: nailed cell (`R_short = 5 mΩ`) heats past `150 °C` → propagates to neighbour without barrier, arrested with fire barrier | Hatchard et al. (2001) | Exact runaway trigger & arrest | **CI** |
| **`ST-05`** | Supercapacitor `C(V) = C_0 + k_V V` constant-current charge/discharge energy `∫ V I dt` & self-discharge | Zubieta & Bonert (2000) | `0.2%` voltage & energy vs analytical integral | **CI** |
| **`ST-06`** | Tank slosh natural frequency `ω_s` (rectangular & baffled), braking surge force on 50% full rail tank wagon & slope pick-up starvation | Abramson (NASA SP-106) ch. 6; Dodge (2000) | `1%` on `ω_s` & `m_1`; `3×` surge reduction with 3 baffles; exact starvation depth | **CI** |

**As built (decision §393, plan 1.19).** ST-06's barrel also rides a four-axle wagon on plan 1.14's rails
(`kn_stress::machines::tanker`), braked from 10 m/s by C3's air brake and block rigging: the braking surge is 9.23 kN
bare against 0.346 kN with three baffles (26.7×), and the held wagon rocks 11.5× harder bare.

### 6.3 Edge cases

- **Zero-SoC / deep over-discharge (`V_cell → 0`):** OCV rolls off smoothly below `z = 0.05` via a steep diode-like
  knee and `R_0` rises sharply rather than reversing polarity or jumping discontinuously; BMS opens contactor before
  cell reversal on Li-ion packs.
- **Empty (`f = 0`) and 100% full (`f = 1`) tanks:** `m_1 → 0` smoothly as `f → 0` or `f → 1` (a full sealed tank has
  no free surface and cannot slosh!), preventing division by zero in `tanh(π h / L_b) / h`.
- **Inverted vehicle (rollover):** Rollover vent valve seals to stop fuel pouring out; top-mounted/bottom-mounted
  pick-up starves immediately (`d_pickup < 0`) so an upside-down engine runs dry and stops within seconds.
- **Time-skip across cold night with flat lead-acid battery:** Analytical skip cools battery below `T_freeze(z)` and
  marks frozen electrolyte state deterministically.

---

## 7. References

- Abramson, H. N. (Ed.) (1966). *The Dynamic Behavior of Liquids in Moving Containers*. NASA SP-106.
- Bernardi, D., Pawlikowski, E., & Newman, J. (1985). A general energy balance for battery systems. *J. Electrochem. Soc.* 132(1), 5–12.
- Dodge, F. T. (2000). *The New "Dynamic Behavior of Liquids in Moving Containers"*. Southwest Research Institute.
- Doerffel, D., & Sharkh, S. A. (2006). A critical review of using the Peukert equation for determining the remaining capacity of lead-acid and lithium-ion batteries. *J. Power Sources* 155(2), 395–400.
- EN 50342-1:2015 & SAE J537. *Lead-acid starter batteries — General requirements and methods of test*.
- Hatchard, T. D., MacNeil, D. D., Basu, A., & Dahn, J. R. (2001). Thermal model of cylindrical and prismatic lithium-ion cells. *J. Electrochem. Soc.* 148(7), A755–A761.
- Ibrahim, R. A. (2005). *Liquid Sloshing Dynamics: Theory and Applications*. Cambridge University Press.
- IEEE Std 485-2020. *IEEE Recommended Practice for Sizing Lead-Acid Batteries for Stationary Applications*.
- Linden, D., & Reddy, T. B. (2002). *Handbook of Batteries*, 3rd ed. McGraw-Hill. ISBN `978-0-07-135978-8`.
- Manwell, J. F., & McGowan, J. G. (1993). Lead acid battery storage model for hybrid energy systems. *Solar Energy* 50(5), 399–405.
- Plett, G. L. (2015). *Battery Management Systems, Vol. 1: Battery Modeling; Vol. 2: Equivalent-Circuit Methods*. Artech House. ISBN `978-1-63081-023-8`.
- Schmalstieg, J., Käbitz, S., Ecker, M., & Sauer, D. U. (2014). A holistic aging model for Li(NiMnCo)O₂ based 18650 lithium-ion batteries. *J. Power Sources* 257, 325–334.
- UN ECE Regulation No. 100. *Uniform provisions concerning the approval of vehicles with regard to specific requirements for the electric power train*.
- Wang, J., Liu, P., Hicks-Garner, J., et al. (2011). Cycle-life model for graphite-LiFePO₄ cells. *J. Power Sources* 196(8), 3942–3948.
- Zubieta, L., & Bonert, R. (2000). Characterization of double-layer capacitors for power electronics applications. *IEEE Trans. Ind. Appl.* 36(1), 199–205.
