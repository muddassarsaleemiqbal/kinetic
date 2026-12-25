# Combustion engines design

Detailed physical specification for Kinetic's internal combustion engine core (`kn-engine`, Phase 1e; plan sections 5.5,
17.6, 17.6a, 18.1a, 21.2a, 22.1, 23 and 24; catalogue [`docs/catalogue/engines.md`](../catalogue/engines.md)).

See [`machines.md`](machines.md) for the master machines architecture, Featherstone shaft and `kn-net` coupling
pipeline, two-layer UI contract, monster scenes and budgets, determinism rules, crate layers and lab benches.

**Clean-room rule:** Every equation, correlation and reference constant below comes from published internal combustion
engineering literature and international standards (Heywood, Guzzella & Onder, Watson & Janota, Chen & Flynn, Woschni,
Douaud & Eyzat, Konstandopoulos, SAE J1349, ISO 1585, ISO 5011, ISO 8528-5). Nothing is derived from any other game.

---

## 1. Architecture choice: mean-value air path + event-resolved per-cylinder cycle

Plan §5.5, §17.6, §17.6a, §21.2a and §22.1 require a piston engine family spanning `0.05 L` single-cylinder utility
engines up to `65 L` V16 locomotive and `38.8 L` V12 generator diesels, running at 240 Hz (`Δt = 4.167 ms`) with
sub-millisecond cost at 1,000 engines on one grid, while still producing crank-angle-resolved firing pulses (sound,
mount rocking, cutaway piston/valve motion, exhaust stack pulses) and per-cylinder misfire/knock/cold-start behaviour.

Comparing the three established engine-modelling approaches:

| Criterion | Lookup torque curve | Single-zone cycle at every `1°` of crank angle | MVEM + pre-normalised pulse kernel (first version) | **MVEM + event-resolved per-cylinder cycle** (chosen) |
| --- | --- | --- | --- | --- |
| Physical fidelity across 0.05–65 L parametric engines | Poor: cannot scale bore heat loss, turbo lag, knock or smoke | High | High for the mean engine, but cylinders differ only by a health factor; cold start and knock from one mean state | **High:** each cylinder's own trapped mass, compression temperature, ignition delay, IMEP and knock; the MVEM air path, turbo, EGR, friction, smoke and exact 1st-law balance |
| Meets the fidelity contract ("per-cylinder cycle model at crank angle") | No | Yes | **No** | **Yes** |
| Crank-angle firing pulses, misfires, mount rock & cutaway | None (must be faked) | Native | Waveform scaled by mean IMEP | **Native:** each cylinder's computed cycle drives the crank-angle torque kernel for the next 720° |
| Engine-model cost a 240 Hz step, M4 (estimate, `prevalidate-machines.md` §1.2) | ~0.1 µs | 8–19 µs (pickup I4) to 48–113 µs (petrol V8 at 6,000 rpm): **~8× an MVEM** | 0.5–3.7 µs (MVEM 0.6–1.5 µs plus kernel) | **1.1–2.7 µs** (pickup I4) to 6.9–16 µs (V8 at 6,000 rpm): **~2× an MVEM** |
| Stability at 240 Hz across stalls & idle | Trivial | Stiff gas-exchange acoustics | Unconditionally stable | **Unconditionally stable** via semi-implicit manifold, turbo & thermal updates; the cycle is integrated once per event |

**The engine model is under 10 % of what an engine costs** (pre-validation 2026-12-12). The first table's ~1.2 µs was the
MVEM's arithmetic only, and its "80–250 µs" for a crank-angle model was high. What an engine brings in total — its
shaft links, driveline rows, ports and its fuel, coolant, oil and heat networks — is in `machines.md` §5.

**Decision (revised by the pre-validation, 2026-12-12):** A **parametric Mean-Value Engine Model (MVEM)** (Hendricks &
Sorenson 1990; Guzzella & Onder 2010) for the air path, paired with an **event-resolved per-cylinder cycle model** that
drives an exact crank-angle torque and exhaust-pulse kernel. The first version's pre-normalised single-cylinder waveform
does not meet the signed fidelity contract, which asks for a "per-cylinder cycle model at crank angle":
- The **MVEM core** computes air path, boost (with a compressor plenum volume as a state, for surge), EGR, fuel
  metering, Chen–Flynn friction, smoke composition and DPF loading once per 240 Hz step. These are properly
  mean-value.
- The **event-resolved cycle** runs at each cylinder's intake-valve close and integrates that cylinder's closed cycle
  in one go, from its own trapped mass, temperature and residuals: compression with blow-by and Woschni wall heat, an
  ignition-delay integral, Wiebe heat release, and expansion to exhaust-valve open. It uses tabulated angles (no
  trigonometry): **at least 24 points on compression, graded toward TDC**, because 16 points read the compression
  temperature 13 K low at −20 °C and the cold start turns on it. Its results are that cylinder's IMEP, peak pressure,
  knock integral and exhaust enthalpy, which feed the MVEM's exhaust path and the kernel. Misfire, glow-plug and
  cold-cylinder behaviour come from physics, cylinder by cylinder. At LOD1 it falls back to the MVEM's mean cycle.
- Cylinder events are detected on the **committed** crank angle, never the predicted one, so they are a function of
  state.
- The **crank-angle kernel** distributes each cylinder's firing pulse and slider-crank reciprocating inertia at its true
  crank phase `θ_k`, supplying: (1) zero-mean torque ripple and 3D reaction moment onto the engine's resilient mounts
  (§21.2a), (2) per-cylinder misfire/deactivation cadence, (3) exact piston/rod/cam/valve angles for the cutaway view
  (§14.4a), and (4) firing-order pressure pulses for sound synthesis (§22.1) and exhaust rain-cap chatter.
- **Modular separation (§18.1a):** `engine_piston` is the core (block, heads, crank, rods, pistons, valvetrain, internal
  oil pump). Air filter, throttle/carburettor, intake manifold, turbocharger/supercharger, charge-air cooler, EGR
  valve/cooler, fuel pumps/injectors, ignition, exhaust manifold/pipe/silencer, aftertreatment, starter, starting aids,
  radiator, water pump, thermostat and fan are **separate modular elements** coupled through explicit gas, liquid, heat,
  electrical and mechanical ports. An engine missing its radiator overheats; one missing its air filter ingests dust
  and wears its rings.
- **The gas path stays inside `kn-engine`** (pre-validation 2026-12-12): the placed air filter, turbo, intercooler,
  throttle, EGR valve, manifolds and exhaust parts are **compiled** into a fixed-topology semi-implicit MVEM whose
  parameters come from those parts. It is not lowered into a general `kn-net` compressible-gas network, which would be
  the largest hidden cost of an engine. Removing or changing a part recompiles the path, so nothing is implied.
  Coolant, oil and heat stay in `kn-net` (§5) on a 60 Hz or slower clock.

---

## 2. Geometry, gas path and turbocharging

### 2.1 Parametric geometry & limits

From `docs/catalogue/engines.md`, every piston engine is parameterised by cylinder count `N_cyl ∈ [1, 16]`, layout
(`Inline`, `V(bank_angle)`, `Flat`, `Radial(rows)`), bore `B ∈ [40, 200] mm`, stroke `S ∈ [40, 230] mm` (`S/B ∈ [0.7, 1.4]`),
connecting-rod length `L_rod`, compression ratio `r_c ∈ [7, 23]`, stroke cycle `n_R ∈ {1, 2}` (two-stroke / four-stroke),
ignition mode (`Spark`, `Compression`), valve count per cylinder (`2..4`) and fuel specification `(LHV, AFR_s, RON/CN, ρ_f)`.

```text
Swept volume per cylinder:   V_d    = (π / 4) · B² · S
Total displacement:          V_disp = N_cyl · V_d
Clearance volume:            V_c    = V_d / (r_c − 1)
Mean piston speed:           S̄_p    = 2 · S · |ω| / (2π) = S · |ω| / π     (ω in rad/s)
Piston area / wall area:     A_p    = (π / 4) · B²,   A_cyl(θ) = 2 A_p + π B · x_p(θ)
```

Even firing intervals `φ_fire,k` are generated from layout and bank angle, on pins split as the real cranks' are (30° in a
90° V6, 18° in a 90° V10), a boxer's opposite pistons on throws of their own; a V-twin on one throw fires unevenly, by its
bank angle, and has the cadence and the shake that go with it.

### 2.2 Intake air path, air filter, throttle and manifold dynamics

Air flows sequentially through placed gas-path modules: ambient air → `air_filter` → (optional `turbocharger` compressor
→ `heat_exchanger_finned` charge-air cooler) → `throttle_body` (or `carburettor`) → `intake_manifold` (mixing with
optional cooled EGR) → cylinder intake valves.

1. **Air filter restriction (ISO 5011):**
   ```text
   Δp_filt = (k_clean + k_dust · (m_dust / m_dust,cap)²) · (ρ_0 / ρ_amb) · (ṁ_a / A_media)^1.75
   ```
   A wet or snow-packed element multiplies `k_clean` by `3–12×` (built: `kn_couple_weather::WetFilter`, `docs/decisions.md` §698). Dust ingress past a torn/missing filter (`1 − η_filt`)
   accumulates abrasive wear on cylinder rings and turbo compressor blades.

2. **Throttle body & compressible orifice flow (Heywood 2018, Appendix C):**
   For upstream `(p_u, T_u)`, downstream `p_d`, effective open area `A_eff(α_thr) = C_d A_max (1 − cos α_thr) + A_idle`
   and pressure ratio `Π = clamp(p_d / p_u, 0, 1)`:
   ```text
   ṁ_thr = (p_u · A_eff / √(R_a T_u)) · Ψ(Π, γ)
   Ψ(Π, γ) = √(2γ / (γ − 1) · (Π^(2/γ) − Π^((γ+1)/γ)))   if Π > Π_crit = (2/(γ+1))^(γ/(γ−1))
           = √(γ · (2/(γ+1))^((γ+1)/(γ−1)))              if Π ≤ Π_crit  (choked)
   ```
   With a smooth `C¹` transition across `Π → 1` (`Δp_knee = 100 Pa`) so `∂ṁ/∂p` remains bounded at zero flow.

3. **Intake manifold filling-and-emptying (Guzzella & Onder 2010, §2.3):**
   State variables are manifold pressure `p_m`, temperature `T_m` and trapped EGR mass fraction `x_egr`:
   ```text
   ṁ_cyl = η_v(ω, p_m, T_m, p_exh, φ_vct) · (p_m · V_disp / (R_m · T_m)) · (max(ω, 0) / (2π n_R))
   dp_m/dt = (R_m T_m / V_m) · (ṁ_in + ṁ_egr − ṁ_cyl)
   d(m_m c_v T_m)/dt = ṁ_in c_p T_in + ṁ_egr c_p T_egr − ṁ_cyl c_p T_m − h_m A_m (T_m − T_wall)
   dx_egr/dt = (ṁ_egr − x_egr · (ṁ_in + ṁ_egr)) / max(m_m, m_floor)
   ```
   Volumetric efficiency `η_v` combines runner Helmholtz resonance (tuned to runner length `L_run` and bore `D_run`),
   residual-gas backflow `(r_c − (p_exh / p_m)^(1/γ)) / (r_c − 1)`, intake-valve Mach choking at high `S̄_p`, and variable
   cam timing `φ_vct` (Heywood §6.2). Because `τ_m = V_m / (η_v V_disp ω / (2π n_R))` can be `< 10 ms` on small high-rev
   engines, `(p_m, T_m)` is integrated by a **semi-implicit linearly implicit Euler step** (`Δp_m = Δt · rhs / (1 − Δt · ∂rhs/∂p_m)`),
   guaranteeing unconditional stability at 240 Hz across all engine sizes.
   **As built** (decision §781): `kn_engine::air::runners` works the filling out from the runner, the valves and the cam when the engine is built.

4. **Cooled EGR loop:**
   Driven by `p_exh − p_m` across the `valve_line` (EGR valve) orifice `A_egr(u_egr)` through the `heat_exchanger_liquid`
   EGR cooler (`ε`-NTU to coolant network, fouling with soot). High EGR dilutes charge oxygen `Y_O2 = 0.232 (1 − x_egr)`,
   lowering peak combustion temperature (reducing NOx and knock propensity) while limiting available fresh air if the
   valve sticks open.
   **As built** (decision §1166): `kn_engine::engine::Recirculator`, its valve, its cooler and what soots them up.

### 2.3 Turbocharger, intercooler and supercharger

1. **Compressor map (Jensen et al. 1991; Moraal & Kolmanovsky 1999; Guzzella & Onder §2.6):**
   All turbochargers scale by **geometric similarity** from non-dimensional wheel parameters (inducer/exducer diameters
   `D_1c, D_2c`, trim, reference map shape) so stretching wheel diameter in 1 mm steps (`engines.md`) produces a
   physically consistent compressor map without hand-authored tables:
   ```text
   Corrected flow:      ṁ_c,corr = ṁ_c · √(T_1 / T_ref) / (p_1 / p_ref)
   Flow coefficient:    Φ_c = ṁ_c / (ρ_1 · (π/4) D_2c² · U_c),      U_c = ω_tc · D_2c / 2
   Tip Mach number:     M_c = U_c / √(γ R_a T_1)
   Head coefficient:    Ψ_c(Φ_c, M_c) = c_p T_1 (Π_c^((γ−1)/γ) − 1) / (½ U_c²)
   ```
   The non-dimensional head curve `Ψ_c(Φ_c, M_c)` is a smooth rational/polynomial fit bounded by:
   - **Surge line** `Φ_surge(M_c)`: when `Φ_c < Φ_surge` (e.g., sudden throttle close on a petrol engine without a
     blow-off valve, or oversized turbo on a lugging diesel), the compressor enters a Greitzer (1976) surge limit-cycle
     (`f_surge ≈ 5–15 Hz`), reversing flow pulses, exciting audible flutter in §22.1 and imposing cyclic thrust-bearing
     wear.
   - **Choke line** `Φ_choke(M_c)`: efficiency `η_c` drops steeply as flow approaches sonic inducer velocity, capping
     peak air mass flow.
   - **Compressor outlet temperature & power:**
     ```text
     T_2c = T_1 · (1 + (Π_c^((γ−1)/γ) − 1) / η_c)
     P_c  = ṁ_c · c_p,a · (T_2c − T_1)
     ```

2. **Charge-air cooler (intercooler):**
   Air-to-air or air-to-liquid `heat_exchanger_finned`, a `kn-net-heat` element using the cross-flow `ε`-NTU law (`validation.md` `THM-01`,
   Incropera & DeWitt eq. 11.32), with its air-side flow from vehicle ram speed + cooling fan computed by `kn-aero-duct` (`air-water-aero.md` §5):
   ```text
   T_ic = T_2c − ε_ic · (T_2c − T_sink),      Δp_ic = k_ic · ṁ_c² / (2 ρ_2c)
   ```

3. **Turbine map, wastegate and variable-geometry turbine (VGT):**
   Exhaust manifold pressure `p_3` and temperature `T_3` satisfy exhaust-plenum filling-and-emptying with total flow
   `ṁ_exh = ṁ_cyl + ṁ_f − ṁ_egr`. Turbine effective flow area `A_t(u_vgt)` (scaled by turbine housing `A/R` and vane
   position `u_vgt ∈ [0, 1]`) plus optional wastegate bypass area `A_wg(u_wg)` passes gas to back-pressure `p_4`
   (aftertreatment + silencer + tailpipe):
   ```text
   ṁ_t = (p_3 · A_t(u_vgt) / √(R_e T_3)) · Ψ_t(p_4 / p_3, γ_e)
   η_t = η_t,max · max(0, 1 − ((u_bsr − u_bsr,opt) / u_bsr,opt)²),    u_bsr = (ω_tc D_2t / 2) / √(2 c_p,e T_3 (1 − Π_t^((1−γ_e)/γ_e)))
   P_t = ṁ_t · c_p,e · T_3 · η_t · (1 − (p_4 / p_3)^((γ_e − 1) / γ_e))
   ```

4. **Turbocharger rotor lag & bearings:**
   ```text
   J_tc · ω_tc · dω_tc/dt = P_t − P_c − τ_bear(ω_tc, μ_oil, p_oil) · ω_tc
   ```
   Integrated semi-implicitly at 240 Hz (clamped to `ω_tc ≥ 0`; wheel burst above `ω_burst` overspeed limit). Loss of
   oil pressure from the lubrication network (`p_oil < 0.5 bar`) ramps `τ_bear` by `50–200×` and accumulates bearing
   damage leading to seizure within seconds; hot shutdown without cooldown cokes oil in non-water-cooled centre housings.

5. **Supercharger (`supercharger`):**
   Positive-displacement (Roots/twin-screw: `ṁ_sc = η_v,sc ρ_1 V_sc ω_sc / (2π)` with bypass flap) or centrifugal
   (same compressor similarity map driven mechanically off `M-BELT` at pulley ratio `i_sc`), coupling drive torque
   `τ_sc = P_sc / (ω_sc η_m)` directly onto its belt pulley joint.
   **As built (`decisions.md` §625):** `Blower`, its torque taken off the crank.

---

## 3. Fuel injection, combustion, knock and governing

### 3.1 Fuel delivery & mixture formation

Fuel reaches the engine strictly through the placed `kn-net-fluid` fuel network (tank → lift pump → filter/water
separator → high-pressure `injection_pump` → rail → `fuel_injectors`, or float-bowl `carburettor`).
- **Common rail pressure dynamics:**
  ```text
  dp_rail/dt = (β_fuel / V_rail) · (Q_pump(ω, u_imv) − Q_inj − Q_leak − Q_prv)
  ```
  Each injector delivers `m_f,cyl = C_d,inj A_inj √(2 ρ_f (p_rail − p_cyl)) · t_inj` (capped by physical rail pressure).
  Air entrained in the fuel line lowers effective `β_fuel` and starves injection until bled; a clogged filter drops
  feed pressure below cavitation threshold and derates power.
- **Equivalence ratio:**
  ```text
  ṁ_a,fresh = (1 − x_egr) · ṁ_cyl,       λ = ṁ_a,fresh / (ṁ_f · AFR_s),       φ = 1 / λ
  ```

### 3.2 Combustion efficiency, indicated work and bore-scaled heat loss

1. **Ignition & burn phasing (Wiebe function; Heywood §10.2–10.4):**
   - *Diesel (CI):* Ignition delay is an Arrhenius law in each cylinder's end-of-compression `T_comp`, `p_comp`,
     cetane number `CN`, and glow-plug/grid-heater surface assist `ΔT_aid`, integrated along the cylinder's own cycle:
     ```text
     τ_id = A_ci · (p_comp / p_0)^(-n_ci) · exp(E_a / (R_u T_comp,eff)) · f_CN(CN)
     ```
     Cold cylinder walls or low compression ratio lengthen `τ_id` until combustion shifts past TDC (white smoke, harsh
     diesel knock) or fails to auto-ignite (no-start).
     **The cold law must be fitted to cold-start data** (pre-validation 2026-12-12). Hardenberg & Hase (1979) was
     fitted on warm engines; its apparent activation energy, `618,840/(CN + 25)` (Heywood eq. 10.37, reproduced from
     memory; verify), is about 8 kJ/mol, almost temperature-blind at 600–650 K: with it the prototype engine started at
     −20 °C without glow plugs, every cylinder firing. A Wolfer-type law (Wolfer 1938, `τ = 0.44 p^-1.19 exp(4650/T)`
     ms, from memory; verify) has about 39 kJ/mol; with the spray's evaporative cooling (about 40 K for 30 mg) the
     prototype did not start at −20 °C without glow plugs (43 of 47 events fired), started in 1.8 s with them, and did
     not start at −30 °C without them. The correlation decides the start/no-start boundary, which players notice, so
     `E_a` and `A_ci` are fitted to published cold-start data before 1e.4.
   - *Petrol (SI):* Spark timing `θ_ign` (from ECU or mechanical magneto/distributor advance) plus flame development
     angle `Δθ_d(λ, x_egr, ω)` sets 50% burn angle `θ_50`. Missing spark energy (fouled/wide-gap plug, dead coil, wet
     leads) sets that cylinder's combustion efficiency to zero (misfire).

2. **Spark knock (Douaud & Eyzat 1978, SAE 780080; Livengood & Wu 1955):**
   For SI cylinders, unburnt end-gas state `(p_u(θ), T_u(θ))` is evaluated along an isentropic compression from IVC to
   peak pressure over a 6-point Gauss–Legendre quadrature of the burn interval:
   ```text
   I_knock = ∫ (1 / (ω · τ_id,si(p_u, T_u, RON))) dθ,     τ_id,si = 0.01768 · (RON / 100)^3.402 · p_u^(-1.7) · exp(3800 / T_u)
   ```
   (`p_u` in atm, `T_u` in K). When `I_knock > 1.0`, knock intensity `K_I = (I_knock − 1)` raises wall heat flux (Woschni
   multiplier `1 + 0.6 K_I`), excites the knock sensor output (`E-CONN`), emits audible metallic ping in §22.1, and
   accumulates piston/ring-land damage above `K_I > 0.5`.

3. **Indicated efficiency & bore-scaled Woschni heat loss (Heywood §§5.4, 12.4; Woschni 1967):**
   The gross indicated thermal efficiency combines ideal fuel-air cycle efficiency `η_fa(r_c, λ)`, combustion completeness
   `η_c(λ, T_comp)`, phasing efficiency `η_θ(θ_50)` and cylinder wall heat loss fraction `f_ht`:
   ```text
   η_ig = η_fa(r_c, λ) · η_c(λ, T_comp) · η_θ(θ_50) · (1 − f_ht)
   f_ht = f_ht,0 · (B_ref / B)^0.85 · (S̄_p,ref / max(S̄_p, 1.5))^0.25 · ((T_g,avg − T_wall) / ΔT_ref)
   ```
   *Physical scaling check:* Because surface-to-volume scales as `4/B` and Woschni's convective coefficient scales as
   `B^(-0.2)`, fractional heat loss scales near `B^(-0.85)` to `B^(-1.0)` (Heywood §12.4). A 50 mm garden engine rejects
   far more heat per kJ of fuel (`η_b ≈ 22–26%`) than an 84 mm pickup diesel (`η_b ≈ 39–41%`) or a 170 mm genset V12
   (`η_b ≈ 43–45%`) — emerging directly from `B` and `S` with zero per-engine tuning.

4. **First-law energy partition (exact conservation for `MECH-05`):**
   Every watt of fuel chemical power `Q̇_f = ṁ_f · LHV` is accounted for explicitly:
   ```text
   P_ig        = η_ig · Q̇_f                                  (gross indicated power)
   P_pump      = (p_m − p_exh) · V_disp · ω / (2π n_R)       (gas-exchange pumping power)
   P_fric      = FMEP · V_disp · |ω| / (2π n_R)              (friction power → split to oil & coolant)
   P_b         = P_ig + P_pump − P_fric                      (net brake power at crankshaft)
   Q̇_unburnt   = (1 − η_c) · Q̇_f                             (unburnt HC / CO chemical enthalpy in exhaust)
   Q̇_wall      = f_ht · η_c · Q̇_f                            (in-cylinder wall heat → split to coolant & head/oil)
   Q̇_exhaust   = Q̇_f − P_b − Q̇_wall − P_fric,wall − Q̇_unburnt − Q̇_amb
   ```
   The exhaust temperature `T_3` follows directly from `Q̇_exhaust = ṁ_exh · c_p,e · (T_3 − T_in)` (with `T_3` clamped to
   physical adiabatic flame limits), guaranteeing `P_b + Q̇_coolant + Q̇_oil + Q̇_exhaust + Q̇_amb + Q̇_unburnt = Q̇_f` to
   within `< 0.1%` (strictly inside `MECH-05`'s 1% tolerance).

### 3.3 Friction (Chen–Flynn) and mechanical losses

Using Chen & Flynn (1965, SAE 650733) extended with a cold-oil Stribeck/viscosity factor (Shayler et al. 2005) and oil
pressure starvation seizure:
```text
FMEP_base = C_0 + C_p · p_max + C_v1 · S̄_p + C_v2 · S̄_p²
FMEP      = FMEP_base · (μ_oil(T_oil) / μ_ref)^0.30 · f_stribeck(S̄_p) + FMEP_seize(wear_bear, p_oil)
```
Representative defaults (SI units converted from bar; `1 bar = 10⁵ Pa`):
- `C_0 = 0.45 bar` (petrol) / `0.65 bar` (diesel); `C_p = 0.005`; `C_v1 = 0.09 bar·s/m`; `C_v2 = 0.0009 bar·s²/m²`.
- At `−20 °C` cold soak, oil viscosities come from **ASTM D341 (Walther) fits to each real grade**, not one number.
  The first version's `μ_oil ≈ 1.8 Pa·s` for 15W-40 is closer to a 5W oil: SAE J300's cranking limit for a 15W oil is
  about 7 Pa·s at −20 °C (reproduced from memory in the pre-validation; verify against J300). The cold-friction factor
  `(μ/μ_ref)^0.30` is then about **6–7×**, not 4.5×, plus the Stribeck boundary boost (`~1.3×`), so glow plugs, block
  heaters, oil grade and high-CCA batteries matter genuinely.
- **Stalls & over-rev:** Below minimum self-sustaining speed (`ω_stall ≈ 30–50 rad/s`, ~300–480 rpm depending on
  flywheel inertia `J_fw` and `N_cyl`), combustion pulse work fails to overcome compression + FMEP and the engine
  stalls to `ω = 0` via the solver's bounded static-friction row (`τ_static ≈ 1.4 · τ_fric,0`). As in a real diesel,
  the crank may rock back on compression as it stops (the cold-start reference shows it), by less than one
  compression interval, with no sustained reverse rotation. Above valvetrain
  float speed `ω_float` (derived from valve mass & spring stiffness), intake/exhaust valves fail to close cleanly,
  killing volumetric efficiency and risking piston-to-valve impact damage.

### 3.4 Crank-angle-resolved torque pulses & engine mounts

At each 240 Hz step (`Δt = 1/240 s`), the crankshaft advances from `θ₀` to `θ₁ = θ₀ + ω Δt`:
1. **Per-cylinder torque ripple:** Each cylinder `k` contributes its **own computed cycle's** gas-pressure torque
   `τ_gas,k(θ_k)` from the event-resolved model (§1), plus exact slider-crank reciprocating inertia torque (Heywood
   §2.2):
   ```text
   τ_recip,k(θ_k) = −m_recip · r² · ω² · (sin θ_k + (r / (2 L_rod)) sin 2θ_k) · (cos θ_k + (r / L_rod) cos 2θ_k)
   τ_crank(θ)     = Σ_k [ τ_gas,k(θ_k) + τ_recip,k(θ_k) ] − τ_fric(ω)
   ```
   A misfiring or deactivated cylinder simply has no combustion in its cycle. The torque the shaft receives over a step
   is the **angle average** over the step's predicted interval `[θ₀, θ₁]`:
   ```text
   τ_step = (1 / Δθ) ∫_{θ₀}^{θ₁} τ_crank(θ) dθ,      Δθ = θ₁ − θ₀
   ```
   (The first version wrote `(1/Δt) ∫ … dθ`, which is a torque times a speed.) The angle average is exact in work at
   every speed, so there is no speed threshold: the first version's "up to ~1,800 rpm resolves every firing stroke" is
   dropped. The cylinders are committed along the actual interval after the solve. The **audio thread** reads the
   continuous `(ω, IMEP_k, p_max, θ_crank, λ)` state at 48 kHz to synthesise exact firing harmonics up to 9,000+ rpm
   (§22.1).
2. **Engine mounts (`M-MOUNT`):** The engine block body hangs from the vehicle frame on placed resilient mounts
   (typically 3–4 rubber/hydraulic isolators), modelled as compliant 6-DOF spring-damper joints with snubber limits.
   **Built** (`docs/decisions.md` §126, §524): `World::add_mounting` hangs a body on its placed `Mount`s by one bushing
   joint at their elastic centre whose force is each mount's own, its snubber met at its own travel
   (`kn-articulation` `mounts.rs`); `kn_couple_machines::EngineBlock` puts the pistons' forces and couples on the block.
   Equal-and-opposite crankshaft reaction torque `−τ_crank` + primary/secondary unbalanced inertial
   forces/couples (computed from the true crank-throw phasing, e.g., inline-4 second-order vertical shaking force
   `4 m_recip r (r/L) ω² cos 2θ` unless balance shafts are fitted) apply directly to the engine block body, producing
   authentic cold-start shudder, throttle-blip roll rock and genset block-load kick (§21.2a).

### 3.4a Engine brakes (`engine::Slowing`, `docs/decisions.md` §1021)

A flap in the exhaust dams the manifold up to what its relief valve holds, so the pistons pump against it: `Δp V_d / 4π` of torque. Compression
release opens an exhaust valve a little near the top of compression, so the work of squeezing each charge isn't given back. Both
work with the fuel cut, on the cycle and the air path above. On the 4.5 l four at 2 200 rpm: 18 kW of friction, 46 kW with
the flap, 53 kW with the valves.

### 3.4b Ignition and false air (`engine::Lighting`, `docs/decisions.md` §1024)

A gap of `d` mm in a charge at `p` bar and `T` K needs `4.3 + 136 p/T + 324 p d/T` kV (Pashley, Stone & Roberts, SAE 2000-01-0245). The source has
`V₀ / (1 + Z G)`, `G` what soot and damp let away. A plug's nose keeps itself clean above 450 °C and lights the charge by itself
above 950. Air let in behind the throttle gets no fuel from a jet, and up to a quarter more from an ECU; the charge no longer lights
past λ 1.45.

### 3.5 Governors & ISO 8528-5 genset control

Fuel rack / injection quantity `u_fuel ∈ [0, 1]` comes strictly from either a mechanical flyweight governor (inside
`injection_pump`), a driver pedal / hand throttle (via min-max governor), or a placed `controller` / `power_controller`
ECU running a governor law. **As built** (decision §1168): `Governor::mechanical` is the flyweights.

**The governor's speed and the fuel's delay are real** (pre-validation 2026-12-12):
- The governor reads a **tooth-period speed sensor averaged per firing event** (a tone ring, as §17.6a requires), not
  the joint's raw rate. With crank-angle ripple at 240 Hz, a raw rate would modulate fuel at the aliased firing
  frequency.
- Fuel injected before this step makes this step's torque. The fuel path carries its **delay as state**: half a firing
  interval plus combustion plus actuator, in a FIFO with fractional interpolation (rounding to whole steps cost under
  0.1 percentage points of dip in the prototype). The injection decision reads the joint state at the step start.
- **Droop / Isochronous PID governor:**
  ```text
  ω_ref,eff = ω_set · (1 − R_droop · (P_est / P_rated))        (R_droop = 0 for isochronous; 0.03–0.05 for parallel droop)
  e(t)      = ω_ref,eff − ω
  u_gov     = clamp(u_ff + K_p · e + K_i · ∫ e dt + K_d · de_f/dt, 0, u_smoke_max(p_m, T_m))
  ```
  With anti-windup clamping and **smoke-limiter ceiling** `u_smoke_max` enforcing a minimum boost-dependent `λ_lim`
  (e.g., `λ_lim = 1.15–1.30` on modern ECUs, looser `1.00–1.10` on mechanical pumps or tuned limiters — creating the
  exact transient black-smoke puff of §21.2a during turbo lag!).
- **ISO 8528-5 Class G2/G3 pole placement:** Following `docs/decisions.md` #6 and Kundur §9.1.1, default generator
  governor gains are computed from total shaft inertia `J_tot = J_eng + J_fw + J_gen`, torque-to-fuel gain `K_eng`,
  and combustion+turbo transport lag `τ_eng`:
  - Class G2: `0 → 60%` step frequency dip `≤ 10%`, recovery into the related band `α_f = 2 %` within `≤ 5 s`, then
    the steady-state band `β_f` (`±1.5 %`); `100% → 0%` rejection overshoot `≤ +12%`.
  - Class G3: `0 → 60%` dip `≤ 7%`, recovery into `α_f = 2 %` within `≤ 3 s`, then `β_f` (`±0.5 %`); rejection
    `≤ +10%`.
  - (Class limits verified, `docs/research/verified-reference-data-A.md` rows 12–13; the bands are stated once in
    `validation.md` MECH-06.)
- **Load acceptance is limited by BMEP** (ISO 8528-5's guide values, Fig. 6, reproduced from memory; verify): roughly
  100 % in one step below 8 bar BMEP, about 35–45 % at 19 bar. In the prototype a 250 kVA, 19 bar set (`H` = 0.30 s)
  taking 100 % in one step dipped **25 %** (black smoke, a deep dip, every class failed), and in two steps it passed
  G2. That is real behaviour, and the game shows it rather than hiding it. Its 240 Hz dips matched a 24 kHz reference
  within 0.13 percentage points; at 60 Hz (LOD1) they were about 0.3 points deeper, so an instrumented set stays at
  240 Hz, and acceptance tests do not sit within 0.5 points of a class boundary.

---

## 4. Exhaust composition, smoke and aftertreatment (feeding §21.2a)

Every engine outputs an `ExhaustState` struct every 240 Hz step, propagated through `exhaust_manifold` → `turbocharger`
→ `aftertreatment` → `silencer` → `exhaust_pipe` to the tailpipe emitter (and exhaust leaks at damaged gaskets/flanges):

| Exhaust species / signal | Physical origin in `kn-engine` | Visual & audio effect (§21.2a, §22.1) |
| --- | --- | --- |
| **Black smoke (soot, `ṁ_soot`)** | Diesel fuel-rich transient / clogged air filter / worn injector / turned-up smoke limiter: `ṁ_soot,raw = ṁ_f · k_s · max(0, λ_smoke − λ)² / max(λ, 0.35)² + ṁ_soot,wear` (Hiroyasu & Kadota 1976 reduced form; `λ_smoke ≈ 1.40`) | Dense dark-grey/black volumetric plume peaking during turbo lag on block load, hill pull or dig-in; clears smoothly as boost builds; darkens pipe tip & rear bodywork over hours |
| **White smoke (unburnt fuel + condensation + steam, `ṁ_white`)** | (a) Cold-start incomplete combustion `(1 − η_c,cold) ṁ_f`; (b) combustion water `ṁ_H2O = 1.17 ṁ_f` (petrol 1.21) condensing when plume cools below ambient dew point; (c) coolant leak from failed head gasket (`ṁ_cool,leak`) | Acrid white/grey cold-start haze clearing as cylinders warm; winter condensation plume proportional to ambient cold/RH; persistent thick sweet steam on blown head gasket |
| **Blue smoke (burnt oil, `ṁ_oil`)** | Ring blow-by (`wear_rings`), valve-stem seal leakage on high-vacuum overrun (`p_m < 0.4 bar`), or failing turbo oil seal | Bluish-grey oil haze on acceleration or overrun |
| **Gas velocity, temp & pulse (`v_exit`, `T_exit`, `Δp_pulse`)** | `v_exit = ṁ_exh / (ρ_exit A_pipe)` with firing-order pulse amplitude `Δp_pulse` | Lazy pulsing puffs & rain-cap chatter at idle; fast hot clear jet with heat shimmer at full load; glowing red manifold/turbine above `~600 °C` (§14.4a) |

**As built (`decisions.md` §739):** `kn_engine::exhaust::{Mouth, Steam, RainCap}` and `Emissions::water`.

**Aftertreatment (`aftertreatment` — DOC, DPF, SCR; Konstandopoulos et al. 2000):**
- **DOC (Diesel Oxidation Catalyst) / TWC:** Lights off via sigmoid around `T_lo ≈ 250–300 °C`, oxidising CO/HC and
  exothermically burning post-injected diesel during active DPF regeneration to raise DPF inlet temperature to `~620 °C`.
- **DPF (Diesel Particulate Filter):**
  - Trapping efficiency `η_trap = 0.97` (falls to `0.0` if substrate cracked/removed).
  - Back-pressure follows Darcy–Forchheimer wall-flow law:
    ```text
    Δp_dpf = (μ_g / (k_wall + k_soot(m_soot, m_ash))) · Q_exh + β_f · ρ_g · Q_exh²
    ```
    High `Δp_dpf` raises `p_4`, choking turbine expansion and raising PMEP so power falls noticeably when blocked.
  - Soot mass balance:
    ```text
    dm_soot/dt = η_trap · ṁ_soot,raw − m_soot · [k_pas · exp(−E_pas / (R_u T_dpf)) + k_act · Y_O2 · exp(−E_act / (R_u T_dpf))]
    ```
    Passive regeneration (`NO₂`-assisted, `E_pas ≈ 80 kJ/mol`, active above `~320 °C`) cleans the filter on highway/heavy
    loads; short cold trips accumulate soot until the ECU triggers active regeneration (post-injection heating `T_dpf`
    to `600–650 °C`, `E_act ≈ 150 kJ/mol`). Non-combustible oil ash `m_ash` accumulates slowly over thousands of hours.
    **As built (`decisions.md` §626):** `Regenerator`.
- **SCR:** Reduces NOx above `200 °C` by dosing 32.5% urea DEF (ISO 22241-1) at `2–5%` of diesel mass flow; DEF freezes
  below `−11 °C` until thawed by tank/line heaters.
- **As built** (decision §1167): `kn_engine::exhaust::ThreeWay` for a petrol engine and `kn_couple_machines::DefTank`.

---

## 5. Cooling and lubrication networks

Both circuits live natively inside `kn-net-fluid` and `kn-net-heat` (`docs/decisions.md` #4):

**As built** (decision §608): `kn_couple_machines::Cooling` lays the coolant circuit (pump, jacket, thermostat and bypass,
core, header and cap, fan and clutch); what overheating, over-revving, knock, one cylinder's faults and a turbocharger
without oil do is in `kn_engine::engine::{Condition, Shaft}`. The fuel circuit of §3.1 is `kn_couple_machines::FuelSystem`,
the air filter's loading (§2.2) and the oil's ageing are `kn_couple_machines::Service` (decision §609). Coolant that leaks into a cylinder, what it
locks and what it does to the oil is in `kn_engine::engine` `water` and `kn_wear::Oil` (decision §677); a diesel's exhaust line is
`kn_couple_machines::ExhaustLine` (§675). `kn_couple_machines::EngineRoom` is all of them together with the tank, as a machine carries them (§780), and
`kn_couple_machines::AirCooled` an engine's that has fins and a flywheel fan (§782).

- **Coolant circuit (`Domain::Coolant` + `Domain::Thermal`):**
  - Engine water jacket is a flow impedance (`kn-net-fluid`) coupled to a lumped metal/coolant `HeatCapacity` + `HeatSource`
    (`Q̇_coolant`) + `Transport` (`ṁ_cool c_p T`) in `kn-net-heat`.
  - Belt- or gear-driven `pump_liquid` couples mechanically to the engine crank/belt pulley.
  - Wax `thermostat` opens smoothly over `[T_open, T_open + 12 K]` (e.g., `82–94 °C`) with wax thermal lag `τ_wax ≈ 15 s`,
    routing coolant through bypass when cold and through the `heat_exchanger_finned` radiator (`ε`-NTU, `THM-01`) when warm.
  - Viscous `fan` clutch couples engine pulley speed via bimetal-temperature-controlled slip; its model (fan curve, clutch torque, bimetal) is `kn-aero-duct`'s (`air-water-aero.md` §5.1), and the engine sees its torque on the pulley joint.
  - Boil-over occurs when coolant exceeds saturation temperature at cap pressure (`~122 °C` at `1.1 bar g` cap for 50/50
    glycol); sustained overheat warps the head / blows the head gasket (mixing coolant into cylinder/oil) and seizes pistons.
- **Lubrication circuit (`Domain::Hydraulic` oil + `Domain::Thermal`):**
  - Internal gear/gerotor oil pump (`D_oil · ω`) draws from sump through pickup & `filter` → optional `heat_exchanger_liquid`
    oil cooler → main gallery → bearing/turbo orifice restrictions back to sump, with pressure relief valve (~4–6 bar).
  - Oil viscosity follows ASTM D341 Walther law `log₁₀ log₁₀(ν + 0.7) = A − B log₁₀ T`, degrading with oil ageing
    (soot thickening / fuel dilution / shear thinning per §17.6a).
  - Low oil pressure (`p_oil < p_min(ω)`) starves crank/rod and turbo bearings, spiking `FMEP_seize` and spinning bearings.

---

## 6. Data layout, solver interface and crate boundaries

### 6.1 SoA data layout (`EngineBank`)

To evaluate 1,000 engines in `< 0.2 ms/step` with zero heap chasing and cache-line efficiency, `kn-engine` stores all
active engines in dense parallel Structure-of-Arrays buffers indexed by deterministic `EngineId(u32)`:

| Buffer | Contents (all `f64` SI unless noted) | Size / engine |
| --- | --- | --- |
| `EngineParams` (cold, read-only) | Geometry (`B, S, L_rod, r_c, N_cyl, n_R`), layout/firing phases (`[f64; 16]`), Chen–Flynn coeffs, fuel props, turbo similarity params, rated/float speeds | ~480 B |
| `AirPathState` (hot, r/w) | `p_m, T_m, x_egr, p_3, T_3, ω_tc, Π_c, ṁ_a, ṁ_f, λ, p_rail, u_vgt, u_wg, u_egr, surge_phase` | 128 B |
| `CombustionState` (hot, r/w) | `θ_crank, τ̄_b, τ_inst, dτ_dω, imep_mean, fmep, pmep, p_max, knock_i, η_b, q_cool, q_oil, q_exh, q_amb, cyl_health[16]` | 240 B |
| `ExhaustAfterState` (hot, r/w) | `ṁ_exh, T_exit, v_exit, Δp_pulse, ṁ_soot, ṁ_white, ṁ_oil, m_dpf_soot, m_dpf_ash, T_dpf, T_doc, T_scr, Δp_dpf` | 112 B |
| `WearHealthState` (warm, r/w) | `wear_rings, wear_bearings, oil_soot, oil_dilution, filter_dust, gasket_health, temp_block, temp_oil` | 64 B |
| **Total per engine** | | **~1,024 B (1.0 KB)** |

*Memory footprint at 1,000 engines:* **~1.0 MB** (negligible inside the 6 GB total budget).

### 6.2 Coupling at 240 Hz

Each engine connects to `kn-physics` and `kn-net` via `kn-couple-machines` (no direct dependency between `kn-engine`,
`kn-physics` and `kn-net`):
1. **Read** crankshaft joint `(θ_crank, ω)` from `World::joint_motion`, fuel rail supply & oil/coolant temperatures from
   `kn-net-fluid` / `kn-net-heat`, ambient `(p_amb, T_amb, RH)` from `kn-atmo`'s `sample_atmo` at the intake mouth (which carries weather's offsets), and control inputs `(u_thr, u_fuel, θ_ign,
   u_vgt, u_egr)` from placed pedals/controllers.
2. **Step** `kn-engine` (`Δt = 1/240 s`) in parallel across `EngineBank` slots (pure per-slot computation, strictly
   deterministic).
3. **Apply to `kn-physics`:**
   - Emit implicit rotary drive `Drive::Torque { torque: τ_0, damping: c_eng }` on the crankshaft hinge joint, where
     `c_eng = max(0, −∂τ_net/∂ω)` holds **only friction, pumping and speed-density slopes**. The governor acts through
     the injection delay (§3.5), never as implicit damping: putting its slope in `c` lets the engine answer within the
     step, a delay-free engine, which is wrong physically (small for a heavy genset, larger for light engines with fast
     governors).
   - When stalled (`|ω| < 0.5 rad/s` and no starter torque exceeds static friction), emit a bounded static-friction row
     `ExternalRow::Bounded` holding `ω = 0`.
   - Apply crankshaft reaction torque `−τ_inst` + unbalanced reciprocating inertia wrench onto the engine block body so
     the resilient `M-MOUNT` joints rock naturally.
4. **Commit to `kn-net`:** Update coolant `HeatSource` (`Q̇_coolant`), oil `HeatSource` (`Q̇_oil`), fuel consumption
   sink (`ṁ_f / ρ_f` in `kn-net-fluid`), and `ExhaustState` for render/sound.

---

## 7. Validation cases and edge cases

### 7.1 Validation cases (tied into `docs/design/validation.md`)

| ID | Description | Reference / Standard | Stated tolerance | Tier |
| --- | --- | --- | --- | --- |
| **`MECH-05`** | 4.5 L I4 turbocharged diesel on dyno (`2200 rpm`, `450 N·m`, `103.7 kW`, BSFC `215 g/kWh`, EN 590 `42.6 MJ/kg`) + idle & peak torque (`1400 rpm`) | `validation.md` §2.6; SAE J1349; ISO 1585; Heywood §§2.7, 15.1 | `±3%` torque & BSFC vs map; `±1%` 1st-law energy balance; monotonic boost inside surge line | **Gate** |
| **`MECH-06`** | 100 kVA 400 V 50 Hz turbocharged diesel genset (`1500 rpm`, **`H = 0.25–0.35 s`**, PI governor + AVR): block load steps **inside ISO 8528-5's BMEP guide** & `100 → 0%` rejection; plus a `0 → 100%` one-step case. (The first `H = 0.8 s` needs 6.5 kg·m²; a real 100 kVA set's engine, flywheel and rotor total 2–3 kg·m², so the test would pass a governor a real set could not.) | `validation.md` §2.6; ISO 8528-5:2013 Table 4 Class G2/G3 and Fig. 6 (verify); Kundur §9.1.1 | Inside G2 (`≤10%` dip, `≤5 s` into `±0.75%`) & G3 (`≤7%`, `≤3 s` into `±0.25%`) for steps inside the guide; the one-step 100 % case **fails G2 on its dip**; 240 Hz within 0.3 points and 0.1 s of a 24 kHz run of the same model; transient soot puff clears on boost, λ never below the limiter | **Gate** |
| **`ENG-01`** | Bore-scaling Woschni heat loss & efficiency (`50 mm` garden single vs `84 mm` pickup I6 vs `170 mm` genset V12 at equal `S̄_p`, each with its class's air path, friction and combustion system; the diesels at equal `r_c`, the spark-ignited garden engine at its knock-limited `r_c` 8.5; `decisions.md` §243) | Woschni (1967); Heywood §12.4 | `η_b` increases monotonically (`24±3%` → `40±3%` → `44±3%`); 1st-law sum within `0.5%` | **CI** |
| **`ENG-02`** | Chen–Flynn friction & cold-soak cranking torque (`+90 °C` vs `−20 °C`, 15W-40 Walther viscosity fitted to the grade) | Chen & Flynn (1965); Shayler et al. (2005); ASTM D341; SAE J300 | Hot FMEP within `±5%` of Chen–Flynn curve; `−20 °C` cranking torque ratio from the fitted viscosity (expected ~6–9× hot); starts only with glow plugs/sufficient CCA | **CI** |
| **`ENG-07`** | Cold start, 240 Hz against a 24 kHz run of the same model (2.8 L I4 DI diesel, 760 CCA battery, series starter) | Prototype `cold_start.py` cases | Cranking speed within 3 %, battery minimum within 0.15 V, time to start within 10 %, start/no-start identical in every case (prototype: 1.5 %, 0.1 V, 4 %) | **CI** |
| **`ENG-08`** | Cold start against published data (to be found) | Published cold-start tests | Cranking speed at −20 °C and +20 °C; the no-glow start limit | **Gate** |
| **`ENG-09`** | Event-cycle cost and accuracy | The 1° crank-angle model as reference | Under 6 µs a step at 2,000 rpm on a P core, measured; IMEP within 2 % of the 1° reference | **CI** |
| **`ENG-03`** | SI knock onset with octane & spark advance (`87` vs `98` RON on boosted petrol at full load) | Douaud & Eyzat (1978, SAE 780080); Livengood & Wu (1955) | `87 RON` crosses `I_knock > 1` at advanced timing (`Δθ ≥ 6°` earlier than `98 RON`); ECU retard suppresses knock | **CI** |
| **`ENG-04`** | Turbocharger surge, lag & black-smoke transient (`0 → 100%` load step on 6.7 L diesel with & without DPF) | Watson & Janota (1982); Hiroyasu & Kadota (1976); Konstandopoulos et al. (2000) | Spool `10→90%` boost in `1.2–2.5 s`; `ṁ_soot` peaks while `λ < 1.35` then drops `>85%`; DPF catches `≥95%` soot & raises `Δp_dpf` | **CI** |
| **`ENG-05`** | Engine stall, zero-speed hold & oil-starvation seizure | Heywood §13; `kn-physics` active-set row | Load above peak torque stalls to `ω = 0.0` with a rock-back under one compression interval and no sustained reverse rotation; cutting oil line seizes within `15–45 s` under load | **CI** |
| **`ENG-06`** | Mount rocking & firing-order spectrum (I4 without/with balance shafts vs I6 vs 90° V8) | Heywood §2.2; Wilson & Sadler ch. 12 | FFT of mount reaction shows dominant `2×` rev (I4), `3×` rev (I6), `4×` rev (V8) firing orders; balance shafts cancel I4 `2×` vertical force `>98%` | **CI** |

### 7.2 Edge cases

- **Reverse crank rotation** (e.g., vehicle rolling backwards in forward gear with clutch engaged): `ṁ_cyl` clamps to zero,
  compression + friction resist rotation, no combustion fires, and oil pump ceases delivering pressure.
- **Zero-fuel / air-locked fuel rail / missing air filter / clogged DPF:** Engine cranks normally on starter without
  NaN (`λ → ∞` clamped safely to `100.0` when `ṁ_f = 0`); clogged DPF (`Δp_dpf > 0.8 bar`) stalls engine instead of
  generating negative `p_m`.
- **Hydro-lock (water ingestion):** Water entering intake fills clearance volume `V_c`; instantaneous rigid stop row
  halts crank and spikes rod bending/buckling load past yield (`kn-structure`).
- **Diesel runaway (turbo oil seal leak feeding oil into intake):** Oil mist entering intake acts as uncontrolled fuel
  unrestricted by the fuel rack; engine accelerates past governor set point until starved of air (intake shut-off flap)
  or destroyed by over-rev.
- **Hot shutdown & heat soak:** Stopping coolant/oil flow immediately after full load lets block/turbo temperature
  peak above running temperature before decaying slowly via natural convection.

---

## 8. References

- Chen, S. K., & Flynn, P. F. (1965). Development of a single cylinder compression ignition research engine. *SAE Technical Paper* 650733. DOI `10.4271/650733`.
- Douaud, A. M., & Eyzat, P. (1978). Four-octane-number method for predicting the anti-knock behavior of fuels and engines. *SAE Technical Paper* 780080. DOI `10.4271/780080`.
- Greitzer, E. M. (1976). Surge and rotating stall in axial flow compressors — Part I: Theoretical compression system model. *ASME J. Eng. Power* 98(2), 190–198.
- Guzzella, L., & Onder, C. H. (2010). *Introduction to Modeling and Control of Internal Combustion Engine Systems*, 2nd ed. Springer. ISBN `978-3-642-10774-0`.
- Hardenberg, H. O., & Hase, F. W. (1979). An empirical formula for computing the pressure rise delay of a fuel from its cetane number and from the relevant parameters of direct-injection diesel engines. *SAE Technical Paper* 790493.
- Hendricks, E., & Sorenson, S. C. (1990). Mean value modelling of spark ignition engines. *SAE Technical Paper* 900616.
- Heywood, J. B. (2018). *Internal Combustion Engine Fundamentals*, 2nd ed. McGraw-Hill. ISBN `978-1-260-11610-6`.
- Hiroyasu, H., & Kadota, T. (1976). Models for combustion and formation of nitric oxide and soot in direct injection diesel engines. *SAE Technical Paper* 760129.
- ISO 1585:2020 / SAE J1349. *Road vehicles — Engine test code — Net power*.
- ISO 5011:2020. *Inlet air cleaning equipment for internal combustion engines and compressors — Performance testing*.
- ISO 8528-5:2013. *Reciprocating internal combustion engine driven alternating current generating sets — Part 5: Generating sets*.
- Jensen, J. P., Kristensen, A. F., Sorenson, S. C., Houbak, N., & Hendricks, E. (1991). Mean value modeling of a small turbocharged diesel engine. *SAE Technical Paper* 910070.
- Konstandopoulos, A. G., Kostoglou, M., Skaperdas, E., Papaioannou, E., Zarvalis, D., & Kladopoulou, E. (2000). Fundamental studies of diesel particulate filters: transient loading, regeneration and aging. *SAE Technical Paper* 2000-01-1016.
- Livengood, J. C., & Wu, P. C. (1955). Correlation of autoignition phenomena in internal combustion engines and rapid compression machines. *Symposium (International) on Combustion* 5(1), 347–356.
- Moraal, P., & Kolmanovsky, I. (1999). Turbocharger modeling for automotive control applications. *SAE Technical Paper* 1999-01-0908.
- Shayler, P. J., Leong, D. K. W., & Murphy, M. (2005). Factors influencing the friction of a diesel engine during warm-up. *SAE Technical Paper* 2005-01-1653.
- Watson, N., & Janota, M. S. (1982). *Turbocharging the Internal Combustion Engine*. Macmillan. ISBN `978-0-333-24290-2`.
- Woschni, G. (1967). A universally applicable equation for the instantaneous heat transfer coefficient in the internal combustion engine. *SAE Technical Paper* 670931.
- Wolfer, H. H. (1938). Der Zündverzug im Dieselmotor. *VDI-Forschungsheft* 392.
- SAE J300 (2021). *Engine Oil Viscosity Classification*.

---

## Pre-validation (2026-12-12)

Applied from `docs/research/prevalidate-machines.md` (§6.4, corrections 1–8, 15 and 18). Costs are that report's
estimates from operation counts priced against the core's measured link, row, port and element costs; none is measured
in the real core. Reference values it reproduced from memory are marked "verify" where used.
- §1: the event-resolved per-cylinder cycle replaces the pre-normalised waveform (the contract requires it); the cost
  column corrected (MVEM 1.2 µs is arithmetic only; a 1° model is ~8× an MVEM, the event cycle ~2×); the gas path
  compiled inside `kn-engine`; coolant, oil and heat on a 60 Hz clock (corrections 1, 18).
- §3.4: the angle-average formula corrected and the speed threshold dropped (correction 2); the bushing joint flagged
  as a missing physics hook (correction 15).
- §3.5, §6.2: a tooth-period governor sensor and the fuel delay as state; `c_eng` holds friction, pumping and
  speed-density slopes only; the BMEP load-acceptance guide (corrections 3, 4).
- §3.2: the cold ignition-delay law fitted to cold-start data, not Hardenberg & Hase (correction 5).
- §3.3: oil viscosities from ASTM D341 fits per grade (correction 6); a stall may rock back.
- §7.1: ENG-05's rock-back (correction 7); MECH-06 on a realistic `H` with a failing one-step case (correction 8, here
  only; `validation.md` is outside this scope); ENG-07 to ENG-09 added.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md` C11, `docs/research/verified-reference-data-A.md`
correction 2): G2/G3 recovery is into the related band α_f = 2 %, with β_f the steady-state band, as `validation.md`
MECH-06 states once.
