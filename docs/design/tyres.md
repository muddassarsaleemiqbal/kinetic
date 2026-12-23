# Tyres design

Detailed physical specification for Kinetic's pneumatic tyre model (`kn-tyre`, Phase 1d; plan sections 5.3, 5.3b, 12.1,
17.6, 17.6a, 22.3, 23; catalogue [`docs/catalogue/wheels-brakes.md`](../catalogue/wheels-brakes.md)).

See [`tyres-tracks-rail.md`](tyres-tracks-rail.md) for the shared `terrain.md` seam, zero-creep stiction, 240 Hz
multibody coupling, determinism, driving-feel benchmarks, monster scenes, crate layers and lab benches.

**Clean-room rule:** Every equation and table below comes from published tyre mechanics and international standards
(Pacejka, Svendenius, Gim & Nikravesh, Rhyne, Wong, ETRTO, ISO, SAE). Nothing is derived from any other game.

---

## 1. Audit of the legacy `kn-tyre` crate

The previous game's `crates/kn-tyre` implemented a clean Magic Formula core with inflation, tread wear and hydroplaning.
Each module is classified below for the rebuild:

| Legacy module | Verdict | What to keep or extend | What to drop or replace |
| --- | --- | --- | --- |
| `formula.rs`, `forces.rs` | **Replace** | Theoretical slip scaling (`κ/(1+κ)`), load-sensitive `μ`, lateral-to-longitudinal peak ratio, rolling resistance hook. | Empirical Magic Formula (`B, C, D, E` curves) and similarity blending. Replaced by a **physical anisotropic brush model** (plan 5.3) so parameters derive directly from size/pressure/tread across road, truck, OTR, ag and aircraft tyres and unify cleanly with soft ground. |
| `aligning.rs` | **Keep & extend** | Contact half-length `a = √(r₀ δ)`, parabolic brush pneumatic trail `t(ψ)` and camber thrust concept. | Scalar `CAMBER_SHARE = 0.15` for all tyres (differentiate radial vs bias-ply/aircraft; add camber spin moment, ply-steer, conicity and lateral-carcass scrub reversal). |
| `transient.rs` | **Replace** | First-order relaxation PDE `σ ds/dt = u_slip − |v_x| s` with backward Euler update. | Explicit external-force standstill spring + giant `standstill_damping` hack that caused parked vehicles to creep/rock. Replaced by the **series row** of §2.4: carcass spring in series with the tread damper, one implicit row at every speed, with no hand-off to static friction rows ([`tyres-tracks-rail.md` §3](tyres-tracks-rail.md#3-low-speed-and-stiction)). |
| `construction.rs` | **Keep & extend** | ETRTO metric size parsing, Rhyne (2005) radial vertical stiffness `a p √(W D) + K_c`, rim bottoming on folded sidewalls, `r_e = r₀ − δ/3`, SAE J2452 pressure exponent `−0.4`. | Single `1.0292^LI` approximation (replace with exact ISO 4000-1 / ISO 4209 / TRA tables LI 30–220), passenger-only aspect/size bounds (`100..500 mm`, `8..30 in`), missing bias-ply, OTR, agricultural, aircraft, run-flat and liquid-ballast options. |
| `inflation.rs` | **Keep & extend** | Ideal gas law `p_abs = m R T / V`, NHTSA FMVSS 138 permeation time constant (~1 psi/month), ISO 6358-1 choked/subsonic orifice leak (`C_d = 0.6`). | Missing bead-unseating rupture, sidewall cuts, cavity volume reduction under deflection, and tractor liquid ballast (75% water/antifreeze fill). |
| `thermal.rs` | **Extend** | Viscoelastic `GripWindow` shape per compound (Grosch 1963; Farroni et al. 2014). | No thermal ODE existed inside `kn-tyre`! Add a 3-node (tread surface / bulk carcass / inflation gas) thermal network solved implicitly at 240 Hz. |
| `wear.rs` | **Keep & extend** | Schallamach–Turner abrasive work model (`k_w E_slip`), 1.6 mm wear bar, ADAC wet-grip degradation & reduced drainage. | Single passenger `ABRADABILITY` constant; add compound-specific wear rate, thermal graining/blistering acceleration, and `PatchSample.abrasiveness` scaling. |
| `surface.rs`, `class.rs` | **Split & drop** | Horne & Dreher (1963) + Gengenbach (1968) dynamic hydroplaning onset `V_H = 6.36 √p · (d₀/d)^0.2`. | Static `Ground` enum, hard-coded off-road grip/rolling-resistance tables, and identical passenger cornering stiffness across classes. Replaced by `kn-terrain-contact`'s `PatchSample` and parametric ETRTO/TRA generation. |

---

## 2. Model choice: Anisotropic physical brush model

### 2.1 Why brush over Magic Formula

Plan sections 5.3 and 17.6 specify a brush model with pressure, temperature and wear. Comparing the three main published
families against Kinetic's requirements:

| Criterion | Magic Formula (Pacejka 2012, ch. 4) | **Anisotropic Brush (Pacejka ch. 3; Svendenius 2007; Gim 1990)** | Finite-element / ring-belt (FTire) |
| --- | --- | --- | --- |
| Physical parameterisation from size/pressure/tread | Poor: 30–80 empirical coefficients per tyre; none published for 23.5R25 OTR or 650/65R38 ag tyres | **Direct:** contact half-length `a`, bristle stiffnesses `(c_px, c_py)`, `(μ₀, μ_s)` derive from geometry, inflation, load, compound | Direct, but requires internal ply/belt material cards |
| Soft-ground terramechanics unification | Awkward: empirical curve has no soil shear displacement `j` | **Seamless:** bristle shear swaps Coulomb `μ q_z(x)` for Janosi–Hanamoto / Wong `τ(j)` over the same patch | Seamless, expensive |
| Combined slip & aligning torque `M_z` | Needs separate `G_xα, G_yκ` weighting functions | **Emerges analytically** from one adhesion/sliding boundary `x_t` | Emerges numerically |
| Cost per tyre per 240 Hz step (M4) | ~0.25 µs (force arithmetic) | **Force arithmetic 0.13–0.30 µs** (closed form, zero inner loops); **whole tyre 1.7–3.3 µs a step at one substep** on road, 2.2–4.5 µs on soft ground, 5.7–7.3 µs at four substeps (estimates, below) | 15–60 µs (exceeds 100-vehicle budget) |

**What a tyre really costs** (pre-validation 2026-12-12; estimates from operation counts priced for scalar `libm`
f64 on an M4 performance core, and Spike R's measured 318 ns a row a step at one substep with 4 + 1 sweeps; none
measured in the real core). The first figure of ~0.40 µs was the force arithmetic only, and left out the solver rows,
the largest single term:

| Item, a 240 Hz step | Estimate |
| --- | --- |
| Patch query, 9 samples (memory-bound; 16 samples for ag and OTR: 0.19–2.6 µs) | 0.11–1.47 µs, ~0.3–0.5 µs central |
| Tandem-cam enveloping | 0.04–0.08 µs |
| Brush, combined slip, `M_z`, load, pressure, temperature, row coefficients | 0.13–0.30 µs |
| Thermal, gas, leak and wear (run at 60 Hz: time constants ≥ 1 s) | 0.05–0.11 µs |
| Soft ground (9 Bekker `pow`, a 4-step Newton, shear); a per-material `z(p)` table cuts it 3–5× | 0.49–1.16 µs |
| **Solver rows**: normal, longitudinal, lateral, spin and the hub's brake as one exact wheel block | **~1.3 µs** (4 × 318 ns + ~60 ns for the block) |
| **Total, road / soft ground** | **1.7–3.3 µs / 2.2–4.5 µs** (2–4× the first figure) |

A tyre built as a patch in the hub's frame also removes the larger cost that a rigid-cylinder wheel imposes on its
vehicle today: a wheel spinning past 12 rad/s cuts its whole tree's free motion into Runge-Kutta microsteps (3, 5 and 7
at 10, 20 and 30 m/s; `kernels-and-fleets.md` K5), and its cylinder contact is expensive in the narrow phase
(`tyres-tracks-rail.md` §4).

**Decision:** An **anisotropic parabolic-pressure brush model** with Savkoor/Stribeck velocity-dependent sliding
friction (Svendenius 2007, ch. 3–4; Pacejka 2012, §3.2–3.3; Gim & Nikravesh 1990/1991), extended with carcass
compliance, tandem-cam multi-sample enveloping, a 3-node thermal network, ideal-gas spring dynamics, and seamless
Bekker–Reece / Janosi–Hanamoto soft-ground switching.

### 2.2 Contact geometry and normal pressure distribution

For a wheel of free radius `r₀`, section width `W`, rim diameter `D_r`, radial deflection `δ > 0`, and vertical load
`F_z > 0`:

```text
Contact half-length:   a = q_a1 · √(max(0, r₀ · δ − δ²))     (q_a1 = 1.00 radial, 0.92 bias-ply; Pacejka §9.2.2)
Effective tread width: b_eff = f_tread · W                    (f_tread = 0.78–0.85 road, 0.88–0.92 ag/OTR)
Effective rolling rad: r_e = max(0.5 D_r, r₀ − δ / 3)         (radial; r₀ − δ / 2 for bias-ply)
```

Normal pressure along longitudinal coordinate `x ∈ [−a, +a]` (`+a` leading edge, `−a` trailing edge) uses a parabolic
profile for standard tyres (Pacejka §3.2) and a flatter `m = 2` profile for stiff-belted truck/OTR tyres (`m = 1` gives
exact closed-form brush integrals below; higher-pressure truck/OTR tyres scale peak pressure ratio via `η_p ∈ [0.85, 1.0]`):

```text
q_z(x) = (3 F_z) / (4 a) · (1 − x² / a²)
```

**Cross-section and camber geometry** (pre-validation 2026-12-12). Camber thrust as an equivalent slip (§2.5) is right
for road camber, but the patch also needs its geometry under camber. The tyre has a **toroidal cross-section**: a crown
of cross-section radius `r_b` (about 0.5–1.5 W for radial car tyres) around a centre circle (Pacejka 2012 ch. 10; the
Swift contact). From it, under camber `γ`:
- the contact point shifts laterally and the rolling radius changes;
- the normal load gives an overturning moment `M_x`;
- the load moves toward one shoulder, which the thermal network (§4.1) and wear (§4.2) see as a shoulder load.

*As built* (`decisions.md` §745): the load comes in by the crown's own spread, each half of the tread wears by its share of
it, and a tread worn to a cone pulls to its worn side. The heat stays one network's for the whole tread.

The same torus is the wheel's **collider for everything except terrain and decks** (large camber, rollover, a kerb's
face, another vehicle): "the centre circle's point in the normal's plane, plus `r_b n`", which keeps the core's round
rolling fix at any camber (today's fix holds only within 1 mrad of upright, `kn-contact` `SIDE = 1e-3`). Terrain and
decks go through the patch query only, never through both paths (`tyres-tracks-rail.md` §4).

### 2.3 Combined slip: exact adhesion and sliding zone integrals

Let `v_x` be the hub's forward speed in the wheel plane, `v_y` its lateral speed (`+y` left), `ω` wheel spin angular
velocity, and `v_r = ω r_e` the rolling speed. Define practical slip ratio `κ` and effective slip angle `α_eff`, then
Pacejka's theoretical slips `(σ_x, σ_y)` (guarding `1 + κ → 0` near locked reverse):

```text
κ     = (v_r − v_x) / max(|v_x|, v_low)
σ_x   = κ / max(|1 + κ|, 0.05)
σ_y   = tan(α_eff) / max(|1 + κ|, 0.05)
```

(In the solver, `(κ, tan α)` come from the carcass state of §2.4, `κ_t = u/σ`, so the solver path never divides by
speed. The `v_low` and `1 + κ` guards above are for **telemetry only**, such as a slip readout on a screen.)

Let `C_κ(F_z, p, T)` and `C_α(F_z, p, T)` be the current longitudinal slip stiffness (N) and cornering stiffness
(N/rad), corresponding to bristle stiffnesses per unit length `c_px = C_κ / (2 a²)` and `c_py = C_α / (2 a²)`. Let
`μ_x = μ_0(F_z, p, T)` and `μ_y = r_lat · μ_x` (`r_lat ≈ 0.90–0.96` for road tyres, `0.85–0.92` for knobby/ag tyres) be
the directional static friction coefficients. A tyre test's peak lies below them: by the slip where the brush would
reach `μ` the tread already slides at a few metres a second. So a class's published peak, braked at 64 km/h, sets its
static friction, `μ_0 = μ_peak / r(v_s)` at the `ψ` where the brush's rise `1 − (1 − ψ)³` meets the sliding law's fall
(`kn_tyre::brush::static_friction`; `docs/decisions.md` §514).

Define the dimensionless anisotropic slip vector `ψ = (ψ_x, ψ_y)`:

```text
ψ_x = C_κ · σ_x / (3 μ_x F_z),       ψ_y = C_α · σ_y / (3 μ_y F_z),       ψ = √(ψ_x² + ψ_y²)
```

A bristle enters at `x = +a` with zero deflection and adheres until local bristle stress meets `μ q_z(x)` at breakaway
point `x_t = a (2 ψ − 1)` (full adhesion at `ψ = 0 → x_t = −a`; full sliding at `ψ ≥ 1 → x_t = +a`). Integrating the
adhesion zone `[x_t, +a]` and sliding zone `[−a, x_t]` in closed form (Svendenius 2007, §3.2–3.3; Pacejka 2012, §3.2.2):

```text
Adhesion force (ψ < 1, zero for ψ ≥ 1):
    F_x,adh = C_κ · σ_x · (1 − ψ)²
    F_y,adh = C_α · σ_y · (1 − ψ)²

Sliding fraction:
    f_sl(ψ) = 3 ψ² − 2 ψ³       for ψ < 1,       1.0   for ψ ≥ 1

Velocity-dependent sliding friction (Savkoor 1965; Svendenius §3.3):
    v_s     = √((v_r − v_x)² + v_y²)
    μ_s(v_s) = μ_∞ + (μ_0 − μ_∞) · exp(−(v_s / v_m)^h_v)
             (dry asphalt: μ_∞ / μ_0 ≈ 0.65–0.75 to be calibrated, v_m ≈ 3.0 m/s, h_v = 0.75;
              wet: lower, calibrated the same way)

Sliding force (along the normalised anisotropic slip ψ̂, each axis scaled by its own μ; Svendenius 2007 §3.3):
    F_x,sl  = (μ_s(v_s) / μ_0) · F_z · f_sl(ψ) · μ_x · (ψ_x / ψ)
    F_y,sl  = (μ_s(v_s) / μ_0) · F_z · f_sl(ψ) · μ_y · (ψ_y / ψ)

Total contact-patch forces:
    F_x = F_x,adh + F_x,sl − F_rr · sign_smooth(v_x)
    F_y = F_y,adh + F_y,sl
```

**Verification of isotropic limit (`μ_s = μ_0 = μ`, `r_lat = 1`):** `F = 3 μ F_z ψ (1 − ψ)² + μ F_z (3 ψ² − 2 ψ³) =
μ F_z (3 ψ − 3 ψ² + ψ³)`, matching Pacejka eq. (3.11) identically (prototype: to 4e-12 N, and eq. 3.39's moment to
2e-14 N·m). The anisotropic form holds the identity per axis, so pure lateral sliding saturates at `μ_y F_z`. (The
first version's direction `(σ_x, r_lat σ_y) / √(σ_x² + (σ_y/r_lat)²)` saturated at `r_lat² μ F_z`: 0.865 instead of
0.93 at `r_lat = 0.93`, 7 % low; pre-validation 2026-12-12.)

**Locked-wheel drop.** When `μ_s(v_s) < μ_0`, the curve peaks at `κ ≈ 8–11 %` (or `α ≈ 6–9°`) and falls under
locked-wheel braking. With the first design's values (`μ_∞/μ_0 = 0.78–0.84`, attributed to Savkoor but traced to no
Savkoor table: Savkoor's published model is the velocity law above, `docs/research/verified-reference-data-A.md`
row 5) the prototype's locked-to-peak ratio was
0.89, against 0.68–0.70 for the Magic Formula reference (Bakker, Nyborg & Pacejka 1987, coefficients reproduced from
memory; verify), and published dry-asphalt ratios of about 0.7–0.85 (to be verified from locked-wheel test data before
use). At 0.89, VH-03's "ABS 12–18 % shorter than locked" is at risk. So `μ_∞/μ_0` is **calibrated from published
locked-wheel data**, expected near 0.65–0.75 dry. Done: `μ_∞/μ_0 = 0.63`, 0.74 of the peak, leaves a
car's tyre locked at 40 km/h at NHTSA's 0.747 of its own peak (§514).

As built (2026-12-18, `docs/decisions.md` §284): 0.73, from NHTSA's tyre on dry asphalt locked at 40 km/h, "about 680
lbs." against a 910 lb peak (Snyder, Jones, Grygier and Garrott, *NHTSA Light Vehicle ABS Performance Test
Development*, DOT HS 809 747, 2005, Fig. 4.2 and 4.7), through the velocity law at the 11.1 m/s it slides at. The
test sedan then stops from 100 km/h in 52.7 m locked and, by hand, 39.2 m held at the peak, inside VH-03's ABS band.

**Fit against the Magic Formula reference** (prototype, fitted by cornering stiffness and peak; the reference values
are from memory, so verify before using them as an oracle): lateral RMS error over 0–12° is 2.2 %, 3.8 % and 6.4 % of
the peak at 2, 4 and 6 kN. The brush peaks earlier at low load (6.9° against 9.4°) and later at high load (12.1°
against 10.8°), which is enough for handling; matching the shoulder needs the flatter `m = 2` profile (`η_p`).
Longitudinal peak slip is 8–11 % against 9–12 %.

#### Pneumatic trail and self-aligning moment `M_z`

Integrating `x · q_y(x)` over `[x_t, a]` and `[−a, x_t]` in closed form gives:

```text
M_z,adh = C_α · σ_y · (a / 3) · (1 − ψ)² · (4 ψ − 1)                  (for ψ < 1, else 0)
M_z,sl  = −3 · (μ_s / μ_0) · μ_y · F_z · a · ψ² · (1 − ψ)² · (ψ_y / ψ)    (for ψ < 1, else 0)
M_z     = M_z,adh + M_z,sl + F_x · (F_y / k_cy) + M_z,γ + M_z,res
```

where:
- At `ψ → 0`, `M_z → −(a / 3) F_y`, giving the exact initial pneumatic trail `t₀ = a / 3` (and in the isotropic limit,
  `t(ψ) = (a / 3)(1 − ψ)³ / (1 − ψ + ψ² / 3)`, Pacejka eq. 3.47). **`a/3` underestimates the trail at high load**:
  25 mm at 4 kN against the reference's 25.5 mm, but 30 mm at 6 kN against 40 mm (prototype). That matters for
  steering feel on a loaded front axle; the flatter `m = 2` pressure profile raises it.
- `F_x · (F_y / k_cy)` is the carcass lateral-deflection scrub moment (`k_cy` = lateral carcass stiffness, ~120–300 kN/m
  for passenger tyres): under braking while cornering, `F_x < 0` turns the steering wheel into the turn; under drive,
  it stabilises it.
- At full sliding (`ψ → 1`), `M_z,adh` and `M_z,sl` vanish smoothly so steering goes light at the grip limit; the small
  residual camber/skew term `M_z,res` captures the slight negative aligning torque past peak slip angle observed in
  flat-track tests.
- *As built* (`decisions.md` §745): the world's rows act at the trail and the bent carcass's offset, on roads and on soil;
  `M_z,res` is left out.

### 2.4 Transient slip and relaxation length

A real tyre's carcass deflects elastically before the contact patch builds steady-state slip (Pacejka 2012, ch. 7). The
contact-patch deflection states `(u_x, u_y)` (metres) follow the first-order relaxation ODE:

```text
du_x / dt = (v_r − v_x) − (V_r / σ_κ) · u_x        →   κ_t        = u_x / σ_κ
du_y / dt = −v_y        − (V_r / σ_α) · u_y        →   tan α_t    = u_y / σ_α
```

where relaxation lengths scale physically from carcass stiffness and slip stiffness (Pacejka §7.2.2), using the
brush's **secant** `C_sec = F_ss(κ)/κ`, so `σ` shrinks as slip grows, as measured tyres do:

```text
σ_κ = max(a, C_κ,sec / k_cx)     (≈ 0.10–0.25 m passenger; 0.25–0.45 m truck/ag, at small slip)
σ_α = max(a, C_α,sec / k_cy)     (≈ 0.30–0.55 m passenger; 0.55–0.90 m truck/ag, at small slip)
```

Because `C_κ` and `C_α` depend on `F_z` and `p`, relaxation length grows automatically with load and drops with lower
inflation pressure (matching Pacejka Fig. 7.12).

**The relaxation decays with net tread transport, not with the hub's speed** (pre-validation 2026-12-12). `V_r` is
the rolling transport speed `|ω r_e|`, weighted by a gate on the net transport over the last contact length:
`s = clamp(∫ ω r_e dt, ±2a)`, weight `smoothstep(|s| / 2a)`. Material that rolls out of the patch and back in
re-enters with its strain; only net transport relaxes the patch. In the prototype (a 1.5 t car braked on 20°, rocked
by its occupants for 60 s), relaxing at `|v_x|` crept 1.8 mm/min, at the plain rolling speed 1.6 mm/min, and with the
gate **0.02 mm/min**, the same residual as hard static rows: a bounded settle of 0.6 mm in the first minute, then about
1 mm an hour while forced awake, which sleeping removes.

**The series row.** The ODE is not integrated as an applied force. It **is** a solver row in each direction: the
carcass spring and damper `(k_c = C/σ, c_c)` in series with the tread's damper `C_sec / V_r`, discretised with
coefficients **frozen from the last solved state** and bounded by the exact friction ellipse
(`tyres-tracks-rail.md` §4.1 gives the row). Its decay factor over a step is the exact zero-order-hold
`e^{−h V_r / σ}`, not backward Euler's `1/(1 + h V_r / σ)`: same cost, exact for a constant input (backward Euler's
step-steer error was 0.4 %, 3.5 % and 6.5 % at 2, 20 and 40 m/s). The row is never divided by speed, so there is no
`v_low`, no `v_stiction` and **no hand-off** to static friction rows: one row covers parking, creeping, rolling and
sliding. At rest the tread damper becomes infinite and the row is the carcass spring, which holds a parked car at
exactly its static deflection `F/k_c`.

**Turn slip and bore torque: a fifth row** (pre-validation 2026-12-12). Turning the wheel of a parked car meets only
the slip-angle force today, and slip angle is undefined at zero speed, so parking feel and steering-rack loads were
wrong at low speed. Each wheel gets a spin row about the patch normal: a torsional carcass spring in series with the
tread's damper, as for the other directions, bounded by a bore torque of about `(3π/16) μ F_z a_eq`, where `a_eq` is
the radius of the circle with the patch's area (Johnson, *Contact Mechanics*, 1985).
As built (2026-12-18, `docs/decisions.md` §336): the sixth row of `kn-couple-traction`'s tyre, about the normal less
its part along the axle (the camber's effect stays the tread's drift, `ε_γ = 1`); on soil its cap is the
uniform-strength disc's `(2/3) τ A a_eq` and its tread the soil secant spread as the brush's. L6 meets 203.4 N·m
against the hand value's 203.4 N·m.

### 2.5 Load sensitivity, camber, ply-steer, conicity and rolling resistance

- **Load sensitivity of friction:** Smooth power law (Bakker, Nyborg & Pacejka 1987; Gillespie 1992, ch. 10) avoiding
  linear negativity at 3× overload:
  ```text
  μ(F_z) = μ_nom · (max(F_z, 0.05 F_z0) / F_z0)^(−λ_μ)
  ```
  with `λ_μ = 0.09–0.12` (passenger/performance), `0.07–0.09` (truck/OTR), `0.06–0.08` (agricultural). Doubling load
  from `F_z0` to `2 F_z0` reduces `μ` by ~6–8%, so weight transfer reduces total axle grip and gives real anti-roll bar
  tuning authority.
- **Load dependence of slip & cornering stiffness (Pacejka §4.3.2):**
  ```text
  C_α(F_z, p) = c_α1 · F_z0 · sin(2 · atan(F_z / (c_α2 · F_z0))) · (1 + q_pα · dp)
  C_κ(F_z, p) = c_κ0 · F_z · (1 − c_κ1 · df_z) · (1 + q_pκ · dp)
  ```
  where `dp = (p − p₀) / p₀` and `df_z = (F_z − F_z0) / F_z0`. Cornering stiffness peaks near `F_z ≈ c_α2 F_z0`
  (`c_α2 ≈ 1.8–2.2`) and softens under severe outer-wheel overload.
- **Camber thrust, ply-steer and conicity:**
  - Camber angle `γ` (inclination of wheel plane from surface normal) produces an equivalent slip angle:
    ```text
    tan α_γ = k_γ · sin γ
    ```
    where `k_γ = C_γ / C_α`: `0.08–0.14` for radial car/truck tyres, `0.25–0.38` for bias-ply / aircraft / kart tyres
    (Gillespie 1992, ch. 10), plus camber spin torque `M_z,γ = c_Mγ · F_z · a · sin γ` (`c_Mγ ≈ 0.03–0.06`).
  - Ply-steer (`α_ply ≈ ±0.15°`, reverses sign when rolling backward) and conicity (`α_con ≈ ±0.08°`, constant sign,
    derived deterministically from part seed / uneven wear) add directly to `α_eff`, creating subtle realistic road-crown
    and alignment pull without pulling a properly aligned car off line.
    *As built* (`decisions.md` §656, §901): `Tyre::set_alignment`, zero until a tyre is given its own, with the moment it
    keeps when it pushes neither way (`q_Dz6 ≈ 0.001`).
- **Rolling resistance (SAE J2452; Grover, SAE 980251, 1998; Wong 2008, §1.1):**
  ```text
  f_rr = f_rr0 · (p / p₀)^α_p · (F_z / F_z0)^(β_F − 1) · (1 + k_v1 |v_x| + k_v2 v_x²) · φ_T(T_c) · φ_sw(v_x)
  ```
  - `f_rr0`: `0.009–0.012` (passenger radial), `0.0055–0.0075` (highway truck radial), `0.016–0.024` (mud/OTR),
    `0.014–0.020` (agricultural radial on asphalt), `0.018–0.025` (aircraft bias).
  - `α_p = −0.40` (passenger), `−0.35` (truck/OTR); `β_F = 0.92`.
  - Temperature factor `φ_T(T_c)`: cold rubber (0 °C) increases rolling resistance ~25–35% over warm rubber (50 °C) due
    to higher hysteresis loss `tan δ` (Pacejka §1.3).
  - **Standing waves at sustained overspeed (`φ_sw`):** Above critical belt wave speed `v_crit = √(T_belt / ρ_belt)`
    (approximated as `1.20 · v_speed_symbol · √(p / p₀)`), standing waves form behind the contact patch, multiplying
    `f_rr` by `1 + 12 · ((|v_x| − v_crit) / v_crit)²` and dumping massive hysteresis heat into `T_c` until carcass
    delamination/blowout (`T_c > 145 °C`), **built** with the pressure the hot cords still hold (`decisions.md` §579).

---

## 3. Tyre as a gas spring, damage and liquid ballast

### 3.1 Ideal gas law and vertical stiffness

The tyre cavity holds air mass `m_air` in effective compressible volume `V_gas`:

```text
V_torus = 0.70 · (π / 4) · ((2 r₀)² − D_r²) · W
V_gas   = V_torus · (1 − f_ballast) − ΔV_deflect(δ)       (ΔV_deflect ≈ 0.35 · a · b_eff · δ)
p_abs   = m_air · R_air · T_gas / max(V_gas, 1e-6)        (R_air = 287.05 J/(kg·K))
p_gauge = max(0, p_abs − p_atm)                           (p_atm = 101,325 Pa)
```

- **Tractor liquid ballast (`wheels-brakes.md`):** Filling `f_ballast = 0.75` (75% water + antifreeze/CaCl₂ at
  `ρ_ballast ≈ 1,100–1,280 kg/m³`) adds real unsprung mass (`m_ballast = f_ballast · V_torus · ρ_ballast`, e.g. ~520 kg
  per `650/65R38` rear tractor tyre!) directly to the wheel body's `MassProperties` (lowering CoM and raising drawbar
  traction without external ballast weights!) while shrinking `V_gas` to 25% — making the tyre's gas spring ~20–30%
  stiffer over big bumps just as in real agricultural tyres! *As built* (`decisions.md` §745): `Life::ballasted`.
- **Vertical stiffness (Rhyne 2005, *Tire Sci. Technol.* 33(3)):**
  ```text
  K_z(p_gauge) = a_Rhyne · max(p_gauge, 0) · √(W · 2 r₀) + K_carcass
  ```
  with `a_Rhyne = 2.346` (radial; `2.10` bias-ply) and `K_carcass = f_c · K_z,ref` (`f_c = 0.12` radial, `0.22`
  bias-ply, `0.38` run-flat reinforced sidewall).
- **Rim bottoming:** For deflection `δ > δ_rim = 0.80 · h_sidewall` (`0.65 · h_sidewall` for run-flat), the wheel rim
  contacts folded sidewalls with `K_rim = 2.5 MN/m` (passenger) to `12 MN/m` (OTR), rolling resistance `4×`, and peak
  grip dropping to `0.50` (and high impact forces feed directly into `wheel_rim` bending/fatigue!).
- **Driven flat, as built** (`decisions.md` §1203): a run-flat tyre (`Generated::run_flat`) stands on its inserts and goes on until their heat has
  spent them (`gas::runflat`), and a plain one's folded walls heat until their cords let go (`gas::folded`).

### 3.2 Leaks, punctures, sidewall cuts and bead unseating

- **Permeation slow leak:** `dm/dt = −(m − m_atm) / τ_perm`, `τ_perm = 8.755 × 10⁷ s` (~3% gauge pressure loss per
  month; NHTSA FMVSS 138, 2005).
- **Punctures & sidewall cuts (ISO 6358-1:2013):** Sharp-edged orifice outflow `ṁ_out = C_d A_hole p_abs · Ψ(p_atm/p_abs)`
  with `C_d = 0.60`, choked when `p_atm / p_abs ≤ 0.5283` and subsonic below. A slow nail puncture (`0.2 mm²`) empties a
  car tyre in ~15 min; a 6 mm tread cut empties it in ~10 s; a sharp-object sidewall cut (`50 mm²`) takes 6 s to let two
  thirds of it out. A burst (`decisions.md` §579) rents 0.01 m² open and is over in 0.1 s.
- **Bead unseating:** Without beadlocks, a tyre unseats when gauge pressure drops below `p_unseat` (`45–60 kPa` car/LT,
  `80 kPa` truck, `35 kPa` ag radial; `10–15 kPa` with beadlocks) **and** lateral load exceeds bead-seat friction:
  ```text
  F_y > F_bead(p_gauge) = k_bead · (p_gauge + p_fit) · 2 a
  ```
  (`p_fit ≈ 15 kPa` interference fit on 5° passenger hump / 15° truck drop-centre, `k_bead ≈ 0.35`). Unseating opens an
  instant `A_hole = 400 mm²` gap, dropping pressure to zero within ~0.3 s and locking the tyre into loose-bead rim slip.
- **Rim slip and a flat on the ground** (pre-validation 2026-12-12): a loose bead is a scalar spin state between tyre
  and rim with friction, not a new body. A flat tyre's rim meets the ground through the rim-bottoming row (§3.1) on
  terrain and decks, and through the torus collider (§2.2) on other bodies.
  *As built* (`decisions.md` §657): the bead's torque caps the tyre's force along the road, and past it the rim turns in
  the tyre (`Life::turned`).

---

## 4. Three-node thermal network and tread wear

### 4.1 Carcass, tread and gas thermal network

Each tyre maintains three temperatures `(T_s, T_c, T_g)` (Kelvin): thin **tread surface / flash layer** (`T_s`, 1.5 mm
depth, fast 1–2 s response for drift/lockup), **bulk tread + carcass** (`T_c`, 30–120 s response for sustained driving &
rolling resistance), and **inflation gas** (`T_g`, drives `p_abs`):

```text
C_s · dT_s/dt = Q_slide − G_sc (T_s − T_c) − G_sr(v) (T_s − T_road) − G_sa(v) (T_s − T_air)
C_c · dT_c/dt = Q_hyst  + G_sc (T_s − T_c) − G_cg (T_c − T_g) − G_ca(v) (T_c − T_air) + G_cr (T_rim − T_c)
C_g · dT_g/dt = G_cg (T_c − T_g) + G_gr (T_rim − T_g)
```

- **Heat sources:**
  - `Q_slide = η_s · |F_x,sl (v_r − v_x) + F_y,sl v_y|` (`η_s ≈ 0.60–0.70`, remainder conducted into road surface;
    Farroni et al., *Meccanica* 49(3), 2014, DOI `10.1007/s11012-013-9821-9`).
  - `Q_hyst = F_rr · |v_x| + c_z · δ̇²` (rolling-resistance hysteresis + vertical carcass damping).
  - `G_cr (T_rim − T_c)` couples brake disc/drum heat (via `kn-net-heat` rim node) straight into carcass and gas pressure!
    *As built* (`decisions.md` §745): `RimHeat`.
- **Convection & conduction:** Forced air convection `h_air(v) = 8 + 14 · |v|^0.8` W/(m²·K) (plus wet cooling `3×` in
  standing water); contact-patch road conduction `G_sr(v) = A_patch · k_eff · √(|v_x| / (2 a) + 0.5)`.
- **Solve:** Exact 3×3 backward Euler linear solve per tyre (3×3 Cramer/Cholesky, ~0.06 µs, unconditionally stable,
  bit-identical via `libm`), run at **60 Hz**, which the time constants (≥ 1 s) allow; the flash layer's 1–2 s still
  resolves.
- **Thermal grip multiplier `λ_T(T_s, T_c)`:** Evaluated on `T_eff = 0.7 T_s + 0.3 T_c` through the compound's Grosch
  (1963) viscoelastic `GripWindow` (summer road 15–95 °C, winter/sipe −25–45 °C, all-season −5–85 °C, OTR cut-resistant
  0–80 °C, track/slick 75–110 °C).
  *As built* (`decisions.md` §1201): `kn_tyre::season::Season`, summer, all-season or winter, gives a car's or a truck's tyre its window, its wear, its grip on packed snow and its share of a summer tyre's on a warm road.

### 4.2 Tread wear and hydroplaning

- **Abrasive wear (Schallamach & Turner 1960; Grosch & Schallamach 1961):**
  ```text
  Δh_tread = (k_w · f_abbr · f_Twear(T_s) · E_slip) / (b_eff · 2 π r₀)
  ```
  where `k_w = 2.1 × 10⁻¹¹ m³/J` (summer/all-season road baseline: 6.4 mm worn over ~50,000 km; `0.8×` highway truck,
  `1.3×` winter soft, `3.5×` slick, `0.6×` OTR cut-resistant), `f_abbr` comes from `PatchSample.abrasiveness` (1.0
  asphalt, 1.4 concrete, 2.2 sharp quarry rock, 0.25 wet clay/mud, 0.05 snow), and `f_Twear` rises sharply above the
  compound's blistering threshold (`T_s > T_high + 20 K`).
- **Wet grip & hydroplaning:** Using `PatchSample.water_depth` (`d_w`):
  - Below `0.5 mm`, grooves drain freely; above `0.5 mm`, wet friction degrades linearly from new (`h_0`) to legal limit
    (`1.6 mm`, where water takes `1.65×` more grip, matching ADAC wet braking tests: ~32 m new vs ~48 m at 1.6 mm from
    80 km/h) and onward to bald (`0 mm`).
  - Dynamic hydroplaning onset (Horne & Dreher, NASA TN D-2056, 1963; Gengenbach 1968):
    `V_H = (6.36 / 3.6) · √(p_kPa) · (0.002 · drainage / d_w)^0.2` m/s, ramping grip down smoothly to 10% between `V_H`
    and `1.35 V_H`.

---

## 5. Hard ground, multi-sample enveloping and soft ground

### 5.1 Multi-sample road enveloping (kerbs, steps, ruts)

A tyre never casts a single ray (plan 17.6a). Each wheel issues a `PatchQuery` (`kn-terrain-contact`,
[`terrain.md` §5.1](terrain.md#51-what-terrain-gives-a-contact-patch-patchquery--patchsample)):
- **Passenger / LT / truck / aircraft tyres (`W ≤ 0.45 m`):** `3 × 3 = 9` samples spanning `[−a_max, +a_max] × [−b_eff/2, +b_eff/2]`.
- **Wide agricultural / flotation / OTR tyres (`W > 0.45 m`, e.g., `650/65R38`, `23.5R25`):** `4 × 4 = 16` samples
  (spacing `0.14–0.18 m`, Nyquist-matched to `0.125 m` fine terrain cells).
- **Dual tyres:** Two independent `tyre` instances with distinct `sub_id`s (two `PatchQuery` calls), so one dual can go
  flat or mount a kerb independently.

From `PatchSample.point_heights[0..N]`, the **tandem-cam enveloping filter** (Pacejka 2012, §10.1.3; Schmeitz 2004)
evaluates the front and rear elliptic cams of the tyre contour across the sample rows to produce:
1. Effective road plane height `z_eff` (smoothly rising before the hub reaches a vertical kerb);
2. Effective longitudinal climb slope `tan β_eff` (tilting the normal reaction vector backward as the tyre mounts a kerb,
   giving realistic longitudinal kerb-impact impulse without rigid-cylinder bounce);
3. Effective cross-slope camber `γ_road` (capturing road crowns and one-sided ruts).

**Kerbs come from road geometry, not terrain cells** (pre-validation 2026-12-12). A 0.125 m terrain cell cannot hold a
kerb's vertical face: a 10 cm kerb becomes a 38° ramp, and Schmeitz's tandem cams need the road profile at centimetre
spacing. `PatchQuery` therefore also returns the road's edge geometry from the world's road meshes
(`world-roads.md`): kerbs, steps and slab edges as line features, sampled finely near the edge. TY-07 uses them.
*As built* (`decisions.md` §746): in the world a face is told from a slope by the cells beside it, and stands on their border.
A kerb slid into sideways bears on the tyre's side and can trip the car (§747). The lip of soil packed harder than the tyre
presses it, a rolled lift or a frozen rut's edge, is climbed the same way (§943).
A rut's floor is a plane through the patch, but no cell is pressed below the wheel's own round over it: beside a pit that plane stands on end
(§1053).

### 5.2 Soft ground through the terrain seam

When `PatchSample.surface_class` is `Deformable`, `SnowOverSoil`, or `Submerged`:

0. **Samples, stiffness and cost** (pre-validation 2026-12-12):
   - The samples **follow the sunk contour**: in deep sinkage the contact runs along the entry arc `r₀ θ₁`
     (`θ₁ = acos(1 − z₀/r₀)`), far ahead of `a`, so a fixed grid over `[−a, +a]` never sees the soil the tyre
     bulldozes.
   - The normal support is terrain's **elastoplastic ground row** (`terrain.md` §6.2.2), which needs no Bekker tangent.
     Any code path that still linearises Bekker caps the tangent `n k z^{n−1}` at the solver's rigid ceiling: it is
     infinite at first touch for `n < 1`, which seven of Wong's eleven Table 2.3 mineral soils have.
   - `z(p)` is tabulated per material, because 9 Bekker `pow` calls dominate the soft-ground cost.

1. **Rigid-wheel vs elastic-wheel transition (Wong 2008, §2.5.2; Wong & Reece 1967):**
   - Tyre average ground pressure `p_g = p_gauge + p_carcass` (`p_carcass = K_carcass · δ_nom / A_nom ≈ 18–35 kPa` ag
     radial, `35–65 kPa` road/truck, `60–110 kPa` OTR).
   - Compare `p_g` against `bekker.pressure(z)` at equilibrium load `F_z`:
     - **Rigid-wheel mode** (`p_soil(z_max) ≤ p_g`, soft mud/fresh snow or high-pressure road tyre): tyre stays nearly
       circular; sinkage `z_0` integrates Bekker–Reece over the circular entry arc `θ_1 = acos(1 − z_0/r₀)` (Wong eq.
       2.54), capped by Terzaghi `bearing.q_ult` and bedrock floor `bedrock_clearance`.
     - **Elastic-wheel mode** (`p_soil` reaches `p_g`, aired-down tyre or firmer loam): bottom of the tyre flattens into
       a chord of length `l_f` at uniform pressure `p_g`, lowering sinkage `z_0 = z(p_g)` and cutting compaction
       resistance `R_c` sharply — airing a tractor or 4×4 down from 2.2 bar to 0.8 bar physically rescues it from sand
       and mud!
2. **Soft-ground brush shear & lug action:**
   - Along the patch `[−a, +a]`, cumulative soil shear displacement `j(x) = (a − x) · |σ|` feeds `PatchSample.shear.tau(j)`
     (Janosi–Hanamoto or Wong peak-and-residual hump, [`terrain.md` §3.2](terrain.md#32-shear-stressdisplacement-janosihanamoto-and-wong-brittle-shear)).
   - Agricultural lugs (`grouser_height = 0.035–0.065 m`) and mud-terrain blocks (`0.015–0.022 m`) add Bekker side-wall
     shear `2 h_g · (2 a) · (c + K_0 p_g tan φ)` (`K_0 ≈ 0.5`) — unless mud packs the grooves at high stickiness
     (`S_r ∈ [0.65, 0.85]` clay, low rotational speed `< 1.5 m/s` self-cleaning threshold), which reduces effective
     `h_g` by up to 70% until cleared by higher wheel speed! *As built* (`decisions.md` §645): the wheel throws the mud
     where its turning beats the clay's adhesion, near 30 km/h on a tractor's tyre and 50 on a light truck's. Slower than
     that a hard road rubs it out, and there it lies (`terrain.md` §3.14, decisions §1083).
3. **Motion resistance & rut tramlining:**
   - Compaction drag `R_c = b_eff ∫[0..z_0] p(z) dz`, longitudinal bulldozing `R_b` from `PatchSample.ahead_step`
     (Hegedus 1960), mud/water viscous drag from `PatchSample.viscous_drag`, and lateral rut-wall passive resistance from
     `side_rut_left` / `side_rut_right`.
   *As built* (`decisions.md` §658): water's drag is `kn_tyre::wet::drag`; mud's is its compaction's.
4. **Commit back to terrain:** Emits `PatchCommit` with `peak_pressure = min(p_g, p_soil(z_0))`, `plastic_sinkage = z_0 + z_s`
   (including Lyasko slip-sinkage `z_s` using `PatchSample.slip_sinkage_k`), `slip_displacement`, and `lateral_berm_bias`.
   **The slip-sinkage law needs a cited form:** the design defers to terrain's `slip_sinkage_k`, and `terrain.md` §3.3's
   expression is not taken from a stated equation. Pick a published one (Lyasko 2010, or Ding et al., *J.
   Terramechanics* 48(1), 2011), verify its form from the paper, and validate it before tyres and tracks use it.
   *As built* (`decisions.md` §740): the form stays the design's, held to the most a track was measured to dig.
5. **As built (2026-12-18, `docs/decisions.md` §335):** in the rows (`kn-couple-traction`'s `tyre_rows/soil.rs`) the
   tread's along and across compliance on soil is the secant of Janosi's thrust–slip curve over the tyre's own flat
   `2a`, at the last step's resultant slip over the soil's speed through the contact (the larger of the rolling and
   the ground speed, so a locked wheel skids at `i_s = 1`), with the cap the contact's Mohr–Coulomb strength and its
   lugs' walls, mobilised in the tread's share.
6. **As built (2026-12-18, `docs/decisions.md` §348):** `GroundTyre` stands the tyre on the terrain's ground. Its gas
   spring is capped at the load the soil carries at its depth under the virgin datum: Bekker's rigid wheel of its free
   radius while the soil there carries less than `p_g`, no cap once it carries `p_g`, so it sinks to Wong's lesser
   of the two modes. It presses its patch to its deflected bottom, the cells remembering the pressure, and a bounded
   row along its heading carries the compaction resistance of the ground ahead. TY-06's two pressures match Wong's
   modes to the millimetre on loam. Slip-sinkage: §740. Its tread shears the soil from
   the back of its flat to where its free radius meets the ground ahead: §900.

---

## 6. Parametric generation from ETRTO / ISO / TRA sizes

Every tyre in [`docs/catalogue/wheels-brakes.md`](../catalogue/wheels-brakes.md) (120 presets across 8 classes, rim
diameters 8–57 in) is generated purely from its standard designation, load index / ply rating, construction (`Radial` /
`Bias`), tread pattern, and compound — zero hand-tuned per-vehicle hacks (plan 17.6a: "truck and car tyres differ by
their data").

### 6.1 Designation parsers supported

- **ISO 4000-1 / ETRTO Passenger & LT:** `205/55R16 91V`, `LT275/65R18 123/120S`, `305/30ZR21`.
- **ISO 4209 / ETRTO Truck & Bus:** `385/65R22.5 160K`, `315/80R22.5 156/150L`, `185R14C` (default aspect `0.82`).
- **ETRTO / TRA Agricultural:** `650/65R38 157D`, `540/65R28`, `480/80R26`, `IF`/`VF` high-flexion prefix (`−20%`/`−40%`
  placard pressure for same rated load!).
- **TRA / ETRTO OTR & Crane:** `14.00R25`, `16.00R25`, `23.5R25` (nominal width in inches, aspect `0.82–0.95` by series),
  `445/95R25` (crane high-speed OTR), star rating (`*`, `**`, `***`) or ply rating.
- **TRA Aircraft:** `6.00-6 6PR`, `H44.5×16.5-21 28PR` (bias `-` or radial `R`, ply rating sets rated load & high
  placard pressure `2.5–15 bar`).

### 6.2 Representative generated parameter table

| Tyre size & class | Construction | `r₀` (m) | `W` (m) | Rated load `F_max` (kN) | Placard `p₀` (bar) | `K_z(p₀)` (kN/m) | `C_α(F_z0)` (kN/rad) | `C_κ(F_z0)` (kN) | `μ_nom` (dry) | `f_rr0` | `h_g` (mm) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `205/55R16 91V` (car) | Radial | 0.316 | 0.205 | 6.03 | 2.2 | 212 | 56–68 | 75–95 | 1.00 | 0.011 | 0 |
| `305/30R21 104Y` (sports) | Radial | 0.358 | 0.305 | 8.83 | 2.5 | 310 | 115–140 | 135–165 | 1.12 | 0.013 | 0 |
| `LT275/65R18 123S` (pickup AT) | Radial | 0.407 | 0.275 | 15.2 | 3.5 | 435 | 105–130 | 145–175 | 0.92 | 0.014 | 10 |
| `385/65R22.5 160K` (truck steer) | Radial | 0.536 | 0.385 | 44.1 | 9.0 | 1,420 | 260–320 | 380–460 | 0.82 | 0.0065 | 0 |
| `445/95R25 174F` (crane OTR) | Radial | 0.740 | 0.445 | 65.7 | 9.0 | 1,860 | 310–380 | 480–580 | 0.80 | 0.011 | 15 |
| `23.5R25 **` (loader OTR) | Radial | 0.810 | 0.597 | 107.0 | 4.5 | 1,180 | 360–440 | 550–680 | 0.78 | 0.019 | 35 |
| `650/65R38 157D` (tractor rear) | Radial | 0.905 | 0.650 | 40.5 | 1.6 | 465 | 135–170 | 408–697 | 0.835 | 0.016 | 55 |
| `6.00-6 6PR` (light aircraft) | Bias | 0.222 | 0.160 | 7.78 | 2.9 | 235 | 48–60 | 65–82 | 0.88 | 0.020 | 0 |

*Scaling laws used by generator (published trends: Gillespie 1992 ch. 10; Wong 2008 ch. 1; Pacejka 2012 §4.3):*
- Exact **ISO 4000-1 / ISO 4209 load-index lookup table** (`LI 30..220`, 191 `u16` kg entries, 382 bytes); nominal load
  `F_z0 = 0.65 · F_max`.
- Normalized cornering stiffness `C_α / F_z0` scales with `(0.55 / aspect)^0.45` (shorter sidewalls corner stiffer),
  construction factor (`1.0` radial, `0.78` bias), and tread void ratio (`1.0` rib/road, `0.85` AT, `0.72` MT/ag lug).
- Truck & OTR radial tyres have lower normalized cornering stiffness (`C_α / F_z0 ≈ 6–9 rad⁻¹` vs passenger `12–18 rad⁻¹`,
  matching UMTRI flat-track data in Wong 2008 Table 1.5 and Gillespie 1992 Fig. 10.17!).

---

## 7. Tyre validation cases

| ID | Test case | Published reference | Quantity checked | Tolerance |
| --- | --- | --- | --- | --- |
| **TY-01** | **Pure slip brush vs flat-track** | Bakker, Nyborg & Pacejka (1987, SAE 870421); Pacejka (2012) ch. 3 (`205/55R16` at `F_z = 2, 4, 6 kN`) | `F_x(κ)`, `F_y(α)`, `M_z(α)` peak force, peak slip angle, initial stiffness `C_α`, pneumatic trail `t₀ = a/3` | `≤ 1e-6` vs analytical brush; `≤ 8%` vs flat-track peak & stiffness |
| **TY-01a** | **Anisotropic saturation** | Closed form | Pure lateral sliding force; the isotropic identity per axis | `μ_y F_z` within `1e-9` |
| **TY-02** | **Combined slip against measured data** | Pacejka (2012) ch. 4 measured figures, or a published flat-track set (not a combination formula such as Nicolas–Comstock 1972, which the brush departs from in light braking by its known isotropic coupling) | `F_y` at `α = 4°` and `8°` under simultaneous braking `κ ∈ [−0.3, 0]`; `M_z` scrub reversal | `≤ 8%` on `F_y` |
| **TY-R1** | **Relaxation** | `e^{−s/σ}`; `C/(1 + jωσ/V)` | Step and sine steer, 2–40 m/s, 0.5–5 Hz | Step `≤ 1%` (zero-order hold); gain `≤ 2%`, phase `≤ 2°` |
| **TY-C1** | **Camber geometry** | Toroidal hand values; Pacejka's `k_γ` range | Camber 0–15° on a flat road: contact shift, `M_x`, camber thrust | Hand values `≤ 1e-6`; thrust inside the published range |
| **L1** | **Stop under a brake** | Rigid hand value | One wheel from 10 m/s and from 1 m/s | Within 1 %; no velocity sign flip above `1e-5` m/s after the stop |
| **L2** | **Hold** | Static deflection `F/k_c` | One wheel against a 20° push for 60 s | Within 0.5 mm; `|v| < 1e-9` m/s |
| **L3** | **Parked on a slope, rocked** | Prototype §5.3 of the report | A car on 20°, kept awake, rocked (1.5 kN·m at 1.3 Hz, 800 N at 2.1 Hz), all brakes; then rear brakes only | After 10 s, creep `≤ 0.05` mm/min; total `≤ 1` mm after the first settle |
| **L4** | **Stopping on the slope** | Brake-locking step | Step in tread force at the stop | `≤` the brake-locking step alone (no model switch) |
| **L5** | **Hill start** | — | Brakes released while drive torque ramps | Rollback `≤ 5` mm; no velocity sign chatter |
| **L6** | **Parking steer** | Bore-torque hand value | Steering wheel turned at standstill | Rack force within 15 %; the patch does not walk |
| **P1** | **Cost** | Stress bench | A tyre on road at one substep | `≤ 2.5` µs a step |
| **TY-03** | **Vertical stiffness & gas law** | Rhyne (2005); NHTSA FMVSS 138 (2005); ISO 6358-1:2013 | `205/60R15` at 2.2 bar → `210 kN/m`; `20 → 50 °C` pressure rise (`2.20 → 2.53 bar`); 6 mm puncture blowdown time | `≤ 2%` stiffness & gas law; `≤ 1%` analytical orifice flow |
| **TY-04** | **Rolling resistance & hydroplaning** | SAE J2452 (Grover 1998); Horne & Dreher (1963, NASA TN D-2056) | `f_rr` vs pressure `(p/p₀)^−0.4`; hydroplaning onset at 220 kPa (`94.3 km/h` in 2 mm water) | `≤ 1e-4` vs analytical laws |
| **TY-05** | **Wet worn braking & thermal grip** | ADAC / Continental tread tests; Farroni et al. (2014) | 80–0 km/h wet braking ratio (new 8 mm vs worn 1.6 mm: `~1.5×`); cold vs warm slick grip | `≤ 10%` vs published test ratios |
| **TY-06** | **Elastic tyre on soft sand/loam** | Wong (2008) §2.5.2; Holm (1969) | Sinkage & compaction drag drop airing `2.2 → 0.8 bar`; 4-pass rut hardening | `≤ 3%` analytical Wong elastic model; `≤ 15%` Holm rig |
| **TY-07** | **Kerb step enveloping** | Pacejka (2012) §10.1.3; Schmeitz (2004) | 10 cm kerb mount at 15 km/h, the kerb from road edge geometry (not terrain cells): smooth vertical & longitudinal force pulse (no single-ray spike) | Peak vertical load within `±15%` of tandem-cam reference |

The low-speed tests L1–L6 gate the tyre **before anything else** in Phase 1d, on flat rigid ground with one sample:
this is where the first game failed. The Bakker 1987 coefficients used as a reference were reproduced from memory in
the pre-validation; verify them against the paper before TY-01 uses them as an oracle.

---

## 8. References

- Bakker, E., Nyborg, L., & Pacejka, H. B. (1987). Tyre modelling for use in vehicle dynamics studies. *SAE Technical Paper* 870421. DOI `10.4271/870421`.
- Besselink, I. J. M., Schmeitz, A. J. C., & Pacejka, H. B. (2010). An improved Magic Formula/Swift tyre model that can handle inflation pressure changes. *Vehicle System Dynamics*, 48(suppl. 1), 337–352. DOI `10.1080/00423111003748088`.
- ETRTO (2024). *Standards Manual*. European Tyre and Rim Technical Organisation, Brussels.
- Farroni, F., Giordano, D., Russo, M., & Timpone, F. (2014). TRT: thermo racing tyre — a physical model to predict the tyre temperature distribution. *Meccanica*, 49(3), 707–723. DOI `10.1007/s11012-013-9821-9`.
- Gengenbach, W. (1968). Experimentelle Untersuchung von Reifen auf nasser Fahrbahn. *Automobiltechnische Zeitschrift (ATZ)*, 70(8–10).
- Gillespie, T. D. (1992). *Fundamentals of Vehicle Dynamics*. SAE International. ISBN `978-1-56091-199-9`.
- Gim, G., & Nikravesh, P. E. (1990–1991). An analytical model of pneumatic tyres for vehicle dynamic simulations, Parts 1–3. *International Journal of Vehicle Design*, 11(6), 589–618; 12(1), 19–39; 12(2), 217–228.
- Grosch, K. A. (1963). The relation between the friction and visco-elastic properties of rubber. *Proceedings of the Royal Society A*, 274(1356), 21–39. DOI `10.1098/rspa.1963.0112`.
- Grosch, K. A., & Schallamach, A. (1961). Tyre wear at controlled slip. *Wear*, 4(5), 356–371. DOI `10.1016/0043-1648(61)90003-5`.
- Grover, P. S. (1998). Modeling of rolling resistance test data. *SAE Technical Paper* 980251. DOI `10.4271/980251`.
- Horne, W. B., & Dreher, R. C. (1963). *Phenomena of Pneumatic Tire Hydroplaning*. NASA Technical Note D-2056.
- ISO 4000-1:2024 (*Passenger car tyres and rims*), ISO 4209-1:2023 (*Truck and bus tyres and rims*), ISO 6358-1:2013 (*Pneumatic fluid power — Flow-rate characteristics*).
- NHTSA (2005). *Federal Motor Vehicle Safety Standards; Tire Pressure Monitoring Systems (FMVSS 138)*, Docket 2005-20586.
- Pacejka, H. B. (2012). *Tire and Vehicle Dynamics* (3rd ed.). Butterworth-Heinemann. ISBN `978-0-08-097016-5`.
- Rhyne, T. B. (2005). Development of a vertical stiffness relationship for belted radial tires. *Tire Science and Technology*, 33(3), 136–155. DOI `10.2346/1.2174340`.
- Savkoor, A. R. (1965). On the friction of rubber. *Wear*, 8(3), 222–237. DOI `10.1016/0043-1648(65)90161-4`.
- Schallamach, A., & Turner, D. M. (1960). The wear of slipping wheels. *Wear*, 3(1), 1–25. DOI `10.1016/0043-1648(60)90172-1`.
- Schmeitz, A. J. C. (2004). *A Semi-Empirical Three-Dimensional Model of the Pneumatic Tyre Rolling over Arbitrarily Uneven Road Surfaces*. PhD thesis, TU Delft. ISBN `90-9018151-2`.
- Svendenius, J. (2007). *Tire Modeling and Friction Estimation*. PhD thesis, Lund University, ISRN `LUTFD2/TFRT--1079--SE`.
- Tire and Rim Association (TRA) (2024). *Year Book*. Copley, OH.
- Wong, J. Y. (2008). *Theory of Ground Vehicles* (4th ed.). John Wiley & Sons. ISBN `978-0-470-17038-0`.
- Ding, L., Gao, H., Deng, Z., et al. (2011). Experimental study and analysis on driving wheels' performance for planetary exploration rovers moving in deformable soil. *Journal of Terramechanics*, 48(1). (A slip-sinkage candidate; verify before use.)
- Johnson, K. L. (1985). *Contact Mechanics*. Cambridge University Press.
- Lyasko, M. (2010). Slip sinkage effect in soil–vehicle mechanics. *Journal of Terramechanics*, 47(1), 21–31. (A slip-sinkage candidate; verify its form before use.)

---

## Pre-validation (2026-12-12)

Applied from `docs/research/prevalidate-tyres-tracks.md` (§6.4, corrections 1–10). Costs are the report's
estimates from operation counts and Spike R's measured row and body costs; none is measured in the real core.
- §2.3: sliding force along `ψ̂` with per-axis `μ`, so lateral saturation is `μ_y F_z` (correction 1); the `v_low` and
  `1 + κ` guards kept for telemetry only (correction 4); Savkoor `μ_∞/μ_0` to be calibrated from locked-wheel data,
  expected 0.65–0.75 dry (correction 5); the high-load trail shortfall noted (correction 10).
- §2.1: the cost table now counts the rows: 1.7–3.3 µs a tyre a step at one substep (correction 2).
- §2.4: the series row at every speed, relaxing with the gated rolling transport, zero-order-hold factor, secant `σ`,
  no hand-off (correction 3); turn slip and bore torque as a fifth row (correction 6).
- §2.2: toroidal cross-section, camber geometry, shoulder load and a torus collider (correction 7).
- §5.1: kerbs from road edge geometry (correction 8). §5.2: samples follow the sunk contour; terrain's elastoplastic
  row, any tangent capped; a cited slip-sinkage law; `z(p)` tables (correction 9).
- §3.2: rim slip as a spin state; a flat's rim path. §4.1: thermal at 60 Hz.
- §7: TY-01a, TY-R1, TY-C1, L1–L6 and P1 added; TY-02 against measured data.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md` S11): the `μ_∞/μ_0 = 0.78–0.84` values
are attributed to the first design, not to Savkoor, whose model is the velocity-dependent law; the ratio is calibrated
from locked-wheel data.
