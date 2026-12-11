# Pre-validation: tyres, tracks and rail (Phase 1d)

Research only, 2026-12-11. No product code, no builds. Prototypes are in `prevalidate-tyres-tracks/` (Python 3.9 and
NumPy; each runs in under 20 s; their outputs are saved beside them as `*.out`).

**Every number here is an estimate.** The estimates come from operation counts priced by stated assumptions, NumPy
timings, and Spike R's measured row costs. None was measured in the real core. Treat each as a hypothesis until the
stress bench measures it.

Designs reviewed (in `kinetic-rebuild/docs/`):
- `design/tyres.md`, `design/tyres-tracks-rail.md`, `design/tracks.md` and `design/rail.md`;
- `design/consistency.md`, `design/lod.md`, `design/lod-mechanical.md` and `design/lod-systems.md`;
- `PLAN.md` §5.3, §17 and §22.3, `fidelity.md`, and `decisions.md` §12–§25.

Other inputs:
- the core crates `kn-contact`, `kn-constraint` and `kn-physics`, read only;
- `spikes/reduced/RESULTS.md`, `contact-model.md`, `kernels-and-fleets.md` and `SYNTHESIS.md`.

---

## Verdict

The physics the designs choose is the right family. The anisotropic brush gives slip, combined slip and the aligning
moment from geometry. Janosi–Hanamoto shear works per shoe as a Dahl state. Polach creep handles rail. All of them can
reach world-class feel. The integration around them is not yet right, though, and the cost figures repeat the LOD
documents' mistake on a smaller scale.

**Cost.** The cost figures count the model's arithmetic and leave out the solver rows each contact adds.
- A tyre is about 1.7–3.3 µs a step at one substep, against the design's 0.8 µs. At the core's default of four
  substeps it is 5.7–7.3 µs.
- A crawler machine is 35–114 µs against 29–32 µs.
- A rail wheelset is 2.4–2.8 µs against 0.44 µs.

These are 2–9× optimistic, not 10–40×.

**Low speed.** The design hands off to static rows below `v_stick`, and its relaxation decays with the hub's speed.
The prototypes show that the decay creeps when the car is rocked, and the hand-off adds a force step.

**The fix:** model the tyre as a carcass spring in series with the tread's damper, `C/|V_r|`.
- It is one implicit row in each direction, used at every speed, never divided by the speed, and bounded by the
  friction ellipse.
- Its coefficients come from the last solved state.
- It is warm-started and solved in a small exact block per wheel.

With that row, a parked car on 20° holds with zero creep when undisturbed. Rocked for 60 s it settles once by 0.6 mm,
then drifts at about 0.02 mm/min.

**Five design corrections are needed before Phase 1d:**
1. `tyres.md`'s anisotropic sliding term is wrong by a factor of `r_lat`.
2. Turn slip and camber geometry are missing.
3. 0.125 m terrain cells cannot show a kerb's edge.
4. Crawler rollers as solver bodies triple the track's cost.
5. A coupled train is one island, so it runs on one core.

---

## 1. Cost

### 1.1 Method

- **Operation counts.** Each component was counted by hand: flops, divisions, square roots, `exp`, `pow`, `atan`,
  `sin`/`cos` and heightfield gathers. Each count was priced for scalar Rust f64 using the deterministic `libm` crate
  on an M4 performance core (`cost_timing.py`). The prices are assumptions, given as low and high:

  | Operation | ns |
  |---|---|
  | add, multiply or compare | 0.25–0.5 |
  | divide or square root | 1–2.5 |
  | `exp` | 8–20 |
  | `pow` | 25–60 |
  | `atan`, `sin`, `cos` | 12–30 |
  | heightfield gather (L1 hit to cache miss) | 1–25 |

- **Rows,** from Spike R's measured S1 (288 wheels with 6 rows each, at 1 substep with 4 + 1 sweeps):

  | Phase | ns a row |
  |---|---|
  | prepare | 41 |
  | one biased sweep | 55 |
  | the relaxing sweep | 58 |
  | **a row a step** | **318** |

- **Bodies,** also from S1: 1.0 ms a step for 360 bodies, about 2.8 µs a body a step.
- **NumPy timings** (vectorised, N = 8192) cross-check the order of magnitude. They are throughput figures, close to
  SIMD speed, and they hide scalar dependency chains. The machine's load was 6–7 from other agents.

### 1.2 Per contact, per 240 Hz step

| Item | Design's figure | Estimate (low .. high) | Notes |
|---|---|---|---|
| Tyre: patch query, 9 samples | (in 0.25 µs) | 0.11 .. 1.47 µs | Memory-bound. NumPy with random gathers: 0.38 µs. A tyre's samples are coherent, so about 0.3–0.5 µs is central. 16 samples (agricultural, OTR): 0.19 .. 2.6 µs |
| Tyre: tandem-cam enveloping | (in 0.25 µs) | 0.04 .. 0.08 µs | |
| Tyre: brush, combined slip, Mz, load, pressure, temperature, row coefficients | 0.40 µs | 0.13 .. 0.30 µs | Two `pow`, one `exp`, one `atan`, one `sin` |
| Tyre: thermal, gas, leak and wear | 0.15 µs | 0.05 .. 0.11 µs | Once per 240 Hz step. 60 Hz is enough (time constants ≥ 1 s) |
| Tyre: soft ground (9 Bekker `pow`, a 4-step Newton, shear) | (in 0.25 µs) | 0.49 .. 1.16 µs | `pow` dominates. A soil-exponent table per material would cut it 3–5× |
| **Tyre: solver rows** (normal, longitudinal, lateral and the hub's brake row, as one exact wheel block) | **not counted** | **1.33 µs** | 4 × 318 ns + about 60 ns for the block |
| **Tyre, road, total** | **0.80 µs** | **1.7 .. 3.3 µs** | **2–4× the design** |
| Tyre, soft ground, total | 0.80 µs | 2.2 .. 4.5 µs | |
| Tyre, road, at 4 substeps (rows ×4) | | 5.7 .. 7.3 µs | The core's `Settings::default()` is 4 substeps. Spike R used 1 |
| **Crawler machine** (2 tracks, 20 stations, 44 shoes), rollers as bodies, as the design has it | 29–32 µs | **85 .. 114 µs** | The 22 running-gear bodies alone are about 61 µs |
| Crawler machine, lean (sprocket and idler as bodies; rollers as spin states) | | 35 .. 64 µs | Rows are 20 µs at 3 a station. Lumped tangential rows (§4.4) cut that to about 8 µs |
| **Rail wheelset** (2 wheels: tread normal, 2 creep rows, a flange row on one) | 0.44 µs (75 µs / 172) | **2.4 .. 2.8 µs** | Rows are 2.2 µs. Polach itself is 0.07–0.29 µs a wheel |

**The design's mistake is the one the LOD documents made.** `tyres-tracks-rail.md` §6.2 adds the brush, the
enveloping and the thermal terms, and sets the row assembly at 0.16 ms a frame for 400 tyres, which is 0.1 µs a tyre
a step. Spike R's measured sweeps put a tyre's rows at about 1.3 µs a step at one substep. That is 13× the design's
figure, and the rows are the largest single term. The model's arithmetic was estimated about right.

Not in any line above, and larger than all of them, is what a rigid-cylinder wheel costs its vehicle today:
- **Microsteps.** A wheel spinning faster than 12 rad/s cuts its whole tree's free motion into Runge-Kutta
  microsteps: 3, 5 and 7 microsteps at 10, 20 and 30 m/s (kernels-and-fleets K5).
- **Narrow phase.** Its parry contact against the ground is also expensive.

A tyre built as a patch in the hub's frame removes both (§4.3).

### 1.3 Fleets, a 60 fps frame (4 steps)

Wall time = work / 5.1 effective P-cores (`kernels-and-fleets.md`'s measured capacity). Vehicles are separate islands
and run in parallel. The shared-frame budget for tyres, tracks and rail (`consistency.md` §3.1) is **0.40 ms average,
0.70 ms worst**.

| Scene | Work, P-core ms | Wall, ms | Against the 0.40 ms budget |
|---|---|---|---|
| 100 pickups, 400 tyres on road, all at full detail, 1 substep | 2.7 .. 5.3 | 0.52 .. 1.04 | 1.3–2.6× over |
| Same, 20 % of the tyres on mud | up to 5.7 | up to 1.11 | 2.8× over |
| Same at 4 substeps | 9.1 .. 11.7 | 1.8 .. 2.3 | 4.5–5.7× over |
| 100 pickups with LOD: 10 at full detail (240 Hz, 9 samples), 90 at LOD1 (60 Hz, 1 sample, lumped thermal) | 1.2 | 0.23 | fits |
| 20 crawler machines, rollers as bodies (design), full detail | 9.1 | 1.78 | 4.5× over |
| 20 crawler machines, lean running gear, full detail | 5.1 | 1.00 | 2.5× over |
| 20 crawler machines, lean: 2 full + 18 at LOD1 (6 stations a side, 60 Hz) | 1.0 | 0.20 | fits |
| C3: 172 rail wheelsets, contacts only | 1.9 | 0.38 if parallel, **but a coupled train is one island**, so in practice serial: about 1.9 | 4.8× over, serial |

The contacts are a small part of each vehicle's frame. A pickup is about 7.25 P-core ms a frame today, against a
target of about 1.2 (kernels-and-fleets). At full detail a pickup's four tyres add about 0.03–0.05 ms a frame.

**The tyre, track and rail budget is met only with LOD:**
- about ten vehicles at full detail near the player;
- LOD1 single-sample contacts at 60 Hz for the rest;
- the core at one substep.

---

## 2. Feel and fidelity

Prototype results are in §5. "Gap" means a gap against `fidelity.md` or `PLAN.md` §17.6a and §22.3.

### 2.1 Slip, combined slip, relaxation length

- **The isotropic brush is exact.** `tyres.md`'s closed forms match Pacejka eq. 3.11 (force) and eq. 3.39 (moment)
  to 4e-12 N and 2e-14 N·m.
- **Bug: the anisotropic sliding term.**
  - **The fault.** The sliding direction `(σ_x, r_lat σ_y) / √(σ_x² + (σ_y/r_lat)²)` makes pure lateral sliding
    saturate at `r_lat² μ F_z`. With `r_lat = 0.93` that is 0.865, not 0.93: 7 % low.
  - **The correction.** Take the sliding force along the normalised slip `ψ̂` and scale each axis by its own `μ`:
    `F_sl = μ_s/μ_0 · F_z f_sl · (μ_x ψ_x/ψ, μ_y ψ_y/ψ)`. Then the identity holds per axis (Svendenius 2007 §3.3), and
    pure lateral sliding saturates at `μ_y F_z`.
- **Against a Magic Formula reference.** The brush was fitted to the Bakker–Nyborg–Pacejka (1987) passenger-tyre
  example by its cornering stiffness and its peak.
  - **Lateral force.** RMS error over 0–12° is 2.2 %, 3.8 % and 6.4 % of the peak at 2, 4 and 6 kN. The brush peaks
    earlier at low load (6.9° against 9.4°) and later at high load (12.1° against 10.8°). That is enough for
    handling. Matching the shoulder needs the pressure-shape factor that `tyres.md` §2.2 mentions (`η_p`, a
    flatter `m = 2` profile).
  - **Longitudinal force.** Peak slip is 8–11 % against MF's 9–12 %. Good.
  - **Locked-wheel force against the peak: 0.89, against MF's 0.68.** `tyres.md`'s Savkoor values
    (`μ_∞/μ_0 = 0.78–0.84`) give too small a drop. Published locked-to-peak ratios on dry asphalt are about 0.7–0.85.
    With 0.89, VH-03's "ABS 12–18 % shorter than locked" is at risk. **Calibrate `μ_∞/μ_0` to 0.65–0.75 (dry) from
    published locked-wheel data.**
  - **Pneumatic trail.** `t₀ = a/3` gives 25 mm at 4 kN (MF: 25.5 mm), but 30 mm at 6 kN (MF: 40 mm). The trail
    falls short at high load. That is acceptable, and noted for steering feel.
- **Combined slip.** The brush's combined slip emerges correctly: `F_y` falls under braking and `|F|` stays within
  the ellipse. Compared with the Nicolas–Comstock (1972) combination of the MF curves, the brush loses lateral force
  faster in light braking, for example at 4° and κ = −0.05. That is the brush's known isotropic-coupling behaviour.
  Check it against measured combined-slip data in TY-02, not against Nicolas–Comstock.
- **Relaxation.** Backward Euler at 240 Hz on the first-order lag gives these step-steer errors:

  | Speed | Error |
  |---|---|
  | 2 m/s | 0.4 % |
  | 20 m/s | 3.5 % |
  | 40 m/s | 6.5 % |

  The gain and phase at 0.5–5 Hz sine steer are within 0.03 and 3.2° of `C/(1 + jωσ/V)`. That is good enough for
  feel. The exact exponential (zero-order-hold) factor `e^{−h V_r/σ}` in place of `1/(1 + h V_r/σ)` makes it exact
  for a constant input at the same cost. **Use it.**

### 2.2 Low speed and standstill: the main finding

These are prototype results (`tyre_slip.py` part C and `slope_hold.py`). Three things are needed together.

**1. The tyre must be one implicit row at every speed.**
- **Explicit fails.** An explicit brush force has a stability number `c_ω h / I_w` of 9 at 3 m/s and 55 at
  0.5 m/s, as `tyres-tracks-rail.md` §4.1 says, and it never stops. In the one-wheel test it ends at 0.9 m/s. The
  legacy-style car on 20° creeps **0.5 m/min**: the first game's walking crane, reproduced.
- **The series row works.** It is a carcass spring and damper (`k_c = C/σ`, `c_c`) in series with the tread's
  damper `C/|V_r|`:
  - it stops within 0.3 % of the rigid hand value;
  - it holds at exactly the static deflection `F/k_c`;
  - it needs no `v_low` and no hand-off.

  Its derivation is in §4.1.

**2. Coefficients that depend on speed come from the last solved state.**
- **What went wrong.** Taking `|v|` after the free motion folds `h g sin θ` into the tread damper. The wheel then
  creeps at a steady 0.24 mm/s.
- **The fix.** Freezing the coefficient at the last solved velocity (a W-method, as `decisions.md` §15 uses for
  ROS2) gives zero creep.

**3. Warm start, or an exact wheel block.**
- **The coupling.** The tread row and the hub's brake row are coupled through the wheel's small inertia: the car's
  mass against the wheel's inertia at the rim is 33 : 1. Gauss-Seidel contracts only 17 % a sweep.
- **Cold-started.** With 4 + 1 sweeps and no warm start the wheel creeps 3.8 m in 60 s.
- **Warm-started.** The same sweeps hold.
- **Exact block.** Converges in transients too.

**The relaxation must decay with tread transport, not with the hub's speed.**
- **The mechanism.** `tyres.md` §2.4 relaxes at `|v_x|/σ`. A parked, braked car rocked by its occupants moves its
  hubs back and forth. That relaxation then lets the tread slip a little each cycle, toward the slope:
  **1.8 mm/min**.
- **The rolling speed alone.** Using `|ω r_e|` gives 1.6 mm/min. The locked wheels pitch with the body, so they
  still roll back and forth.
- **What is right physically.** Material that rolls out of the patch and back in re-enters with its strain. Only
  *net* transport relaxes the patch.
- **The gate.** Gating the decay by the net transport over the last contact length gives **0.02 mm/min**:
  `s = clamp(∫ ω r_e dt, ±2a)`, with weight `smoothstep(|s|/2a)`. That is the same residual as hard static rows. It
  is a bounded settle of 0.6 mm in the first rocked minute, then about 1 mm an hour while forced awake. Sleeping
  removes the rest.

**Rigid sticking anchors on every tyre of one vehicle fight each other.**
- **The failure.** A velocity-level static row with a position anchor on each axle (`coulomb-pos`) crept 100 mm/min:
  the two axles' anchors on one rigid body are redundant constraints. This is the indeterminacy of `SYNTHESIS.md`
  #59. Baumgarte terms on redundant rows fight.
- **Why the series row avoids it.** The carcass compliance makes the load split unique, as `contact-model.md` §3.2
  argues for pads. The anchor of `tyres-tracks-rail.md` §3.2 step 3 is therefore wrong for tyres. The series row's
  spring *is* the anchor, and it is compliant.

**Stopping on the slope.** Braking to a stop from 2 m/s on 20° gives the same stop time and distance in both models.
The largest step in tread force after the brake ramp:

| Model | Force step | Share of the holding force |
|---|---|---|
| Hard static rows | 2.0 kN | 40 % |
| Series row | 1.0 kN | 20 % |

The remaining step is the brakes locking (their rows going from sliding to sticking), which is physical. A design with
a hand-off at `v_stick` adds a model switch on top of that.

**The parking brake on the rear axle only** holds with 0.02 mm/min of creep, front wheels free.

### 2.3 Parking on slopes

This is covered above. The series row holds while kept awake. Sleeping then needs:
- **the drive-awake fix** (`decisions.md` §25: "a drive keeping its island awake", not built);
- **a sleep test** that counts the tyre's row velocities.

**Gap:** steering at a standstill. `tyres.md` has no **turn slip and no bore (spin) torque**. Turning the wheel of a
parked car meets only the slip-angle force, and slip angle is undefined at zero speed. So parking feel and steering-
rack loads are wrong at low speed. **Add a fifth row per wheel:**
- what it is: spin about the patch normal;
- its stiffness: a torsional carcass spring;
- its damper: the tread's, as for the other directions;
- its bound: a torque of about `(3π/16) μ F_z a_eq`, where `a_eq` is the radius of the circle with the patch's area
  (Johnson 1985; `contact-model.md` §2.1 has the patch spin friction).

### 2.4 Camber and roll

**What the core does today.** Its round-contact fix works only within 1 mrad of upright (`kn-contact/src/narrow.rs`,
`SIDE = 1e-3`). Past that, a cylinder's rim is an edge: the contact jumps to the corner, and a cambered rolling wheel
loses the fix that stopped round bodies sinking.

**What follows for the tyre.**
- **Ground contact.** Its contact with terrain and decks must **not** go through parry at all. The patch query gives
  the tyre's own contact point and normal, so the 1 mrad limit does not matter there. The wheel's collider must be
  excluded from terrain and from deck pairs in the narrow phase, or both models act at once.
- **The geometry is missing.** `tyres.md` has camber thrust as an equivalent slip, `k_γ sin γ`. That is fine for
  road camber, but nothing gives the patch's geometry under camber:
  - the crown's cross-section radius (radial car tyres are about 0.5–1.5 W);
  - the lateral shift of the contact point and the change of rolling radius;
  - the overturning moment `M_x`;
  - the load moving to one shoulder, which thermal and wear should see.

  Add a toroidal cross-section, as in Pacejka 2012 ch. 10 and the Swift contact.
- **Large camber, rollover and tyres against other bodies** (a kerb's face, another vehicle) still need a collider.
  Make it a **torus**: a tube of radius `r_b` around a centre circle. Extend `ContactPoint`'s round handling from a
  constant radius to "the centre circle's point in the normal's plane, plus `r_b n`". Then a cambered wheel on a rigid
  body keeps the rolling fix.

### 2.5 Off-road soil: sinkage and bulldozing

The Wong rigid and elastic switch, Bekker compaction, Hegedus bulldozing and the multi-pass seam are the right models.
Gaps:
- **Sample layout.** `tyres.md` §5.1 lays a fixed grid over `[−a, +a]`. In deep sinkage the contact runs along the
  entry arc `r₀ θ₁`, far ahead of `a` (`θ₁ = acos(1 − z₀/r₀)`). The samples must follow the sunk contour, or the tyre
  never "sees" the soil it is bulldozing.
- **Stiffness at first touch.** The Bekker tangent stiffness `n k z^{n−1}` is infinite at zero sinkage for `n < 1`.
  Seven of Wong's eleven Table 2.3 mineral soils have `n < 1`. The normal row must cap it at the solver's rigid
  ceiling, or the first touch is singular.
- **Slip-sinkage has no cited formula.** It defers to terrain's `slip_sinkage_k`. Pick a published one, for example
  Lyasko (2010) or Ding et al. (2011). Validate it before the tyre and track use it.
- **Cost.** Soft-ground cost is dominated by `pow`. Up to 4.5 µs a tyre a step; a per-material table of `z(p)` would
  cut it.

### 2.6 Punctures and pressure

The gas law, Rhyne stiffness, the ISO 6358 orifice, permeation, bead unseating and liquid ballast are well specified.
Pressure enters cornering stiffness, contact length and rolling resistance.

Two notes:
- A loose bead ("rim slip") needs a scalar spin state between tyre and rim, with friction. It is not a new body.
- A flat tyre's rim on the ground goes through the torus collider (§2.4) or a rim row. Specify which.

### 2.7 Tracks: grouser shear and slip-sinkage

**Shear.** Discrete shoes, each a Dahl state with the exact exponential step at 240 Hz, reproduce Wong's
thrust-slip law (`track_soil.py`):

| Slip | Error against Wong's continuous closed form |
|---|---|
| 2 % | +3.6–4.4 % |
| 40 % | +1.2–1.9 % |

The error is always positive. It comes from each rigid shoe shearing as a unit from touchdown. That is a real
difference of order pitch/L, and arguably more physical than the continuous `j = i x`. **TR-01's 2 % tolerance cannot
be met at a 0.19 m pitch.** Compare against the exact shoe-sum closed form, or loosen to 5 %.

**Other results.**
- **Ripple.** Thrust ripple from shoe entry is 0.15 %.
- **Non-uniform pressure.** Peaks under the road wheels change thrust by under 1.5 %, but sinkage under a peak is
  1.8× (peak 1.5× the mean) to 3.7× (2.5×) the sinkage at mean pressure on sandy loam (`n = 0.7`). The pressure
  distribution matters for sinkage, not much for thrust, as Wong says.
- **Drawbar pull,** DP/W at 20 % slip, after compaction and Wong's internal resistance:

  | Soil | DP/W |
  |---|---|
  | Sandy loam | 0.56 |
  | LETE sand | 0.60 |
  | Clay (38 % moisture) | 0.28 |
  | Snow | 0.30 |

  These are plausible against Wong's ch. 4 figures.

**Gaps.**
- Slip-sinkage, as for tyres (§2.5).
- **Against the fidelity contract.** It says "Tracks: links on rollers over the ground model". `tracks.md` chose an
  analytic belt with shoe slots (Option B), and the catalogue still says links are solver bodies near the camera.
  Option B is right on cost: two 49-link chains cost 48–72 ms a frame. But the contract says changing depth "changes
  this page first". **The owner should re-word the contract line, or rule on it.**

### 2.8 Rail: flange contact and wheel–rail creep

The precomputed contact table, the Hertz ellipse, Polach with its spin term and falling friction, the Nadal check and
the two-point flange contact are a sound, standard set (Polach 1999 and 2005; Kalker 1990; Iwnicki 2006).

Gaps and risks:
- **Low speed.** The 0.20 m/s stiction hand-off has the same problem as the tyres'. A Polach creep row in series form
  is a pure damper, `c = G a b C₁₁ / V`, and needs no carcass spring. Its compliance `γ = V/(h G a b C₁₁)` goes to zero
  at rest, so the row becomes static friction by itself. **Drop the hand-off.**
- **A coupled train is one island.** Couplers are joints, so the 42-vehicle train with about 300 bodies runs on
  **one core**. Spike R's S1 (a 360-body train) is 1.0 ms a step, so C3 is likely 5–6 ms a frame serial before any
  rows. Its stated total budget is 4.0 ms. **Measure C3 on the Ω core before building `kn-rail`.**
- **Table range.** The contact table covers `y ∈ ±15 mm`. That is fine with a `Derailed` state, but the switch must be
  continuous in force (flange climb). RL-04 tests it.

### 2.9 Gaps against the fidelity contract, collected

| Contract item | Gap | Fix |
|---|---|---|
| Tyres: "slip, load, pressure, temperature, wear, puncture"; never "grip that ignores load or pressure" | Covered. But 1. lateral saturation is 7 % low (§2.1); 2. there is no turn slip or bore torque (§2.3); 3. there is no camber geometry or shoulder load (§2.4); 4. the locked-wheel drop is too small (§2.1) | Corrections 1–4 in §6.3 |
| §17.6a: "a tyre with real shape and width meets the ground (kerbs, steps), never one ray" | 0.125 m terrain cells cannot hold a kerb's vertical face: a 10 cm kerb becomes a 38° ramp. Schmeitz's tandem cams need the road profile at centimetre spacing | `PatchQuery` must also return the road's edge geometry from the world's road meshes (`world-roads.md`): line features, sampled finely near the edge |
| §17.6a: "true static friction, so a parked machine never walks" | The design's hand-off and hub-speed relaxation creep (§2.2) | The series row |
| Tracks: "links on rollers" | Option B is not links (§2.7) | An owner decision |
| Rail: "a vehicle held to a path by code" (never) | No gap: the contact table is contact geometry, with lateral freedom, flange climb and derailment | — |
| §17.6a: "a track can come off its idler" | Covered (`tracks.md` §6) | — |
| `PLAN.md` §17.6a: wheel speed sensors read from their tone ring | Needs the wheel's spin as a real state, which it is | — |

---

## 3. Determinism and stability

**Stability at 240 Hz.**
- **The series row is unconditionally stable.** Its compliance `γ` is always positive. The implicit spring, damper
  and tread damper make the Gauss-Seidel or block system positive definite.
- **Partial sliding** uses the brush's **secant** `C_sec = F_ss(κ)/κ`, which is never negative, not its tangent.
  Past the peak the tangent is negative and would make `γ` negative.
- **Falling friction** past the peak, `μ_s(v_s)`, enters through the bound, lagged one step. Its effective negative
  damping is `h · dμ/dv · F_z r² / I_w ≈ 0.07 ≪ 1`, so it is stable.
- **Low speed and standstill are exactly where this row is best.** `1/c_s = |V_r|/C` goes to zero, and the row
  becomes a Catto soft constraint with physical `(k_c, c_c)`. Prototype part C stops at the hand value from 10 m/s
  and 1 m/s with no velocity sign flips above 1e-5 m/s. Slope holds converge to `|v| < 1e-16`.
- **Radial stiffness** stays below the core's 60 Hz soft-contact ceiling (`contact-model.md` §3):

  | Case | Natural frequency |
  |---|---|
  | Car (`K_z ≈ 0.2 MN/m`, about 40 kg unsprung) | about 11 Hz |
  | Truck (1.4 MN/m, 250 kg) | 12 Hz |
  | Truck rim bottoming (12 MN/m) | 35 Hz |

  These are physical compliant rows, resolved at 240 Hz. Rail's Hertz contact (about 95 Hz) stays rigid, as
  `rail.md` says.
- **Crawler stations:** cap the Bekker tangent (§2.5).
- **Explicit forces are never stable here.** Wheel spin under a brush has a stability number of 9 at 3 m/s and 277
  at 0.1 m/s. Polach at 0.5 m/s is 55. Neither may ever be an applied force. The design already says this, and the
  prototype confirms it.

**Determinism at any thread count.** All of the models are deterministic, under these conditions:
- **Saved state.** Each tyre's carried state goes into the full-state hash and the save:
  - the carcass deflections or ground anchors;
  - the transport gate `s`;
  - the frozen coefficients' source velocity;
  - the three temperatures, air mass, tread and cuts.

  Each track's carried state goes there too:
  - each shoe's `z` and the belt's phase;
  - grease volume, recoil and wear.

  So does each rail wheel's state:
  - wheel flats and rail-head contamination.

  `decisions.md` §25 already hashes the full state; these join it.
- **Maths and order.** Transcendentals come from `kn_math::det`/`libm`. The order within each wheel block is fixed.
  The friction-ellipse clamp is a fixed formula (a `sqrt` and a scale).
- **Phases.** The patch query reads terrain in a read-only phase. Commits are applied after every island, sorted by
  `(patch, body, sub)`. `tyres-tracks-rail.md` §4.3 already has this.
- **Islands.** A vehicle is an island. Islands are written back in a fixed order (Spike R: bit-identical at 1 and 10
  threads).
- **The risk:** the narrow phase's exclusion of the wheel collider from terrain and decks must be decided by the
  pair's kinds, never by timing.

---

## 4. Integration with the reduced-coordinate core

**What the core has today** (`kn-constraint/src/rows.rs`):
- contact `Normal` and `Friction` rows (two box-clamped tangents);
- `Limit`, `Bounded { max }` (dry joint friction), `Equality`;
- `Rope`, which is one-sided with an implicit spring and damper: `J v + β C/h + γ λ ≥ 0`.

**What it lacks.** There is no `ExternalRow` and no `BodyDamping`; those hooks are only in the designs. The `Rope` row
already has the form a compliant tyre row needs.

### 4.1 The tyre as rows, not applied forces

One direction, in the patch frame. It is the rim point's slip velocity `J v = v_sr`, the hub's velocity plus spin.
- **The two elements.** The carcass is a spring and damper `(k_c, c_c)`. In series with it is the tread, a damper
  `c_s = C/|V_r|`.
- **The relaxation length follows.** In steady state the force is `C κ`. The relaxation length is `σ = C/k_c`, which
  is Pacejka's first-order model (2012, §7.2) with the parameters `tyres.md` already defines.
- **Discretised over a substep `h`,** with the coefficients frozen from the last solved state:

```text
J v + γ λ + b = 0,      γ = 1/(h (h k_c + c_c)) + |V_r| / (h C_sec),      b = k_c u₀ / (h k_c + c_c)
|λ| bounded by the friction ellipse (μ_x, μ_y) · μ_s(v_s)/μ_0 · λ_n        (coupled x–y, exact ellipse)
after the solve:  G = −λ/h,  u₁ = (h G + c_c u₀)/(h k_c + c_c)              (or u from positions, below)
```

The terms:
- `λ` is the row's impulse on the vehicle.
- `C_sec` is the brush's secant at the last step's transient slip `κ_t = u/σ`. Using it gives Pacejka's nonlinear
  relaxation. It also makes `σ` shrink as slip grows, as measured tyres do.
- `V_r` is the rolling transport speed `|ω r_e|`, weighted by the net-transport gate (§2.2).

**Properties:**
- the row is never divided by speed, so it needs no `v_low` and no `κ` singularity;
- one row covers parking, creeping, rolling and sliding, with no mode switch;
- the force is continuous because `λ` is warm-started;
- the steady state reproduces the brush curve exactly.

**The anchor.** It can be kept at position level: an anchor on the ground that moves only by the tread's slip. Then
`u = X(q) − anchor`, where `X` is the hub's position along the ground plus the arc turned, `r φ`. In the prototype
this changed the result by under 0.1 mm, so either form will do. The position form is safer for long holds, and it is
what the save and the hash keep.

**Rows per wheel:**

| Row | Kind | Where it comes from |
|---|---|---|
| Normal | compliant, one-sided (a `Rope`-style β, γ) | `K_z(p)` from Rhyne and the gas law; tyre damping; rim bottoming as a second, stiffer one-sided row |
| Longitudinal | series, bounded by the ellipse | brush `C_κ` |
| Lateral | series, bounded by the ellipse | brush `C_α`, ply-steer, conicity, camber as slip |
| Spin (turn slip) | series, torsional, bounded | §2.3 |
| Hub brake | `Bounded` on the hub's joint coordinate | brake clamp × pad μ × radius |

**The wheel block.**
- **Why.** The tread and brake rows contract only 17 % a sweep when solved separately. In the Ω core the tyre rows
  are single-link rows on the wheel's link against a static ground (or a deck body), the same kind as Spike R's
  batched wheel rows.
- **What.** Solve the four tyre rows and the hub's `Bounded` row as **one small exact block per wheel**, as Spike R
  solves its per-face normal blocks (enumerated active sets, box and ellipse bounds).
- **Correlation.** Spike R skips a block when its rows are 90 % correlated, for example a rigid wheel's two edge
  points. The tyre's rows are orthogonal in the patch frame, so the block is well posed.
- **Joint blocks.** The hub's brake row moves from the tree's joint block into the wheel block. The drivetrain's
  shafts and differentials stay in the tree's joint blocks.

### 4.2 What the core must add first

These are preconditions, in this order.
1. **A series friction row kind:** `Rope`'s `(β, γ)` form on friction rows, with a coupled x–y ellipse bound. It
   replaces the planned `BodyDamping` hook, which is unnecessary.
2. **The wheel block,** with the hub's `Bounded` row moved into it.
3. **Warm start of these rows,** which the core already does for contacts and joints. Frozen coefficients come from
   the last solved state.
4. **Narrow-phase exclusion:**
   - a tyre-bearing wheel's collider never pairs with terrain or decks; those go through the patch query and the
     `DeckSurface` adapter;
   - it still pairs with everything else, through the torus collider of §2.4.
5. **K5:** the axisymmetric wheel's spin must not split substeps or Runge-Kutta microsteps.
   - **How:** extend `step.rs`'s rule from "a shaft spinning on its own axis that nothing touches" to "touched only
     by patch rows". The rows are formulated in the hub's frame, so they are valid at any spin.
   - **The payoff:** this is the biggest win for vehicles: 3–5× on a moving vehicle's free motion (kernels-and-fleets).
6. **The drive-awake fix** and a sleep test over the patch rows, so a parked vehicle sleeps.

**The `DeckSurface` adapter** (`tyres-tracks-rail.md` Q5) is not "about 40 lines". It needs ray or shape queries
against the deck body's collider for each sample: 9–16 parry queries at about 0.3–1 µs each, so 3–15 µs a tyre on a
deck. Budget it as a separate path.

### 4.3 Why the patch replaces the rigid-cylinder contact

Today a wheel is a parry cylinder:
- two edge points, three box-cone rows each, so 6 rows;
- its contact anchors are material points, which travel 0.24 rad round the rim each substep at 57 rad/s
  (kernels-and-fleets K5);
- its round fix is valid only within 1 mrad of camber.

The patch fixes all three:
- it gives one contact point in the hub's non-rotating frame;
- it has 4–5 rows instead of 6;
- camber geometry comes from the tyre's own cross-section.

### 4.4 Tracks

**Bodies.**
- **Solver bodies:** the track frame or frames (with the dozer's equaliser bar), the sprocket (a revolute joint
  driven through the final drive's shafts), and the idler (a prismatic joint on its recoil spring and grease
  cylinder; the cylinder is a fluid-network actuator).
- **Not bodies: the rollers.** Make them spin states of `kn-track`, at belt speed over roller radius, unless a roller
  seizes. A seized roller becomes a bounded drag row on the frame. This saves about 18 bodies, or 50 µs a step, per
  machine. A roller's spin is still drawn from the solver's own values (the contract's "moving parts").

**The belt** is a reduced coordinate tied to the sprocket's spin, `s_belt = ∫ ω_s r_s,eff dt`, with polygonal ripple.

**Rows per track:**

| Rows | What they carry |
|---|---|
| One compliant normal row per station (10) | Bekker's capped tangent, carrying the NTVPM pressure distribution, multi-pass and pitch |
| Three lumped tangential rows | Longitudinal, lateral, and yaw moment about the track's centre. Their force and Jacobian come from the shoe integral: `∂F/∂v_frame`, `∂F/∂ω_frame` and `∂F/∂v_belt`, from each shoe's Dahl tangent `τ_max/K · (1 − z/K)`, in series form. The longitudinal row couples the frame and the sprocket |

That is 26 rows a machine instead of 60. Skid steering's moment and shifting turn centre emerge from the shoe
integral, as `tracks.md` §5 says, and the yaw row makes them implicit.

**Static friction.** A track at rest is the series row with `c_s → ∞` again: the soil's elastic shear spring holds the
machine on 30°. `tracks.md` TR-06 tests it.

### 4.5 Rail

**Bodies.** Wheelsets are bodies in each bogie's tree, on primary suspension joints.

**Rows per wheel:**
- a rigid one-sided tread normal;
- two series creep rows (pure damper, `γ ∝ V`) with Polach's force as the bound and secant;
- a spin-creep moment row only if the flange's spin matters (it does at the flange; 2 m⁻¹);
- a rigid one-sided flange row when the contact table says two-point contact.

**Brake blocks** are `Bounded` rows on the wheelset's spin, in its wheel block. **Couplers** are joints with slack
limits (rigid limit rows), as `rail.md` §5 has them.

---

## 5. Prototype results

### 5.1 `tyre_slip.py`: single wheel, against published curves

| Check | Result |
|---|---|
| Isotropic brush against Pacejka 3.11 and 3.39 | 3.6e-12 N; 2.1e-14 N·m |
| Pure lateral saturation, `r_lat = 0.93` | as written: 0.865; corrected: 0.930 (expected 0.930) |
| `F_y(α)` against MF (Bakker 1987), RMS over 0–12°, as % of peak | 2 kN: 2.2 %; 4 kN: 3.8 %; 6 kN: 6.4 % |
| Peak slip angle, MF against brush | 9.4° / 6.9°; 9.4° / 9.0°; 10.8° / 12.1° |
| `F_x(κ)` peak slip, MF against brush | 11.9 / 10.9 %; 10.4 / 9.1 %; 9.2 / 8.1 % |
| Locked-wheel force / peak, MF against brush (Savkoor 0.80) | 0.68–0.70 / 0.89 |
| `t₀`, MF against `a/3` | 14.6 / 17.9 mm; 25.5 / 25.0 mm; 40.0 / 30.1 mm |
| Step steer, backward Euler at 240 Hz, against `e^{−s/σ}` | 0.4 % (2 m/s), 3.5 % (20 m/s), 6.5 % (40 m/s) |
| Sine steer, gain and phase against `C/(1 + jωσ/V)` | within 0.025 and 3.2° from 0.5 to 5 Hz, 5–20 m/s |

### 5.2 `tyre_slip.py` part C: one braked wheel, quarter mass 400 kg, 240 Hz

| Model | Stop from 10 m/s (hand value 6.51 m) | Hold, 20° push, 60 s |
|---|---|---|
| Explicit brush and brake (the first game's way) | never stops (0.94 m/s at 10 s) | 109 m |
| Explicit brush, brake as a row | never stops (0.26 m/s) | −0.34 m (unstable) |
| Series row, cold start, 4 + 1 sweeps | 6.49 m | 3.79 m (Gauss-Seidel residual) |
| **Series row, warm start, 4 + 1 sweeps** | **6.49 m** | **2.84 mm = the static deflection** (hand value 2.52 mm), `|v| 7e-17` |
| Series row, exact block | 6.49 m | 2.57 mm |
| Series row, exact block, coefficient after the free motion | 6.49 m | 16.9 mm, creeping at 0.24 mm/s |

### 5.3 `slope_hold.py`: a 1.5 t planar car on 20°, μ 0.9, both axles braked, 60 s

Creep is the least-squares slope over 10–60 s.

| Tread model | Undisturbed: drift, creep | Rocked (1.5 kN·m at 1.3 Hz, 800 N at 2.1 Hz): drift, creep |
|---|---|---|
| Legacy explicit brush | 497 mm; 506 mm/min | 496 mm; 504 mm/min |
| Velocity static rows (hard Coulomb) | 0.0 mm; 0 | 0.61 mm; 0.018 mm/min |
| Static rows + position anchors on both axles | 95 mm; 100 mm/min (redundant anchors fight) | 101 mm; 103 mm/min |
| Series row, relaxing at the hub's speed (`tyres.md` §2.4) | 0.0 mm; 0 | 2.34 mm; 1.76 mm/min |
| Series row, relaxing at the rolling speed | 0.0 mm; 0 | 2.19 mm; 1.61 mm/min |
| **Series row, rolling speed with the net-transport gate** | **0.0 mm; 0** | **0.63 mm; 0.019 mm/min** |
| Same, with the anchor at position level | 0.0 mm; 0 | 0.63 mm; 0.020 mm/min |
| Rear axle braked only, gated series | | 6.2 mm total (settles on the free front tyres); 0.020 mm/min |
| Stopping from 2 m/s on the slope: largest force step after the brake ramp | static rows: 40 % of the holding force; series: 20 % | |

Over 300 s, the gated series row and the static rows both drift 0.016–0.017 mm a minute after the first minute. That
is bounded, about 1 mm an hour while forced awake.

### 5.4 `track_soil.py`: a 20 t crawler

Two tracks, 0.6 m × 3.6 m, 45.4 kPa mean pressure, 0.19 m pitch.

| Soil (Wong Table 2.3; K assumed) | Sinkage | R_c / W | Thrust error, shoes against Wong, 2 % → 40 % slip | DP/W at 20 % slip |
|---|---|---|---|---|
| LLL sandy loam, 15 % moisture (K = 2.5 cm) | 6.6 mm | 0.001 | +3.6 → +1.2 % | 0.56 |
| LETE sand (K = 2.5 cm) | 2.3 mm | 0.000 | +3.6 → +1.2 % | 0.60 |
| Thailand clayey soil, 38 % moisture (K = 6 cm) | 4.0 mm | 0.001 | +4.4 → +1.9 % | 0.28 |
| Snow, US (K = 4 cm) | 391 mm | 0.042 | +4.1 → +1.6 % | 0.30 |

With pressure peaks under 7 road wheels (peak 1.5× and 2.5× the mean), thrust falls under 1.5 %. The shoes follow the
non-uniform integral within +2.0 to +2.9 %, the same entry bias as before. Sinkage under a peak is 1.8× and 3.7× the
sinkage at the mean pressure.

---

## 6. Recommendations

### 6.1 The models to build

1. **Tyre force:**
   - the corrected anisotropic parabolic brush (§2.1), with `C_κ` and `C_α` from load and pressure;
   - load-sensitive `μ`;
   - Savkoor sliding friction, recalibrated so locked-to-peak is 0.65–0.75 dry;
   - the closed-form `M_z` plus the carcass scrub moment.
2. **Tyre dynamics:** the series row (§4.1) in longitudinal, lateral and turn-slip directions.
   - It relaxes with the gated rolling transport, with the zero-order-hold factor.
   - Its coefficients are frozen from the last solved state.
   - It is bounded by the exact friction ellipse.
   - It sits in one exact wheel block with the normal row and the hub's brake.
   - No `v_stick`, no `v_low`, no hand-off.
3. **Tyre vertical behaviour:** a compliant one-sided row from Rhyne `K_z(p)` and the gas law, plus a rim-bottoming
   row. Geometry comes from a toroidal cross-section (contact shift, rolling radius, `M_x`), and the collider is a
   torus for non-ground contacts.
4. **Tyre on the ground:** the patch query and tandem cams, with road edges from the world's road geometry. Its
   samples follow the sunk contour on soft ground. Soft-ground `z(p)` comes from a table per material.
5. **Thermal, gas and wear** as designed. Run them at 60 Hz, not 240.
6. **Track:**
   - discrete shoe slots with the exact Dahl step and grouser side shear;
   - station normal rows with a capped Bekker tangent;
   - three lumped tangential rows per track;
   - real sprocket and idler bodies, and rollers as spin states;
   - catenary and grease tension; de-tracking as designed.
7. **Rail:**
   - the contact table, the Hertz ellipse and Polach as series creep rows (a pure damper);
   - rigid tread and flange rows, and brake blocks in the wheel block;
   - the Nadal state switch.

### 6.2 The order

1. **The core's preconditions** (§4.2): the series row kind, the wheel block, the narrow-phase exclusion, K5 and the
   drive-awake fix. Measure each in the stress bench.
2. **A tyre on flat rigid ground** (one sample, no terrain): brush, series rows and vertical behaviour. Gate it on the
   low-speed tests (L1–L6 below) **before anything else**, because this is where the first game failed.
3. **Handling on flat ground:** VH-01 (ISO 3888), VH-02 (ISO 4138), VH-03 (braking) and VH-05 (slope), on a
   pickup-scale vehicle in the Ω core. Measure each tyre's cost against the 2.5 µs target.
4. **The patch query and enveloping** on rigid terrain with kerb edges (TY-07).
5. **Thermal, gas, wear and puncture** (TY-03 to TY-05).
6. **Soft ground** (TY-06, VH-04), after the terrain crate exists.
7. **Tracks** (TR-01 to TR-06), then the C2 scene.
8. **Rail.** Measure C3's single island on the Ω core first, then build `kn-rail` (RL-01 to RL-06).
9. **LOD1 contacts** (one sample at 60 Hz; six stations a side; single-point Polach), with far-and-back conservation
   tests. Then run the C1, C2 and C4 fleet budgets.

### 6.3 Acceptance tests (new or changed)

Each test is written to fail first, as the project's rules require.

| ID | Test | Pass |
|---|---|---|
| TY-01a | Anisotropic saturation | pure lateral sliding force = `μ_y F_z` within 1e-9; the isotropic identity per axis |
| TY-02 | Combined slip against **measured** data (Pacejka 2012 ch. 4 figures, or a published flat-track set), not a combination formula | ≤ 8 % on `F_y` at α = 4° and 8° across κ ∈ [−0.3, 0] |
| L1 | One wheel stops from 10 m/s and from 1 m/s under a brake | within 1 % of the rigid hand value; no velocity sign flip above 1e-5 m/s after the stop |
| L2 | One wheel held against a 20° push for 60 s | displacement = the static deflection `F/k_c` within 0.5 mm; `|v| < 1e-9` m/s |
| L3 | A car on 20°, kept awake, rocked as in §5.3, all brakes; then rear brakes only | after 10 s, creep ≤ 0.05 mm/min; total ≤ 1 mm after the first settle |
| L4 | Stopping on the slope | no force step from a model switch: the step in tread force at the stop ≤ the brake-locking step alone |
| L5 | Hill start: brakes released while drive torque ramps | rollback ≤ 5 mm; no velocity sign chatter |
| L6 | Parking steer: the steering wheel turned at standstill | rack force matches the bore-torque hand value within 15 %; the patch does not walk |
| TY-R1 | Step and sine steer, 2–40 m/s, 0.5–5 Hz | step ≤ 1 % (zero-order hold); gain ≤ 2 %, phase ≤ 2° |
| TY-C1 | Camber 0–15° on a flat road: contact shift, `M_x`, camber thrust | against the toroidal hand values and Pacejka's `k_γ` range |
| TY-07 | Kerb mount at 15 km/h, 10 cm kerb | as designed, but the kerb comes from road edge geometry, not terrain cells |
| TR-01 | Thrust-slip against Wong | ≤ 5 % against the continuous closed form, **or** ≤ 1e-6 against the exact shoe-sum closed form (the design says 2 %) |
| TR-06 | 30° hold, awake and rocked by the house slewing | same criteria as L3 |
| RL-L1 | A wheelset braked to a stop on a 2 % grade, and held | no stiction hand-off; creep as L3 |
| D1 | 100 pickups driving a course, and 4 crawlers, on 1 and 10 threads | full-state hashes equal (the tyre and track state included) |
| P1 | Cost in the stress bench | a tyre on road ≤ 2.5 µs a step at 1 substep; 400 tyres with LOD ≤ 0.40 ms a frame; a lean crawler ≤ 60 µs a step |

### 6.4 Corrections to the design documents

`tyres.md`:
1. **§2.3, sliding force:** replace the σ-based direction with per-axis `μ` along `ψ̂` (§2.1). As written it is 7 %
   low laterally at `r_lat = 0.93`.
2. **§2.1, cost table:** "about 0.40 µs" is the force arithmetic only. A tyre is about 1.7–3.3 µs a step with its
   rows at one substep, and 5.7–7.3 µs at four.
3. **§2.4, relaxation:**
   - relax at the **rolling transport** speed `|ω r_e|`, gated by net transport over `2a`, not `|v_x|`;
   - write it as the series row of §4.1, with no hand-off to stiction rows;
   - use the zero-order-hold factor;
   - `σ` follows the secant `C_sec/k_c`.
4. **§2.3:** drop `κ = …/max(|v_x|, v_low)` and the `1 + κ` guard from the solver path. The row needs neither. Keep
   them only for telemetry.
5. **§2.3, Savkoor:** `μ_∞/μ_0 = 0.78–0.84` gives locked/peak of 0.89, too high for VH-03. Recalibrate it from
   published locked-wheel data (0.65–0.75 dry).
6. **Add turn slip / bore torque** (a fifth row per wheel) for parking and steering-rack loads.
7. **Add camber geometry:**
   - a toroidal cross-section with its crown radius;
   - contact shift, rolling radius and `M_x`;
   - shoulder load for thermal and wear;
   - a torus collider for rollover and contact with rigid bodies.
8. **§5.1, kerbs:** 0.125 m cells cannot represent a kerb face. `PatchQuery` must carry road edges from the world's
   geometry, sampled finely near edges, as Schmeitz's cams assume.
9. **§5.2, soft ground:**
   - samples must follow the sunk contour (the entry arc), not `±a`;
   - cap the Bekker tangent at first touch (`n < 1`);
   - cite a slip-sinkage formula;
   - tabulate `z(p)` per material for cost.
10. **§2.3, pneumatic trail:** `a/3` underestimates the trail at high load (30 against 40 mm at 6 kN on the MF
    reference). Note it for steering feel, or use the `m = 2` pressure profile.

`tyres-tracks-rail.md`:

11. **§3.2:** replace the `v_stick` hand-off and the Cline–Pai sticking anchors with the series rows.
    - Rigid anchors on every tyre of one body are redundant and fought in the prototype (100 mm/min).
    - State what the hold needs: warm start, frozen coefficients and the wheel block.
12. **§4.1–4.2:** `BodyDamping` and `ExternalRow::Compliant` do not exist in the core. Use a series friction row
    kind on `Rope`'s `(β, γ)` form, with a coupled ellipse bound. Remove `BodyDamping` from the plan.
13. **§6.2:** C1's "about 0.38 ms a frame" is about 0.5–1.1 ms wall at full detail and one substep (1.8–2.3 ms at
    four). It meets `consistency.md`'s 0.40 ms only with LOD: about ten vehicles at full detail.
14. **§6.2:** C3's "0.15 ms a frame" is about 1.9 ms of contact work alone. A coupled train is **one island**, so it
    runs serially, and Spike R's S1 suggests 5–6 ms a frame for the train's bodies. Re-budget it, or plan to split
    the train.
15. **§9.2 Q3:** use the exact friction ellipse, coupled in the wheel block. Combined slip needs it, and an octagonal
    bound distorts it.
16. **§9.2 Q5:** the `DeckSurface` adapter costs 3–15 µs a tyre (9–16 parry queries), not "about 40 lines" of cost.

`tracks.md`:

17. **§7, cost:** 29–32 µs a machine leaves out the rows and the running gear. With 22 roller bodies it is 85–114 µs.
    Lean (rollers as spin states, lumped tangential rows) it is about 35–64 µs.
18. **§2:** put the rollers' spin in `kn-track` state, not solver bodies. Seizure becomes a bounded drag row.
19. **§2 against `fidelity.md`:** the contract says "links on rollers". Option B is an analytic belt with shoe
    slots. The owner should re-word the contract, or decide.
20. **TR-01's 2 % tolerance** is unreachable at a 0.19 m pitch. Discrete shoes read 1.2–4.4 % high, a real rigid-shoe
    effect. Use 5 %, or the shoe-sum closed form.
21. **§4.1:** cap the station's Bekker tangent stiffness at the solver's ceiling.

`rail.md`:

22. **§2.2, cost:** 0.08 µs a patch is the Polach arithmetic. A wheelset is about 2.4–2.8 µs a step with its rows.
23. **The 0.20 m/s stiction hand-off:** replace it with series creep rows (a pure damper; `γ → 0` at rest).
24. **Measure C3** on the Ω core before building the crate. It is one island.

`lod.md` and `lod-systems.md`:

25. **`WU_0`:** a tyre costs about as much as a link (about 2–3 µs a step against a body's 2.8 µs), not 8/12 of
    one. Calibrate every work unit from the bench, as `kernels-and-fleets.md` already says for vehicles.

`consistency.md` §3.1:

26. **The 0.40 / 0.70 ms budget for tyres, tracks and rail holds only with LOD and a one-substep core.** Note that
    condition beside the row.

---

## 7. References

- Bakker, E., Nyborg, L. and Pacejka, H. B. (1987). Tyre modelling for use in vehicle dynamics studies. SAE 870421.
- Bekker, M. G. (1969). *Introduction to Terrain-Vehicle Systems*. University of Michigan Press.
- Canudas-de-Wit, C., Tsiotras, P., Velenis, E., Basset, M. and Gissinger, G. (2003). Dynamic friction models for
  road/tire longitudinal interaction. *Vehicle System Dynamics* 39(3), 189–226.
- Catto, E. (2024). Solver2D, soft step. Box2D technical notes.
- Ding, L., Gao, H., Deng, Z. et al. (2011). Experimental study and analysis on driving wheels' performance for
  planetary exploration rovers moving in deformable soil. *Journal of Terramechanics* 48(1). (A slip-sinkage
  candidate; verify before use.)
- Iwnicki, S. (ed.) (2006). *Handbook of Railway Vehicle Dynamics*. CRC Press.
- Janosi, Z. and Hanamoto, B. (1961). The analytical determination of drawbar pull as a function of slip for tracked
  vehicles in deformable soils. Proc. 1st ISTVS conference, Turin.
- Johnson, K. L. (1985). *Contact Mechanics*. Cambridge University Press.
- Kalker, J. J. (1990). *Three-Dimensional Elastic Bodies in Rolling Contact*. Kluwer.
- Lyasko, M. (2010). Slip sinkage effect in soil–vehicle mechanics. *Journal of Terramechanics* 47(1). (A
  slip-sinkage candidate; verify its form before use.)
- Nicolas, V. T. and Comstock, T. R. (1972). Predicting directional behavior of tractor semitrailers when wheel
  anti-skid brake systems are used. ASME paper 72-WA/Aut-16.
- Pacejka, H. B. (2012). *Tire and Vehicle Dynamics*, 3rd ed. Butterworth-Heinemann. Ch. 3 (brush), 4 (Magic
  Formula), 7 (transients, relaxation), 10 (enveloping, contact geometry).
- Polach, O. (1999). A fast wheel–rail forces calculation computer code. *Vehicle System Dynamics* 33 (suppl.).
  Polach, O. (2005). Creep forces in simulations of traction vehicles running on adhesion limit. *Wear* 258.
- Schmeitz, A. J. C. (2004). *A Semi-Empirical Three-Dimensional Model of the Pneumatic Tyre Rolling over Arbitrarily
  Uneven Road Surfaces*. PhD thesis, TU Delft.
- Svendenius, J. (2007). *Tire Modeling and Friction Estimation*. PhD thesis, Lund University.
- Wong, J. Y. (2008). *Theory of Ground Vehicles*, 4th ed. Wiley. Ch. 2 (terrain values, Table 2.3; shear) and ch. 4
  (tracked vehicles).
- Wong, J. Y. and Preston-Thomas, J. (1988). Parametric analysis of tracked vehicle performance using an advanced
  computer simulation model (NTVPM). *Proc. IMechE Part D* 202(2).

Coefficient sets used as references (the Bakker 1987 MF example, Wong's Table 2.3 soils) were reproduced from memory
of their published values. Verify them against the sources before any test uses them as an oracle. Clean room: no
code or data from any game; no third-party code in the prototypes.
