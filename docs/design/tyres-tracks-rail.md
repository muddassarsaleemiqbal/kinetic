# Tyres, tracks and rail contact design

Master architecture and cross-cutting specification for Kinetic's ground and rail contact core (Phase 1d; plan sections
5.3, 5.3b, 12.1, 17.6, 17.6a, 17.7, 22.3 and 23).

To keep every design document focused and well under 800 lines, the three domain physics specifications live alongside
this hub:

| Document | Scope | Key model chosen |
| --- | --- | --- |
| **[`tyres.md`](tyres.md)** | Pneumatic tyres across all 8 catalogue classes (`kn-tyre`) | Anisotropic parabolic brush model (Pacejka; Svendenius; Gim), 3-node thermal network, ideal-gas spring + Rhyne stiffness + puncture/unseating/ballast, tandem-cam multi-sample enveloping, ETRTO/ISO/TRA sizing, Wong rigid/elastic soft-ground seam |
| **[`tracks.md`](tracks.md)** | Steel & rubber crawler tracks (`kn-track`) | Real links on rollers at full detail (the signed fidelity contract), with a hybrid discretised-shoe belt as the LOD tier (real sprocket/idler/frame bodies, NTVPM non-uniform road-wheel pressure, Dahl–Janosi–Wong grouser shear, Steiling/Wong skid steering, catenary grease-adjuster recoil & flange-climb de-tracking) |
| **[`rail.md`](rail.md)** | Wheel–rail contact, couplers & track network (`kn-rail`, `kn-rail-network`) | Precomputed 1D S1002/conical contact LUT with two-point flange contact, Hertzian ellipse, Polach (1999/2005) creep forces, dry/wet/leaves/sanding adhesion & wheel flats, Nadal flange-climb derailment, UIC/AAR couplers & draft gear, clothoid/switch graph |
| **[`terrain.md`](terrain.md)** | Shared terrain & soil core (`kn-terrain-*`, Phase 1c) | `PatchQuery` / `PatchSample` / `PatchCommit` seam consumed by `kn-tyre` and `kn-track` |

**Hardware target:** Apple M4 Mac mini (10 CPU cores: 4P + 6E; 16 GB unified memory), 60 fps (16.7 ms frame) with the
simulation stepped at 240 Hz (4 steps/frame), total game memory under 6 GB.

**Clean-room rule:** Every model, formula and reference figure comes from published mechanics literature and
international standards (ISO, ETRTO, TRA, EN, UIC, AAR, SAE, OECD). Nothing is derived from any other game.

---

## 1. Legacy crate audit summary

Both legacy crates (`crates/kn-tyre` and `crates/kn-tracks` in the first game) were audited line by line (full
module-by-module tables live in [`tyres.md` §1](tyres.md#1-audit-of-the-legacy-kn-tyre-crate) and
[`tracks.md` §1](tracks.md#1-audit-of-the-legacy-kn-tracks-crate)):

- **Keep & extend:**
  - `kn-tyre`: Ideal-gas pressure + NHTSA permeation + ISO 6358-1 choked/subsonic orifice (`inflation.rs`), Rhyne vertical
    stiffness & rim bottoming (`construction.rs`), Schallamach–Turner abrasive wear & ADAC wet-grip decay (`wear.rs`),
    Horne–Gengenbach hydroplaning onset (`surface.rs`), Grosch/Farroni `GripWindow` shape (`thermal.rs`).
  - `kn-tracks`: ISO 606 sprocket pitch + catenary top-run sag + grease/recoil equilibrium + drive/reverse span tensions
    (`gear.rs`, `chain.rs`), exact exponential passive Dahl bristle form of Janosi–Hanamoto (`shear.rs`), Wong closed-form
    validation references (`theory.rs`).
- **Drop & replace:**
  - `kn-tyre`: Empirical Magic Formula (`formula.rs`, `forces.rs`) → physical anisotropic brush model; explicit standstill
    spring + giant `standstill_damping` hack (`transient.rs`) → the series row at every speed (§3.2); static `Ground` enum &
    one-size-fits-all class stiffness (`class.rs`) → `PatchSample` + ETRTO/TRA generator; add missing 3-node thermal ODE.
  - `kn-tracks`: Duplicated soil tables (`soil.rs`, `terrain.rs`) → `kn-terrain-contact` seam; standalone single-body 6×6
    solver (`solve.rs`) → direct `kn-physics` multibody rows; fake upwind station rut advection → persistent fine-patch
    ruts; add rubber tracks, pin/bush pitch wear and de-tracking.
  - **Rail:** Brand new to the rebuild (no legacy crate).

---

## 2. Alignment with `terrain.md` and answer to Open Question 6

[`terrain.md` §5](terrain.md#5-interface-to-wheels-tracks-and-feet-docsdesigntyres-tracks-railmd-seam) defines the
allocation-free `PatchQuery` → `PatchSample` → `PatchCommit` seam on 0.125 m fine terrain cells, and raises **Open
Question 6**: *whether the fixed 16-sample stack array in `PatchQuery` covers wide/dual agricultural tyres and multi-link
crawler shoes without dynamic allocation.*

**Decision: Confirmed — 16 samples on the stack is sufficient for every planned tyre, dual assembly and track station:**

| Contact patch type | Footprint `b × l` | Sample grid in `PatchQuery` | Sample spacing vs 0.125 m cell |
| --- | --- | --- | --- |
| Passenger / LT / truck / aircraft tyre (`W ≤ 0.45 m`) | `0.16–0.38 m × 0.16–0.30 m` | **`3 × 3 = 9`** | `0.08–0.19 m` (matches 0.125 m) |
| Wide agricultural / flotation / OTR tyre (`650/65R38`, `23.5R25`, `900/60R32`) | `0.55–0.90 m × 0.45–0.70 m` | **`4 × 4 = 16`** | `0.14–0.22 m` (no rut wall skipped) |
| Dual truck or tractor tyres (`315/80R22.5` × 2, `650/65R38` × 2) | Two independent `tyre` parts | **2 separate `PatchQuery`s** (`9` or `16` each) | Independent load, wear, kerb & flat state per tyre! |
| Crawler road-wheel bearing station (`0.60–0.90 m` shoe × `0.40 m` pitch span) | `0.60–0.90 m × 0.35–0.50 m` | **`3 × 3 = 9`** or **`2 × 5 = 10`** | `0.15–0.22 m` lateral across shoe |

**Two small additive seam requests for `kn-terrain-contact` (no dynamic allocation):**
1. Add `surface_temp: Kelvin` (+8 B) to `PatchSample` (from weather/ground surface state) so `kn-tyre`'s 3-node thermal
   network conducts tread heat accurately to hot summer asphalt or freezing winter roads.
2. Specify that `PatchCommit` sorting by `(patch_morton, BodyId, SubId)` orders track stations front-to-rear in the
   travel direction (via travel-ordered `sub_id`s or pass index) so leading road wheels commit pre-consolidation `p_u`
   before trailing wheels evaluate on the same step (or next step at 240 Hz, `Δx ≈ 1–2 cm` per step — already fine
   across `0.40 m` roller spacing).

---

## 3. Low speed and stiction

In the first game, parked vehicles crept down slopes (the crane walked 4.6 m in 12 minutes; plan 17.6a) and locked
wheels bounced backward on standstill springs because both brakes and tyre traction were fed as explicit external forces
outside the constraint solver.

Kinetic eliminates standstill creep and zero-crossing chatter across **all three domains and all brakes** by routing
zero-speed friction directly through `kn-physics`'s active-set block solver and Cline–Pai post-stabilisation
(`docs/decisions.md` entries 2, 4 and 7):

### 3.1 Brakes passing through zero speed cleanly

Every wheel brake (`brake_disc`, `brake_drum`, `brake_multidisc`, `brake_rigging`) maps its clamping normal force (from
hydraulic/pneumatic cylinder pressure via `kn-net-fluid`, spring parking actuator, or electric magnet) times current
fade/speed-adjusted pad friction `μ_pad(T, v)` into a **joint friction row** (`ExternalRow::Bounded`) on the wheel's
revolute spin joint:

```text
Constraint velocity:   J_brake · q̇ = ω_wheel = 0
Impulse bounds:        λ_brake ∈ [−τ_max · h, +τ_max · h],     τ_max = F_clamp · μ_pad(T, v) · r_eff · N_faces
```

- Because `kn-constraint` solves joint rows simultaneously in its symmetric LDLᵀ active-set block (`decisions.md` #6/#10),
  a braked wheel decelerates smoothly to **exact `ω = 0.0 rad/s`** in one step with zero sign-flip oscillation, holds
  statically against engine/slope torque up to `τ_max`, and breaks loose cleanly the instant applied torque exceeds
  `τ_max` (including subtle static-to-kinetic friction drop `μ_static / μ_kinetic ≈ 1.08–1.15` for realistic brake
  creak/grab).

### 3.2 Tyre, track and rail standstill without creep

**One series row at every speed, with no hand-off** (pre-validation 2026-12-12). The first version switched from the
dynamic models to static bounded rows below a `v_stick` (0.15 m/s for tyres and tracks, 0.20 m/s for rail), with
Cline–Pai sticking anchors on each contact. The prototypes found both wrong:
- the hand-off adds a force step on stopping (40 % of the holding force with hard static rows, against 20 % with the
  series row, the rest being the brakes locking, which is physical);
- rigid sticking anchors on every tyre of one vehicle are **redundant constraints on one rigid body and fight**: the
  prototype car crept 100 mm/min on 20° (the indeterminacy of `SYNTHESIS.md` #59).

Instead, every tangential contact is the **series row** of §4.1, at every speed:
1. **Tyres:** the carcass spring and damper in series with the tread damper `C_sec / V_r`, in the longitudinal,
   lateral and spin directions (`tyres.md` §2.4). At rest the tread damper is infinite and the row is the carcass
   spring: compliant, so the load split between axles is unique and nothing fights. The prototype car on 20°, all
   brakes on, held with **zero creep undisturbed**, and rocked by its occupants for 60 s settled once by 0.6 mm and
   then drifted about 0.02 mm/min, the same residual as hard static rows.
2. **Tracks:** the soil's elastic shear spring in series with the shear damper (`tracks.md` §4.2).
3. **Rail:** Polach creep in series form is a pure damper, `c = G a b C₁₁ / V`, needing no carcass spring; its
   compliance `γ = V / (h G a b C₁₁)` goes to zero at rest, so the row becomes static friction by itself (`rail.md`).

**What the hold needs, all together:**
- **coefficients frozen from the last solved state** (a W-method, as `decisions.md` §15 uses): taking `|v|` after the
  free motion folds `h g sin θ` into the tread damper, and the prototype wheel crept at 0.24 mm/s;
- **warm start, or an exact wheel block**: the tread and brake rows are coupled through the wheel's small inertia
  (car mass against wheel inertia at the rim 33 : 1), so cold Gauss-Seidel contracts only 17 % a sweep and the wheel
  crept 3.8 m in 60 s at 4 + 1 sweeps; warm-started it held; the exact block also converges in transients;
- **relaxation gated by net tread transport** (`tyres.md` §2.4), not the hub's speed (1.8 mm/min rocked);
- **sleeping**, now that the drive-awake fix exists (`decisions.md` §261; §25 had left "a drive keeping its island
  awake" unbuilt), with a sleep test that reads the contact rows' rates. Sleep removes the forced-awake residual of about 1 mm an
  hour.

---

## 4. Coupling to `kn-physics` and determinism

### 4.1 Why implicit treatment is mandatory at 240 Hz

At `Δt = 1/240 s` (`4.167 ms`), explicit force application diverges across all three contact models:

| Stiff mechanism | Typical stiffness / damping | Effective inertia | Explicit stability number (`ω_n Δt` or `c Δt / m`) | Required treatment in `kn-couple-traction` |
| --- | --- | --- | --- | --- |
| Tyre vertical carcass (truck/OTR) | `K_z = 1.4–1.9 MN/m` (rim `12 MN/m`) | Unsprung wheel `80–250 kg` | `ω_n Δt = 0.5–1.5` (rim `> 3.0`) | **Compliant unilateral row** (`Rope`-style `(β, γ)` from Rhyne `K_z(p)`; natural frequencies ~11 Hz car, ~12 Hz truck, ~35 Hz rim bottoming, all below the core's 60 Hz soft-contact ceiling) |
| Wheel spin vs longitudinal brush slip | `c_ω = C_κ r_e² / |v_x|` (`~1,200 N·m·s/rad` at `3 m/s`) | Wheel spin `I_w = 1.2 kg·m²` | `c_ω Δt / I_w ≈ 4.2` here; prototype 9 at 3 m/s, 55 at 0.5 m/s, 277 at 0.1 m/s | **Series friction row** (§4.1), never an applied force |
| Crawler station unloading on firm soil | `K_z = k_u A ≈ 10–30 MN/m` | Track frame `2,500 kg` | `ω_n Δt = 0.4–1.0` | **Elastoplastic ground row** (`terrain.md` §6.2.2) |
| Rail Hertzian steel-on-steel normal | `K_n ≈ 1.6 × 10⁹ N/m` | Wheelset `1,500 kg` | `ω_n Δt = 4.3` | **Rigid/stiff unilateral row** (tread + flange contact normals in `kn-constraint`) |
| Rail Polach creep at low speed (`0.5 m/s`) | `c_creep = G a b C₁₁ / V ≈ 2 × 10⁷ N·s/m` | Wheelset `1,500 kg` | `c Δt / m ≈ 55` (instant explosion!) | **Series creep row** (a pure damper, `γ → 0` at rest), no static hand-off |
| Rail coupler solid bottom-out stop | Rigid steel buffer/draft stop | `80 t` wagon | `∞` | **Unilateral rigid limit row** (`ExternalRow::Unilateral`) at stroke end |

### 4.2 Unified coupling interface (`kn-couple-traction`)

**What the core has today** (`kn-constraint/src/rows.rs`): contact `Normal` and `Friction` rows (two box-clamped
tangents); `Limit`, `Bounded { max }` (dry joint friction) and `Equality`; and `Rope`, which is one-sided with an
implicit spring and damper, `J v + β C/h + γ λ ≥ 0`. **`ExternalRow` and `BodyDamping` do not exist** in the core; they
were only in the designs (pre-validation 2026-12-12). `Rope` already has the form a compliant tyre row needs.

**The series row.** One direction, in the patch frame, with Jacobian `J v = v_sr` (the rim point's slip velocity, the
hub's velocity plus spin). The carcass spring and damper `(k_c, c_c)` are in series with the tread damper
`c_s = C_sec / V_r`; the relaxation length follows as `σ = C/k_c` (Pacejka 2012 §7.2). Over a substep `h`, with
coefficients frozen from the last solved state:

```text
J v + γ λ + b = 0,      γ = 1/(h (h k_c + c_c)) + V_r / (h C_sec),      b = k_c u₀ / (h k_c + c_c)
|λ| bounded by the exact friction ellipse (μ_x, μ_y) · μ_s(v_s)/μ_0 · λ_n        (coupled x–y)
after the solve:  G = −λ/h,  u₁ = (h G + c_c u₀)/(h k_c + c_c)
```

- `C_sec = F_ss(κ)/κ` is the brush's **secant**, never negative; past the peak the tangent is negative and would make
  `γ` negative. With the secant `γ` is always positive, so the row is unconditionally stable.
- Falling friction past the peak enters through the bound, lagged one step: its effective negative damping
  `h · dμ/dv · F_z r² / I_w ≈ 0.07 ≪ 1` is stable.
- The anchor may be kept at position level (an anchor on the ground that moves only by the tread's slip); in the
  prototype it changed the result by under 0.1 mm. The position form is safer for long holds and is what the save and
  hash keep.

**Rows per wheel:**

| Row | Kind | Where it comes from |
| --- | --- | --- |
| Normal | compliant, one-sided (`Rope`-style `β, γ`) | `K_z(p)` from Rhyne and the gas law; tyre damping; rim bottoming as a second, stiffer one-sided row |
| Longitudinal | series, bounded by the ellipse | brush `C_κ` |
| Lateral | series, bounded by the ellipse | brush `C_α`, ply-steer, conicity, camber as slip |
| Spin (turn slip) | series, torsional, bounded by the bore torque | `tyres.md` §2.4 |
| Hub brake | `Bounded` on the hub's joint coordinate | brake clamp × pad μ × radius |

These are solved as **one small exact block per wheel** (enumerated active sets, box and ellipse bounds), as Spike R
solves its per-face normal blocks; the tyre's rows are orthogonal in the patch frame, so the block is well posed. The
hub's brake row moves from the tree's joint block into the wheel block; the drivetrain's shafts and differentials stay
in the tree's joint blocks.

**What the core must add first, in this order** (each measured in the stress bench):
1. **A series friction row kind:** `Rope`'s `(β, γ)` form on friction rows, with a coupled x–y ellipse bound. It
   replaces the planned `BodyDamping` hook, which is **removed from the plan**. *Built:* `ExternalKind::Series`, the
   ellipse by return mapping over a paired row (`decisions.md` §241).
2. **The wheel block,** with the hub's `Bounded` row moved into it. *Built differently* (`decisions.md` §250): a
   wheel's rows and its brake are solved exactly in its tree's block, not in a block of their own. A wheel solved
   apart from its chassis is block Gauss-Seidel through the hub's joint, and the ground's push it carries left the
   chassis a steady false rate at rest (#125), on which a braked car crept. A cheaper exact form (each wheel's
   block reduced onto the chassis) is for the speed phase.
3. **Warm start** of these rows (the core already warm-starts contacts and joints), with coefficients frozen from the
   last solved state. *Already in the core* (`decisions.md` §251): every external row carries its last impulse,
   rescaled to the substep, and a series row's coefficients are what its owner set for the step, with its carcass
   deflection updated from the solved force.
4. **Narrow-phase exclusion:** a tyre-bearing wheel's collider never pairs with terrain or decks (those go through the
   patch query and the `DeckSurface` adapter), decided by the pair's kinds, never by timing; it still pairs with
   everything else through the torus collider (`tyres.md` §2.2). *Built:* contact layers, Box2D's category and mask
   filter (`World::set_contact_layers`, `decisions.md` §251); `kn-couple-traction` puts the ground and decks in a
   layer a tyred wheel does not touch.
5. **K5:** the axisymmetric wheel's spin must not split substeps or Runge-Kutta microsteps. Extend `step.rs`'s rule
   from "a shaft spinning on its own axis that nothing touches" to "touched only by patch rows"; the rows are written
   in the hub's frame, so they are valid at any spin. This is the biggest win for vehicles: 3–5× on a moving vehicle's
   free motion (`kernels-and-fleets.md`). *Built* (`decisions.md` §257): a row through a point on the wheel's axle,
   its lever given as a moment in world axes, does not read the wheel's turn; one through a point off the axle now
   does (it was not counted at all), and the soil shoe's shear is written through the axle.
6. **The drive-awake fix** and a sleep test over the patch rows. *Built* (`decisions.md` §261): a drive or a row set
   again unchanged changes nothing and wakes nothing, a drive no longer keeps its tree awake by itself, and a driven
   tree is still only where its points stayed within the sleep range (not by its speed alone); the braked car parked on
   its tyre rows falls asleep, its rows' rates zero, and wakes when its brakes let go.

The physics-agnostic hooks shared with [`terrain.md` §6.2](terrain.md#62-implicit-and-constraint-based-coupling-kn-couple-terrain)
(no `kn-physics` dependency on `kn-tyre`, `kn-track` or `kn-rail`) are therefore:

1. **Compliant / unilateral rows:** vertical tyre carcass + rim bump stop, crawler station and link normal support
   (terrain's elastoplastic row), rail tread/flange normal contacts, check-rail back-of-flange guide, and rail
   coupler/buffer solid stops.
2. **`Bounded` rows:** disc/drum/block brakes on spin joints (in the wheel block), and crawler/tyre bulldozing yield
   caps (one-sided, `terrain.md` §6.2.1).
3. **Series friction rows:** tyre longitudinal, lateral and spin; track shear (per link at full detail, three lumped
   rows a track in the LOD tier); rail creep.
4. **Substep splitting safety:** When `kn-physics` splits a 240 Hz step into `N ∈ [1, 16]` substeps (`decisions.md` #10),
   `ExternalRow` impulse caps rescale automatically with `h = Δt / N`, while `PatchCommit`, tread wear, inflation leaks,
   wheel-flat abrasion and 3-node thermal updates execute **once per 240 Hz step** using the full step's realized
   displacement and dissipated energy.

### 4.3 Bit-identical determinism at 1 and `N` threads

Every 240 Hz step follows five strictly ordered phases aligned with [`terrain.md` §6.5](terrain.md#65-strict-determinism-bit-identical-at-1-and-n-threads):

```text
Phase 1 [Parallel, Read-Only]    Emit PatchQuery per tyre/track-station into pre-indexed slots by (BodyId, SubId);
                                 project RailBound wheelsets onto TrackEdge splines (read-only LUT + edge graph).
Phase 2 [Parallel, Slot-Indexed] Evaluate brush tyres, crawler stations/shoes, rail Polach/Hertz, and couplers;
                                 write row structs into deterministic sorted slot arrays.
Phase 3 [Parallel, Locked Order] Step kn-net (brakes/hydraulics/heat) + kn-couple + kn-couple-traction + kn-physics.
Phase 4 [Parallel, Slot-Indexed] Read solved contact impulses & hub/wheelset velocities; update tyre relaxation states,
                                 3-node thermal, gas leaks, wear, track Dahl shear/de-tracking, rail wheel flats.
Phase 5 [Parallel by Patch]      Emit PatchCommits sorted strictly by (patch_morton, BodyId, SubId) to kn-terrain;
                                 update rail-head leaf/sand conditioning in ascending (EdgeId, bucket) order.
```

- **Math:** Every transcendental (`sin`, `cos`, `tan`, `atan`, `exp`, `pow`, `sqrt`, `hypot`) routes through
  `kn_math::det` (`libm`).
- **Containers:** Zero `HashMap`/`HashSet` iteration anywhere in simulation paths; flat dense `Vec`s indexed by sorted
  IDs (`BodyId`, `SubId`, `EdgeId`).
- **Proof:** `just stress traction` hashes `(body_poses, wheel_omegas, tyre_temps_pressures_tread, track_shears_states,
  rail_edge_s_flats)` at 1 thread and 10 threads and asserts exact bit equality across all four monster scenes.
- **Carried state in the hash and the save** (pre-validation 2026-12-12): each tyre's carcass deflections or ground
  anchors, transport gate `s`, the frozen coefficients' source velocity, three temperatures, air mass, tread and cuts;
  each track's per-shoe `z` and belt phase (or its links' states at full detail), grease volume, recoil and wear; each
  rail wheel's flats and the rail-head contamination.

---

## 5. Driving feel and validation against published vehicle tests

Plan section 22.3 makes handling feel a first-class core requirement verified against published real-vehicle tests before
Phase 3 sign-off.

### 5.1 Published handling, braking and agricultural benchmarks

| ID | Standard / Test | Reference vehicle class | Target metric & published band | Primary model parameters verified |
| --- | --- | --- | --- | --- |
| **VH-01** | **ISO 3888-1 / 3888-2** (Double lane change / elk test) | Passenger sedan (`205/55R16`), Pickup (`LT275/65R18`), SUV (`255/55R19`) | Clean passage without cone strike or spinout at **72–80 km/h** (sedan) / **62–70 km/h** (pickup/SUV); yaw rate settles `< 1.0 s` after exit | Lateral relaxation length `σ_α`, load sensitivity `λ_μ`, carcass roll compliance, aligning torque `M_z` |
| **VH-02** | **ISO 4138** (Steady-state circular driving, `R = 30–100 m`) | Sedan, Sports coupe (`245/35R20` + `305/30R21`), Pickup | Understeer gradient `K_u = +2.0 to +4.5 deg/g` (sedan/pickup), `+1.0 to +2.5 deg/g` (sports); peak lateral `a_y = 0.80–0.92 g` (sedan), `0.95–1.08 g` (sports), `0.70–0.80 g` (pickup AT) | Cornering stiffness `C_α(F_z)`, load transfer sensitivity, camber thrust `k_γ`, rear/front tyre stagger |
| **VH-03** | **FMVSS 135 / ECE R13** (100–0 km/h dry & 80–0 km/h wet braking) | Sedan, Pickup, Loaded 40 t truck (`385/65R22.5`) | Dry 100–0 km/h: **36–41 m** (sedan), **42–48 m** (pickup), **58–68 m** (40 t truck); Wet 80–0 km/h sedan: **~32 m** (8 mm new) vs **~48 m** (1.6 mm legal wear); ABS stops 12–18% shorter than a driver's best stop with ABS off (NHTSA, SAE 1999-01-1287: 11.9–19.5 %; first written as "than locked wheels", corrected in `docs/decisions.md` §284); locked wheels slide at about 75 % of the peak (NHTSA, DOT HS 809 747, 2005) | Savkoor sliding drop `μ_∞/μ_0`, brake fade/vapour lock, tread wet-grip degradation, tone-ring ABS loop |
| **VH-04** | **OECD Standard Code 2** (Agricultural tractor drawbar pull) | 120 kW 4WD tractor (`540/65R28` front, `650/65R38` rear, 75% liquid ballast) | Concrete drawbar pull/weight **0.87–0.99** at `10–15%` slip (four Nebraska tests, `docs/decisions.md` §515; first written 0.75–0.88); Firm tilled loam drawbar pull/weight **0.45–0.60** at `12–18%` slip; Airing rear tyres `1.6 → 0.8 bar` reduces sinkage `25–40%` and raises loam drawbar pull `+10–18%` | Elastic-wheel Bekker transition, 55 mm lug sidewall shear, 75% liquid ballast unsprung mass, diff lock |
| **VH-05** | **Slope hold & launch** (plan 17.6a) | Sedan, 40 t truck, 20 t excavator, 40-wagon train | Park 60 s on `20°` asphalt / `30°` loam / `2.0%` rail grade → `< 0.5 mm` drift undisturbed; kept awake and rocked, creep `≤ 0.05 mm/min` after 10 s (`tyres.md` L3); hill-start launch with zero backward jerk or chatter | Series contact rows in the wheel block, brake rows, warm start, frozen coefficients |

### 5.2 Keyboard and mouse driving feel (plan 12.3, 22.3)

Because launch controls are keyboard and mouse only (no steering wheel at launch), the steering and pedal input filter
sits cleanly at the driver-control layer (actuating the real steering rack / brake pedal parts — never faking vehicle
yaw!):
- **Speed-sensitive steering rate:** Keyboard `A`/`D` drives steering-column angle at `~540°/s` at standstill (quick
  manoeuvring in yards/loaders) tapering smoothly to `~140–180°/s` at 100 km/h, with rack lock angle limited only by
  real mechanical stops (never limiting steering artificially so full counter-steer remains available in slides).
- **Aligning-torque assisted return:** Releasing `A`/`D` lets the steering column return smoothly toward the neutral
  equilibrium dictated by real brush self-aligning torque `M_z` + caster trail — naturally assisting counter-steer on
  gravel, snow and oversteer without hidden arcade stability yaw forces!
- **Mouse steering option:** Direct proportional mapping to steering-column angle with configurable curve/deadzone for
  fine lane changes (ISO 3888) and precise loader/tractor alignment.
- **Pedal travel rates:** Throttle and brake pedals ramp over real foot travel times (`0.12–0.20 s` full throw, with a
  light-tap modulation zone in the first 30% for smooth braking and mud/snow throttle feathering).

*As built (`decisions.md` §734):* the traction lab's bench 2 drives so on its arrow keys; the mouse and rebinding come with the game.

---

## 6. Monster scenes and budgets

In the style of plan 17.2–17.3 and aligned with [`terrain.md` §7](terrain.md#7-monster-scenes-and-budgets) (T1–T6),
traction is built against four monster scenes (**C1–C4**) measured in release mode on the Apple M4 Mac mini (4 P + 6 E
cores; the simulation has about 4.0 P-units in the game frame, under the background-load harness, `consistency.md`
§3.1; 60 fps = 16.7 ms frame, 240 Hz with one substep = 4 steps/frame):

### 6.1 Scene definitions

| ID | Scene | Size at 1× | What it stress-tests |
| --- | --- | --- | --- |
| **C1** | **100 Vehicles on Mixed Ground** | 100 4×4 vehicles (400 tyres: 40% asphalt with kerbs, 20% gravel, 20% 40% MC clay mud, 20% snow; real suspension trees, steering & brakes; overlaps `terrain.md` T2) | Parallel brush tyre + enveloping + 3-node thermal + gas spring throughput; rigid vs soft ground switching; mixed active-set stiction & dynamic slip |
| **C2** | **Tracked Dozer Pushing + Excavator** | 1 heavy 40 t bulldozer (2 tracks, 16 road-wheel stations, 44 active shoes, equalizer bar pushing 50 m³ pile — `terrain.md` T3) + 1 20 t hydraulic crawler excavator (18 stations, 40 shoes digging/slewing — `terrain.md` T1) | High-surcharge grouser shear, NTVPM non-uniform road-wheel pressure, skid-steering turning resistance, recoil tension under reverse/blade loads, coupled hydraulics |
| **C3** | **40-Wagon Train Through Switches** | 2 six-axle locomotives + 40 four-axle freight wagons = **42 vehicles, 84 bogies, 172 wheelsets (344 wheels), 82 AAR knuckle couplers** traversing a 6-turnout yard ladder at 60 km/h, then emergency air-braking to zero on a 1.5% grade | Polach creepage + 2-point flange contact at scale, switch-node handoff & check rails, 1.2 m cumulative coupler slack run-in waves, zero-creep grade hold, air-brake coupling |
| **C4** | **Tractors Ploughing** | 4 heavy 4WD tractors (16 wide `650/65R38` & `540/65R28` ag tyres with 75% liquid ballast, 4×4=16 sample grids, diff locks) pulling 6-furrow ploughs at 2.5 m/s across compacted loam (`terrain.md` T4) | Wide 16-sample `PatchQuery` elastic-wheel Bekker mode, high-lug shear + mud packing, 3-point hitch load transfer & OECD drawbar physics |

### 6.2 Per-frame budgets (at 1×) and 1× / 2× / 4× / 8× scaling targets

Times are **per rendered 60 fps frame** (4 fixed 240 Hz steps), reporting both **Traction Contact Only** (`kn-tyre` /
`kn-track` / `kn-rail` + `kn-couple-traction` assembly) and **Total Sim** (including `kn-physics`, `kn-net` and
`kn-terrain`).

| Scene | Traction Avg (1×) | Traction Worst (1×) | Total Sim Avg / Worst (1×) | Peak Traction RAM (1×) | Scaling 2× (Traction) | Scaling 4× (Traction) | Scaling 8× (Traction) | Linear ratio `8× / 1×` |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **C1 — 100 Vehicles Mixed Ground** | **≤ 0.8 ms** | **≤ 1.5 ms** | ≤ 7.0 / 11.0 ms | ≤ 4 MB | ≤ 1.7 ms | ≤ 3.5 ms | ≤ 7.2 ms | ≤ 9.0× |
| **C2 — Dozer Pushing + Excavator** | **≤ 0.3 ms** | **≤ 0.8 ms** | ≤ 3.5 / 6.5 ms | ≤ 1 MB | ≤ 0.65 ms | ≤ 1.3 ms | ≤ 2.7 ms | ≤ 9.0× |
| **C3 — 40-Wagon Train + Switches** | **≤ 0.5 ms** | **≤ 1.2 ms** | ≤ 4.0 / 7.0 ms | ≤ 3 MB | ≤ 1.0 ms | ≤ 2.1 ms | ≤ 4.3 ms | ≤ 8.6× |
| **C4 — Tractors Ploughing** | **≤ 0.3 ms** | **≤ 0.7 ms** | ≤ 3.5 / 6.0 ms | ≤ 1 MB | ≤ 0.65 ms | ≤ 1.3 ms | ≤ 2.7 ms | ≤ 9.0× |

**Budget breakdown checks** (pre-validation 2026-12-12; estimates from operation counts priced against Spike R's
measured 318 ns a row a step and ~2.8 µs a body a step at one substep; wall time is the work over `consistency.md`
§3.1's one divisor, 4.0 P-units, where it was first written over `kernels-and-fleets.md`'s idle-bench ~5.1 effective
P-cores; none measured in the real core). The first checks counted the models' arithmetic and left out the
solver rows each contact adds, so they were 2–9× optimistic:
- **C1 (400 tyres):** a tyre is **1.7–3.3 µs a step** on road with its rows (`tyres.md` §2.1), not ~0.8 µs; the row
  assembly alone is ~1.3 µs a tyre a step, not the first figure's ~0.1 µs. All 100 vehicles at full detail and one
  substep: 2.7–5.3 P-core ms of work, **0.68–1.33 ms wall** (up to 1.4 ms with 20 % of tyres on mud), over
  `consistency.md` §3.1's shared traction row (0.60 ms since the rebalance, with one tracked machine's links in it). At
  four substeps: 9.1–11.7 P-core ms, **2.3–2.9 ms wall**. **With LOD** (10 vehicles at full detail at 240 Hz with 9
  samples, 90 at LOD1: 60 Hz, one sample, lumped thermal): ~1.2 P-core ms, **~0.30 ms wall**, which fits. C1's
  traction budget is met **only with LOD and one substep**, and **one substep at 240 Hz is now the basis of every
  budget** (`docs/decisions.md` §27, `PLAN.md` §17.3); moving the core's default from four substeps to one, wherever
  the accuracy tests hold, is a core-round item.
- **C2:** see `tracks.md` §7. Lean LOD-tier crawlers are 35–64 µs a step; at full detail a link-chain machine is
  estimated at ~0.4–1.0 ms a step and must be measured in C2 first.
- **C3 (172 wheelsets, 82 couplers):** a wheelset is **2.4–2.8 µs a step** with its rows (Polach itself 0.07–0.29 µs a
  wheel), so contacts alone are ~1.9 P-core ms a frame, not ~0.15 ms. And **a coupled train is one island**:
  couplers are joints, so the 42-vehicle train of about 300 bodies runs on **one core**. Spike R's S1 (a 360-body train)
  is 1.0 ms a step, so C3's bodies are likely **5–6 ms a frame serial** before any rows, against the 4.0 ms total
  budget. **Measure C3 on the Ω core before building `kn-rail`**, then re-budget it or plan to split the train
  (`rail.md` §7).
  *As measured (2026-12-18, `docs/decisions.md` §347):* C3 built in `kn-stress` (`traction::train`, bench
  `examples/traction.rs`): **4.1 s a frame** and 807 MB at 1×, 30.8 ms with 4 wagons; the train is one dense solver
  block of about 2,300 rows (issue #133), and a wheelset is about 37 µs a step with its rows. Hashes agree on one
  thread and many.

The tyre, track and rail budget in `consistency.md` §3.1 (0.40 ms average, 0.70 ms worst) therefore holds **only with
LOD** (about ten vehicles at full detail near the player, LOD1 single-sample contacts at 60 Hz for the rest) **and a
one-substep core**. The table's totals above are the first version's targets; they are re-set from the stress bench.

**Gate invariants (plan 17.4):**
- Bit-identical 1-thread vs 10-thread state hashes across C1–C4.
- Zero NaNs, panics, or phantom derailments across 4-hour soak and fuzzer runs (extreme pressure `0..15 bar`, flat rims,
  zero tension tracks, mid-train switch throws, 100× stiffness ratios).

---

## 7. Master validation suite

All 24 unit and integration tests check directly against closed-form equations or published standards/rigs (no golden
traces, `CLAUDE.md` rule):

- **Tyres (`TY-01` to `TY-07`, plus `TY-01a`, `TY-R1`, `TY-C1`, the low-speed gate `L1`–`L6` and the cost gate `P1`):** Defined in [`tyres.md` §7](tyres.md#7-tyre-validation-cases) — pure/combined brush vs
  flat-track, Rhyne stiffness + gas law + orifice puncture, SAE J2452 rolling resistance + Horne hydroplaning, ADAC wet
  worn braking + thermal grip window, Wong elastic soft-ground wheel, Pacejka tandem-cam kerb enveloping.
- **Tracks (`TR-01` to `TR-08`):** Defined in [`tracks.md` §8](tracks.md#8-track-validation-cases) — Wong sinkage/drag/
  thrust, NTVPM non-uniform road-wheel pressure peaks, Steiling/Wong skid-steering moments & thrusts, ISO 606 + catenary
  grease adjuster + reverse idler load, de-tracking tension threshold, 30° slope standstill (rocked), agreement
  between the full-detail link chain and the LOD belt, and the link chain's measured cost.
- **Rail (`RL-01` to `RL-06`):** Defined in [`rail.md` §8](rail.md#8-rail-validation-cases) — Hertz ellipse + EN 15302
  S1002 conicity, Polach vs Kalker linear & FASTSIM, Klingel hunting wavelength, Nadal flange-climb derailment, autumn
  leaf braking + sanding recovery, 40-wagon turnout ladder & 2.0% grade hold.
- **Full-vehicle & core invariants (`VH-01` to `VH-05`):** Defined in §5.1 above — ISO 3888 lane change, ISO 4138
  steady-state cornering, FMVSS 135 / ECE R13 braking, OECD Code 2 tractor drawbar pull, 60 s zero-creep slope hold,
  plus 1-vs-10-thread bit-identical hash gate.

---

## 8. Crates in the layer table and `--lab traction`

### 8.1 Crate architecture (`crates/kn-guard/layers.txt`)

Following plan 19.2 and `docs/decisions.md` entry 9 (deep crates, feature folders, ~400-line target / 800-line limit,
index-only root files, no Bevy outside `game`/`app`), tyres, tracks and rail form a parallel Layer-2 group `traction`
that never depends on `physics` or `networks`, meeting them strictly in `group couple`:

```text
# Additions to crates/kn-guard/layers.txt (building on terrain.md's `group terrain`)
group traction uses foundation terrain
# couple, stress, game, app and tool: one set of group lines for every design, in consistency.md §1.2

# crate                GROUP      RANK
kn-rail-network        traction   10
kn-tyre                traction   12
kn-track               traction   12
kn-rail                traction   12
kn-couple-traction     couple     21
kn-lab-traction        game       32
```

*Layering advantages:*
- `kn-tyre` and `kn-track` (rank 12) depend **only** on `kn-terrain-contact` (rank 11) and `foundation` (0–2) — editing
  `kn-terrain-world` (12) or `kn-terrain` (13) never rebuilds tyres or tracks!
- `kn-rail-network` (rank 10) and `kn-rail` (rank 12) depend only on `foundation` (zero terrain dependency).
- `kn-tyre`, `kn-track`, and `kn-rail` share rank 12 and cannot depend on one another — editing rail creep never rebuilds
  tyres or tracks.

| Crate | Purpose | Feature folders (all files ≤ 800 lines) |
| --- | --- | --- |
| `kn-tyre` | Anisotropic brush model, carcass/Rhyne vertical spring, ideal gas + leaks/unseating/ballast, 3-node thermal, wear + hydroplaning, tandem-cam enveloping, Wong soft-ground seam, ETRTO/ISO/TRA sizing. | `brush/`, `carcass/`, `gas/`, `thermal/`, `wear/`, `envelop/`, `soft/`, `sizing/` |
| `kn-track` | Full-detail link chain on running gear and the LOD-tier belt; running gear (ISO 606 sprocket, catenary sag, grease/recoil adjuster, pin wear), belt kinematics, NTVPM stations, Dahl–Janosi–Wong grouser shear, de-tracking, rubber tracks. | `gear/`, `belt/`, `station/`, `shear/`, `detrack/`, `rubber/` |
| `kn-rail-network` | Directed track graph (`TrackNode`, `TrackEdge`), exact arc-length straight/arc/clothoid/cant splines on the shared `kn-align` primitives (foundation 3, `world.md` §8), turnouts/switches, check rails, track irregularities, rail-head contamination state. | `graph/`, `spline/`, `switch/`, `surface/` |
| `kn-rail` | Precomputed 1D S1002/conical contact LUT, Hertzian ellipse, Polach (1999/2005) creep forces, adhesion/leaves/sanding & wheel flats, Nadal derailment, UIC/AAR couplers & buffers. | `profile/`, `hertz/`, `polach/`, `adhesion/`, `nadal/`, `coupler/` |
| `kn-couple-traction` | Joins `kn-physics`, `kn-net-core`, `kn-net-heat` (brake heat into the rim node), `kn-net-fluid` (rail brake pipe and rigging), `kn-terrain-contact` and `kn-tyre`/`kn-track`/`kn-rail`: compliant/unilateral/bounded rows, series friction rows in per-wheel blocks, sorted commit dispatch. | `tyre_rows/`, `track_rows/`, `rail_rows/`, `coupler_rows/`, `stiction/`, `step/` |
| `kn-lab-traction` | Bevy `--lab traction` interactive benches, contact/force/temperature visual overlays, ISO/OECD live telemetry plots, F3 budget panel. | `benches/`, `overlay/`, `hud/`, `sim/` |

### 8.2 `--lab traction` for the agent player

`kinetic --lab traction` boots into six interactive benches (keys `1`–`6`, `[`/`]` scale, `R` reset, `V` cycles visual
overlays, `P` triggers puncture/air-down/grease-bleed/leaf-film faults, `F3` performance & budget panel, hover
point-and-read on every wheel, track station, wheelset and coupler):

1. **Bench 1 — Flat-Track Tyre Rig & Thermal/Puncture Bench:** Single instrumented wheel (`205/55R16`, `385/65R22.5`,
   `650/65R38` toggleable) sweeping slip ratio/angle on asphalt, wet, kerb step, and soft mud; live friction ellipse,
   pneumatic trail, 3-node `(T_s, T_c, T_g)`, puncture blowdown and bead unseating.
2. **Bench 2 — ISO 3888 Lane Change, ISO 4138 Skidpad & Slope Park:** Drivable pickup, sports coupe and loaded truck on
   marked ISO 3888 cones, 50 m skidpad, wet/dry braking lanes (new vs 1.6 mm worn tyres), and a 20° parking ramp
   verifying zero creep. *Also built (`decisions.md` §973):* a car with a trailer or a caravan on its ball, which snakes past
   its speed when it is loaded behind, unless pads on the ball, the car's brakes or its own steady it (§1140); and a 40 t articulated truck (§975), which folds on a wet bend when its drive axle locks.
3. **Bench 3 — Crawler Excavator & Bulldozer Undercarriage:** Side-by-side 20 t excavator and 40 t dozer on loam, mud
   and 30° slope — live road-wheel pressure bars, top-run catenary sag, grease-adjuster bleed leading to real
   side-slope de-tracking, and skid-steering turning-moment vectors.
4. **Bench 4 — Tractor OECD Drawbar & Plough Lane:** 4WD tractor with 75% liquid ballast and rear diff lock pulling a
   loaded dynamometer sled and 6-furrow plough on concrete and tilled loam; toggle `1.6 → 0.8 bar` air-down to watch
   sinkage drop and drawbar pull climb.
5. **Bench 5 — Rail Wheelset, Hunting, Leaves & Nadal Derailment:** Powered bogie + 4-wagon cut running over straight
   high-speed track (Klingel hunting at worn conicity), autumn leaf zone with live sanding recovery, sharp unlubricated
   curve demonstrating Nadal flange climb into ballast, and a 1:9 turnout with split-switch test.
6. **Bench 6 — Monster Stress Preview (C1–C4):** Live toggle across C1 (100 mixed vehicles), C2 (dozer + excavator),
   C3 (40-wagon train through 6 switches), and C4 (4 ploughing tractors) at 1×–8× with green/red F3 budget lines and
   1-vs-10-thread determinism readout.

**Visual overlays (`V`):** PBR → contact normal/friction arrows + slip ellipses → tyre thermal / rail `Y/Q` heatmap →
track road-wheel pressure & catenary tension → stiction/active-set state indicator.

---

## 9. Risks and open questions

### 9.1 Technical risks

1. **Low-speed feel on low-friction ice/mud slopes:** The first design's hand-off between dynamic brush slip and static
   rows is gone (§3.2); the series row covers every speed. *Remaining risk:* Gauss-Seidel convergence of the wheel's
   coupled rows. *Mitigation:* the exact wheel block, warm start and frozen coefficients; validate hill-start
   smoothness (`tyres.md` L5) in Bench 2 on 0.12 ice and 40% MC mud.
2. **40-wagon coupler slack waves + air-brake propagation (`C3`):** Longitudinal run-in impacts across 40 cars with
   30 mm free slack create sharp velocity discontinuities when draft gears hit solid stops. *Mitigation:* Solid stops
   enter `kn-constraint` as unilateral rigid limit rows (never stiff explicit springs) and AAR friction draft gear
   hysteresis dissipates ~70% of wave energy per cycle; stress-test emergency braking at 80 km/h in `kn-stress`.
3. **High-conicity rail hunting stability at 240 Hz:** Worn S1002 profiles (`λ_e > 0.30`) at 160 km/h excite 6–10 Hz
   hunting oscillations coupled to stiff Polach lateral creepage (`c ~ 10⁷ N·s/m`). *Mitigation:* Polach enters as series creep
   rows with its secant and force bound (`rail.md`), never explicit forces.
4. **Kerb/step enveloping vs rigid-body rim collision:** Mounting a 20 cm vertical kerb at 40 km/h deflects the tyre past
   `δ_rim`, engaging the stiff rim bump stop. *Mitigation:* Route the rim bump stop as a compliant unilateral row with
   high damping (`ζ ≈ 0.4`) so rim impact bends the rim realistically without launching the vehicle.

### 9.2 Open questions

1. **Catalogue update for `track_chain` (`docs/catalogue/tracks.md` line 20): resolved (parent agent's ruling on the
   pre-validation, 2026-12-12).** Tracks keep the signed fidelity contract, "links on rollers over the ground model":
   at full detail each link is a solver body, and the hybrid discretised-shoe belt is only a LOD tier
   ([`tracks.md` §2](tracks.md#2-architecture-choice-real-link-chains-at-full-detail-the-analytic-belt-as-a-lod-tier)).
   The catalogue's line already matches this. The first version's cost argument (48–72 ms a frame for two 49-link
   chains) was measured on the row-by-row core; Spike R's Ω batching is ~17× faster on a train, and C2 measures the
   link chain before `kn-track`'s full tier is built.
2. **`PatchSample.surface_temp` addition to `terrain.md` (resolved in [`consistency.md`](consistency.md) §2: added, filled from weather):** Confirm adding `surface_temp: Kelvin` (+8 B) to
   `PatchSample` in `kn-terrain-contact` so tyres read road/soil surface temperature directly through the existing seam
   (or pass ambient/solar road temperature from `kn-weather`).
3. **Friction bound in `kn-constraint`: decided (pre-validation 2026-12-12): the exact friction ellipse, coupled in the
   wheel block.** Combined slip needs it, and an octagonal bound distorts it. The series rows' ellipse is solved
   exactly inside each wheel's small block (§4.2).
4. **Rail gauge diversity at launch:** `kn-rail` and `kn-rail-network` parameterise track gauge `G` cleanly; confirm
   whether Phase 1d validation ships precomputed LUTs only for Standard Gauge (`1,435 mm`, S1002/AAR-1B on 60E1/49E1)
   and adds narrow/broad gauges later via the same load-time generator.
5. **Tyre-on-moving-deck contact (ferries, low-loader trailers, turntables):** Should tyres/tracks rolling onto a dynamic
   rigid trailer deck or ship ramp query `kn-physics` rigid-body colliders through a tiny `DeckSurface` adapter feeding
   the exact same `PatchSample` struct (with non-zero `deck_velocity`), so vehicles drive onto low-loaders and ferries
   with full brush/track physics instead of falling back to rigid-box friction? *(Recommended: Yes.)* **Cost**
   (pre-validation 2026-12-12): it is not "about 40 lines" of cost. Each sample needs a ray or shape query against the
   deck body's collider: 9–16 parry queries at about 0.3–1 µs each, so **3–15 µs a tyre on a deck** (estimate). Budget
   it as a separate path. *(Resolved in [`consistency.md`](consistency.md) §2: `deck_velocity` added to `PatchSample`; the person's boots use it too. **Built** for tyres and tracks as rows with the deck for a side, `decisions.md` §571, so no velocity need be read.)*

---

## 10. References

Domain-specific references are listed in [`tyres.md` §8](tyres.md#8-references),
[`tracks.md` §9](tracks.md#9-references) and [`rail.md` §9](rail.md#9-references). Cross-cutting solver and vehicle-test
standards cited here:

- Catto, E. (2024). *Solver2D — Soft Step Constraints*. Box2D v3 Technical Note.
- Cline, M. B., & Pai, D. K. (2003). Post-stabilization for rigid body simulation with contact and constraints. *Proc. IEEE ICRA*, pp. 3744–3751. DOI `10.1109/ROBOT.2003.1242171`.
- Featherstone, R. (2008). *Rigid Body Dynamics Algorithms*. Springer. ISBN `978-0-387-74314-1`.
- FMVSS 135 / UNECE Regulation No. 13. *Light Vehicle and Commercial Vehicle Braking Systems*.
- ISO 3888-1:2018 & ISO 3888-2:2011. *Passenger cars — Test track for a severe lane-change manoeuvre*.
- ISO 4138:2021. *Passenger cars — Steady-state circular driving behaviour — Open-loop test methods*.
- OECD (2024). *OECD Standard Code 2 for the Official Testing of Agricultural and Forestry Tractor Performance*. Organisation for Economic Co-operation and Development, Paris.

---

## Pre-validation (2026-12-12)

Applied from `docs/research/prevalidate-tyres-tracks.md` (§6.4, corrections 11–16 and 26) and the parent agent's
ruling on tracks. Costs are the report's estimates, priced against Spike R's measured row and body costs and
`kernels-and-fleets.md`'s measured core capacity; none is measured in the real core.
- §3.2: the `v_stick` hand-off and the Cline–Pai sticking anchors replaced by the series rows; what the hold needs
  (warm start, frozen coefficients, the wheel block, gated relaxation, sleep) stated (correction 11).
- §4.1–4.2: `BodyDamping` and `ExternalRow::Compliant` do not exist in the core; a series friction row kind on
  `Rope`'s `(β, γ)` form with a coupled ellipse bound; `BodyDamping` removed; the wheel block, narrow-phase
  exclusion, K5 and the drive-awake fix listed as core preconditions (correction 12).
- §4.3: the carried state each contact adds to the hash and save.
- §6.2: C1 re-estimated at 0.5–1.1 ms wall at full detail and one substep (1.8–2.3 ms at four), meeting the 0.40 ms
  shared budget only with LOD (corrections 13, 26); C3's contacts ~1.9 ms, and the train is one island, likely
  5–6 ms a frame serial: measure on the Ω core first (correction 14).
- §9.2: Q1 resolved by the ruling (real links at full detail); Q3 the exact ellipse (correction 15); Q5 the
  `DeckSurface` adapter costs 3–15 µs a tyre (correction 16).
- Correction 26's note belongs beside `consistency.md` §3.1's budget row, outside this scope; it is stated in §6.2
  here.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md` C2, C12, S10, `docs/decisions.md` §27): one
substep at 240 Hz is the basis of every budget, and the core's default moves from four to one as a core-round item;
C1's figures restated on the one divisor, 4.0 P-units; the traction row is 0.60 ms with one tracked machine's links;
the scene header names the 4.0 P-units.
