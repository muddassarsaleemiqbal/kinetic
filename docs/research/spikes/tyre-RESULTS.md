# Spike T: tyres on the reduced-coordinate (Ω) core

2026-12-12, from the core at `d4597ca` (`git archive`; the real core was not edited). Research only.

## Verdict

**The model the research chose works in this core, exactly and well under its cost target.**
- The series row (carcass in series with the brush tread, never divided by speed, coefficients from the last solved
  state) in one exact block per wheel passes the low-speed gate: a parked car rocked on 20° creeps **0.026 mm/min**
  (all brakes) and **0.020 mm/min** (rear brakes only); one wheel holds at exactly its static deflection
  (2.5156 mm against `F/k_c` 2.5156 mm); stops match the series model at the same step within 0.15 %; a hill start
  rolls back 1.6 mm.
- **Cost: 0.90 µs a tyre a step** at one substep (target 2.5; research estimate 1.7–3.3). 400 tyres are
  0.36 ms of work a step. A fleet of 100 pickups on tyres steps **23–25 % faster** than the same fleet on today's
  cylinder contacts (2.13–2.26 against 2.75–2.88 ms a step, one thread), because the narrow phase and its six rows a
  wheel go.
- **Spin rule (K5): free motion 1.77×, 3.34×, 5.10× faster at 10, 20, 30 m/s** (research: 3–5×); the whole step
  1.25×, 1.77×, 2.78×. It needs nothing new: a tyre-only wheel is unread by construction.
- **Deterministic**: full-state hashes (bodies and tyre state) equal on 1 and 10 threads at 1,200 and 2,400 steps.

Where it does **not** hold as specified: four acceptance criteria are wrong as written (L1 ×2, L2, L5; causes below,
each found by measurement, not tuning), TY-02 cannot be run (no measured combined-slip data exists), and three
defects had to be fixed on the way, one of which (velocity-only `Bounded` rows) is in the real core today.

## What was built

- `kn-constraint/src/tyre/`: `brush.rs` (the corrected anisotropic brush, its closed-form inverse and Jacobian,
  Savkoor), `model.rs` (`TyreParams` in `kn-units`, Rhyne `K_z(p)`, load-dependent `C_α`, `C_κ`, `μ`; the carried
  `TyreState`; the per-substep `Frame`), `frame.rs` (patch geometry from the hub's pose on a flat plane, the five
  rows, the carcass update), `block.rs` (5 × 5 Gaussian elimination and the active-set block solve).
- `kn-constraint/src/solve/tyre.rs`: each wheel's exact `J M⁻¹ Jᵀ` once a substep (four products with the wheel
  link's `Ω` and one response to the brake's unit impulse), and the block solve in both sweeps (one velocity read and
  one impulse push a wheel a sweep).
- Wiring: `Kind::Tyre`/`Owner::Tyre` rows (after the contacts, so `first_contact` and the joint blocks are
  untouched), a tyre member in the islands, `Scene`/`Part` borrow the tyres, `substep.rs` prepares and finishes them.
- `kn-physics`: `World::add_tyre` (excludes the wheel–ground pair by the bodies, never by timing),
  `set_tyre_brake`, `tyre`, `tyres`. `kn-math::det::cbrt`. A profile-only microstep count in `rk4.rs`.
- `crates/kn-tyre-spike`: rigs (one wheel on two sliders; the prototype's slope car; a pickup fleet), the low-speed
  tests, `examples/bench.rs`, `trace.rs`, `hill.rs`. Logs in `bench/`.

The rows, per wheel per substep (prevalidate §4.1, with the zero-order-hold relaxation derived in `frame.rs`):

| Row | Form | Bound |
|---|---|---|
| Normal | `J v + λ/(h(h K_z + c_z)) + K_z c/(h K_z + c_z) = 0`, `c` the gap plus the free motion's drift | `λ ≥ 0` |
| Along, across | `v_r + Γ λ + b = 0`, `Γ = (D + V S)/h` (2 × 2: `S = ∂B⁻¹/∂G`, the inverse brush's slope at the last force), `b = D k u₀ − V(σ₀ − S G₀)`, `D = 1/(h_e k + c)` | exact ellipse `(λ_x/μ_x)² + (λ_y/μ_y)² ≤ (μ_s/μ₀ λ_n)²` |
| Turn | the same, torsional (`k_c a²/3`, tread `C_α a²/3`) | bore `(3π/16) μ a_eq λ_n` |
| Brake | `J q̇ + c/h = 0`, `c` the hinge's turn over the free motion | `|λ| ≤ T h` |

One change from the research's row: the tread is linearised with the **Newton slope of the inverse brush** at the
last solved force, not its secant. The secant's fixed point (`C_sec(κ_t)` from `κ_t = u/σ`) is not the brush curve
in steady state, and its step-to-step iteration diverges for ψ above about 0.38; the inverse brush is closed-form
(`ψ = 1 − ∛(1 − |φ|)`), never divides by speed, and its steady state is the brush exactly.

## Tests (240 Hz, one substep, release build)

`cargo test --release -p kn-constraint tyre` and `cargo test --release -p kn-tyre-spike` (via `./spike.sh`).

| Test | Result | Numbers |
|---|---|---|
| Isotropic identity (Pacejka 3.11, 3.39) | pass | worst < 1e-9 N, < 1e-11 N·m |
| TY-01a anisotropic saturation | pass | `F_y = μ_y F_z` (0.93 at `r_lat` 0.93) within 1e-9; per-axis identity holds |
| Inverse brush round trip and slope | pass | force(inverse(G)) = G to 1e-8 F_z; Jacobian = central differences to 1e-4 |
| Rhyne `K_z`, 205/55R16 at 2.2 bar | pass | 211.1 kN/m against the table's 212 (0.4 %) |
| TY-02, pure slip against the Bakker 1987 MF | pass | `F_y` at 4°: −7.7 %; at 8°: +0.1 % (gate 8 %) |
| TY-02, combined slip | **not runnable as specified** | no measured combined-slip data exists in the repository or the prototype; against the Nicolas–Comstock combination of the MF curves (not an oracle) the brush is −6 % to −33 % at κ −0.02 to −0.3 |
| L1 stop distance, at the step | pass | 10 m/s: 6.1416 m vs 6.1293 (+0.20 %); 1 m/s: 0.05979 vs 0.05942 (+0.62 %) |
| L1, core vs the 1-D series model at the same step | pass | 10 m/s: −0.012 %; 1 m/s: +0.15 % |
| L1 after the stop = the carcass mode | pass | peak ratios 0.125, 0.125, 0.124, 0.125 against 0.125 (ζ 0.50 under backward Euler) |
| L1 "no sign flip after the stop" as written | **fails, by physics** (kept, ignored) | 4 flips: the carcass's 6 mm wind-up rings down |
| L2 hold against a 20° push, 60 s | pass | 2.5156 mm against `F/k_c` 2.5156 mm; position rate 1.0e-16 m/s |
| L3 rocked car on 20°, all brakes | pass | settle 3.0 mm; creep 0.026 mm/min; drift 10–60 s 0.022 mm |
| L3 rear brakes only | pass | settle 7.2 mm; creep 0.020 mm/min; drift 0.017 mm |
| L4 stop on the slope | pass | largest tread step 1,039 N (19.9 % of hold) at the step the brakes lock (their step 1,035 N) |
| L5 hill start, rear drive to 1.2× hold | pass | rollback 1.6 mm; one direction change; climbs 1.40 m in 3 s |

### Criteria corrected, with their causes

1. **L1's 1 % at 1 m/s against the continuous rigid value** cannot be met by any semi-implicit integrator at 240 Hz
   when the brake acts from the first step: the sum `h Σ v_k` of a constant deceleration stops `v₀ h/2` short
   (2.08 mm of 61.5 mm). The core gives −2.79 % against the continuous value, +0.62 % against the value at the step,
   and is the 1-D series model at the same step within 0.15 %. The converged model (100 kHz) is +0.5 % against
   rigid. The prototype's own output (`tyre_slip.out` part C) had −12.5 % at 1 m/s; the report's "within 0.3 %" was
   the 10 m/s case only.
2. **L1's "no sign flip after the stop"** contradicts the model: at the stop the brake locks and the carcass's
   wind-up (`F/k_c` = 6.1 mm, 10 J) springs back through the carcass mode at ζ 0.5, so the speed rings. The
   prototype's output shows 5–6 flips too (the report says none). Replace it with "the after-stop motion is the
   carcass mode's free decay" (tested: ratio 0.125 against 0.125).
3. **L2's `|v| < 1e-9`**: the core reads a body held against a constant force at `½ a h` (positions are held through
   the free motion's drift, `c + h J v = 0`; `drift.rs`, `ropes.rs`), here 6.99e-3 m/s while its position is still
   to 1e-16 m/s. Test the position's rate.
4. **L5's drive level** is not specified. 1.3× hold on the rear axle alone is 98 % of the rear tyres' peak grip at
   μ 0.9 and they spin up (physical); 1.2× is used.

### Defects found on the way (each reproduced by a failing test first)

- **Active set** (L1 −1.7 %, wheel over-spinning under braking): the first block solve clamped the brake and the
  tread from the same unconstrained solve, so once the brake saturated the tread sat on the friction limit in the
  unconstrained solve's direction, against its own slip. Fixed: each pass re-solves with the held rows fixed,
  releases a held row whose residual points inside, and re-projects a sliding tread from its free solution.
- **The brake row without a position term** (L5 rolled back 854 mm): a velocity-only `Bounded` row lets a drive's
  torque turn the held hinge `½ α h²` a substep in the free motion; the rear tyres wound the wrong way and the car
  slid back. Fixed with the same position convention as the core's friction rows (`c = ½ h J(q̇_start − q̇_free)`).
  **The core's own joint-friction `Bounded` rows have this property** (a joint held by dry friction against a drive
  creeps); the real core should give them the drift term too.
- **The transport gate's start**: a tyre added to a wheel already rolling started with its gate shut, and its first
  steps were a stiff spring-damper against the rolling slip (first-step tread force = μ N). A tyre on a rolling
  wheel now starts with the gate open.

## Cost (P1)

`bench/time.txt` (wall, no profiling) and `bench/profile.txt` (phases). 100 pickups (2 t body, four sprung trailing
arms, four `LT275/65R18` tyres), each its own Ω tree, driving with a weaving side push, 480 steps after 120, one
thread unless stated. The machine's load was 5–7 from other agents throughout.

| Variant | 10 m/s | 20 m/s | 30 m/s |
|---|---|---|---|
| Tyres, ms a step | 2.126 | 2.142 | 2.264 |
| Cylinders on contacts (the core today), ms a step | 2.749 | 2.865 | 2.875 |
| Tyres, spin rule off, ms a step | 2.729 | 3.868 | 6.315 (2 substeps) |
| Cylinders, spin rule off, ms a step | 3.347 | 4.655 | 7.051 (2 substeps) |
| Tyres, 10 threads | | 1.680 | |
| Cylinders, 10 threads | | 1.977 | |

The tyre's own work at 20 m/s, per tyre per step: prepare (geometry, frozen coefficients, inverse brush) 0.178 µs;
row build 0.058; the block's `J M⁻¹ Jᵀ` 0.195; two block solves 0.463; carcass update 0.005. **Total 0.898 µs**
(0.896–0.906 over 10–30 m/s; 0.95 in a final re-run at a higher machine load, `bench/profile-final.txt`), against 2.5 µs. Not counted there: the generic warm start, impulse store and load
readout of the five rows (shared code, small), and the phase timers' own cost (about 0.01 µs a tyre).

Fleet budget, against `consistency.md`'s 0.40 ms a frame: 400 tyres are 0.36 ms of tyre work a step, 1.44 ms a
60 fps frame of four steps; at 5.1 effective P-cores that is **0.28 ms wall, inside the budget at full detail**,
without the LOD the research said was required (its estimate was 2.7–5.3 ms of work). Soft ground, the 9-sample
patch query and enveloping are not in this number. Ten threads gave only 1.27× on this fleet (100 islands of ~1 ms
each in total; the serial parts of the step and the load of other agents dominate); not investigated.

## Spin rule (K5)

The core already carries spike W's rule; a tyre's wheel touches nothing that reads its angle, so it qualifies with no
change. Measured by breaking the wheel's axisymmetry by 1e-6 of its transverse inertia (the rule then does not apply):

| Speed | RK4 microsteps a tree, on / off | World substeps, on / off | Free motion ms, on / off | Gain, free motion | Gain, whole step |
|---|---|---|---|---|---|
| 10 m/s (25 rad/s) | 1 / 2 | 1 / 1 | 0.717 / 1.263 | **1.77×** | 1.25× |
| 20 m/s (50 rad/s) | 1 / 4 | 1 / 1 | 0.714 / 2.382 | **3.34×** | 1.77× |
| 30 m/s (75 rad/s) | 1 / 3 a substep | 1 / 2 | 0.711 / 3.645 | **5.10×** | 2.78× |

The research's 3–5× holds from 20 m/s; at 10 m/s it is under 2×. The cylinder fleet gets the same rule today
through spike W's round-on-axis exemption, so the tyre's own gain over the core as it stands is the 23–25 % above,
not the K5 factor.

## Determinism

`bench/det.txt`: the 100-pickup fleet on tyres, 2,400 steps, run on 1, 10, 1 and 10 threads. The full-state hash
(every body's pose and velocity, every tyre's 13 carried numbers) is `7daac0e7eb4e39c5` at 1,200 steps and
`75627dd3958e9641` at 2,400 on all four runs. The tyre state is updated per tyre in a fixed order, its block in a
fixed row order with a fixed pass count; the wheel–ground exclusion is by pair.

## Adoption recipe for the real core

**Port, in this order** (each with its tests, each measured in the stress bench):
1. **`Bounded` rows get a position term** (`c = ½ h J(q̇_start − q̇_free)`, gain `1/h`), for joint friction too, not
   only the brake. Today a joint held by dry friction against a drive creeps `½ α h²` a substep. Test: a hinge with
   friction above a constant drive torque holds its angle over 60 s.
2. **`det::cbrt`**, then the brush (`tyre/brush.rs`) with its tests: identity, TY-01a, inverse round trip.
3. **The row kind and the wheel block** (`Kind::Tyre`, `solve/tyre.rs`, `tyre/block.rs`), with the active set as fixed
   here (re-solve after each hold; release a held row whose residual points inside; re-project a sliding tread
   from its free solution each pass). The block's 5 × 5 is cheap; keep it exact.
4. **The frame** (`tyre/frame.rs`): coefficients from the last solved state; the transport gate (open for a tyre
   added to a rolling wheel); the zero-order-hold `h_e`; the carcass update after `store_impulses`.
5. **The world's API** with the pair exclusion by kind (`add_tyre`). Then the patch query (multi-sample, terrain,
   decks) replaces the flat plane.
6. **Tests to keep**: L1 (at the step; against the 1-D model; the carcass mode after the stop), L2 (position rate),
   L3 both brake sets, L4 (tread step = brake-locking step, same step), L5, the determinism hash, P1 in the bench.

**Not done here, needed next:** rolling resistance; `M_z` (pneumatic trail) and camber geometry (the force acts at the
patch point; no trail, no `M_x`); the rolling radius: the rows hold the rim point at the loaded radius, so free
rolling is at `r₀ − δ`, while `V` uses `r_e = r₀ − δ/3` (Pacejka's effective rolling radius needs the slip row's
`J` to carry `(r_load − r_e) ω`); rim bottoming; Savkoor enters only the bound, the tread's inverse uses `μ₀`; sleep
with tyres (the drive-awake fix); L6 (parking steer) was not run; TY-R1 (relaxation against `e^{−s/σ}`) was not
run on the core; the turn row's stiffnesses (`a²/3` spreads) are estimates to verify.

**Changes to the design documents:**
- `tyres.md` §7 and prevalidate §6.3, **L1**: compare the stop with the hand value at the step (`v₀²/2a − v₀ h/2`)
  and with the series model at the same step; replace "no sign flip after the stop" with "the after-stop motion is
  the carcass mode's free decay". Correct prevalidate §2.2/§5.2: the prototype's own output had 5–6 flips and −12.5 %
  at 1 m/s.
- **L2**: test the position's rate; the core reads a held body at `½ a h`.
- **L5**: state the drive level (1.2× hold on a driven axle; 1.3× on one axle at μ 0.9 is wheelspin).
- **TY-02**: needs a measured combined-slip set; none is in hand. Against Nicolas–Comstock the brush is up to 33 %
  low under braking (the research's known isotropic coupling); the pure-slip point against Bakker 1987 is within 7.7 %.
- `tyres.md` §2.4 / prevalidate §4.1: linearise the tread with the inverse brush's Newton slope at the last force
  (closed form), not the secant at `κ_t = u/σ`; give the zero-order hold as `h_e = h (eˣ − 1)/x` in the carcass terms.
- prevalidate §1 and `tyres.md` §2.1 cost: **0.9 µs a tyre a step** measured (not 1.7–3.3); `consistency.md` §3.1 and
  `tyres-tracks-rail.md` §6.2: 400 road tyres fit the 0.40 ms budget at full detail, one substep; the "LOD needed"
  conclusion for road tyres does not hold (it may still for soft ground and the 9-sample patch).
- `decisions.md`: the velocity-only `Bounded` row (joint friction) creeps under a drive; give it the drift term.

## Checks on the spike's own code

- The core's existing suites pass with the tyre code in: `kn-constraint` 27 tests (6 of them the tyre's), `kn-physics`
  119 (6 ignored, as before). A world with no tyres builds no tyre rows; `first_contact` and the joint blocks are
  unchanged.
- `cargo clippy --all-targets` on `kn-constraint`, `kn-physics`, `kn-math`, `kn-articulation` and `kn-tyre-spike`:
  clean under the workspace's denied lints (no `unwrap`, indexing, `as`, panics, functions under 100 lines). The test
  and bench rigs carry a reasoned `allow` for the test-only lints.
- Library code is safe Rust; public tyre APIs use `kn-units`; sources are cited in the doc comments (Pacejka 2012,
  Svendenius 2007, Savkoor 1965, Rhyne 2005, Johnson 1985, Bakker, Nyborg and Pacejka 1987).

## Reproduction

```sh
./spike.sh cargo test --release -p kn-constraint tyre
./spike.sh cargo test --release -p kn-tyre-spike -- --nocapture --test-threads 1
./spike.sh cargo build --release -p kn-tyre-spike --example bench   # add --features profile for the phases
./bench.sh                                                         # bench/time.txt
./spike.sh target/release/examples/bench det 100 2400              # bench/det.txt
```

`spike.sh` waits for a one-minute load under 6, runs silent at low priority with two jobs, a scratch `HOME` and the
target directory inside the spike. No third-party code was added; nothing here comes from any game.
