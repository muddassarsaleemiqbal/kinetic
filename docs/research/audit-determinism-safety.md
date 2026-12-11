# Determinism and safety audit: simulation core

Repo: `kinetic-rebuild`. Date: 2026-12-11.
Scope: `kn-physics`, `kn-rope`, `kn-structure`, `kn-net`, `kn-net-core`, `kn-net-fluid`, `kn-sparse`, `kn-units`,
`kn-math`, `kn-stress`, plus the sibling crates that `World::step` calls into (`kn-contact`, `kn-constraint`,
`kn-articulation`), which were read selectively.

Method: reading only. Nothing was built, run or tested, and no file in the repo was changed. Every finding below was
checked against the surrounding code; pattern matches that turned out harmless are listed under "Checked and found
sound", not as findings. Paths are relative to the repo root.

## Summary

| Severity | Count |
|---|---|
| bug | 0 |
| risk | 9 |
| nit | 11 |

**No determinism bug was found in the ten crates.** Every parallel loop that feeds a result collects in index order,
sorts a total order before merging, or reduces over integers or an associative maximum. No `HashMap`/`HashSet`, no raw
transcendental call outside `kn_math`, no `mul_add`, no wall-clock time and no pointer ordering reaches simulation
state. The one rule-4 item (`unsafe`) is clean: the workspace sets `unsafe_code = "forbid"` (`Cargo.toml:52`) and no
`unsafe` appears in these crates.

The risks are of three kinds: a determinism gate that cannot see most of the state it is meant to protect; missing
guards at public boundaries (step length, non-finite inputs, constructor divisors); and one silent-garbage path after
a failed factorisation.

## Findings

### kn-stress (the determinism gate)

**R1. risk: the thread-count gate compares only positions, and only of a box pile.**
`crates/kn-stress/src/hash.rs:40-63`; the test is `crates/kn-physics/src/tests.rs:502-525`.
- Hazard: `one_thread_and_many_give_the_same_bits` hashes the **position** of each body after 30 steps. It leaves out
  rotations, velocities, kept impulses and sleep state. `Hasher::world` (pose and velocity) and `Hasher::network`
  (node potentials) leave out everything else that carries state between steps: contact impulses, joint and coupling
  impulses, rope free lengths and impulses, cylinder oil, accumulator contents, hose flows, valve spool positions,
  drum rope length, and the loop armature (`loop_design`). The scene has no rope, loop joint, coupling or network.
- Scenario: a scheduling-dependent result in a warm-start impulse or in an element's committed state is identical in
  every hashed quantity for some steps, so the gate passes. It surfaces later, in a scene the gate does not run.
- Fix: hash the full state (every element's readouts, impulses, rope segments, sleep flags) and add a coupled scene
  with ropes and loop joints to the 1-thread / N-thread comparison.

### kn-net-core

**R2. risk: the triangular solves return silent garbage when no valid factorisation exists, and `commit` runs on that path.**
`crates/kn-sparse/src/lu.rs:247-251`, `:267-316`, `:319-352`; `crates/kn-net-core/src/network.rs:215-216`;
`crates/kn-net-core/src/network/ports.rs:184-189`.
- Hazard: `solve`, `solve_at` and `solve_using` never check that `factors` is non-empty or matches the stamped
  matrix. `factor` clears `factors` when it fails (`lu.rs:190-192`) but leaves `inverse` holding the values of the
  last successful factorisation. A solve then treats `L` and `U` as zero and multiplies by the stale inverses.
- Scenario: a component's matrix is singular, so `solve()` returns `Err(Singular)`. The caller still calls
  `commit()` (the harness does: `crates/kn-stress/src/stage.rs:84-89` drops the `bool` from `solve`, and `:112-113`
  commits). `correct_for_motion` runs first, before Newton retries, and adds `b * stale_inverse` to that component's
  node potentials. Nothing reports it. The result is deterministic, but wrong and unreported.
- Fix: make the solves return `Option`/`Result` (or clear `inverse` on failure and refuse to solve) and let
  `correct_for_motion` skip a component whose factorisation failed.

**R3. risk: a zero step length is accepted and poisons element state permanently.**
`crates/kn-net-core/src/network.rs:202-208`; `crates/kn-net-fluid/src/cylinder.rs:124`, `accumulator.rs:96`,
`volume.rs:48`; `crates/kn-constraint/src/settings.rs:8-18` and `:43-45`; `crates/kn-physics/src/world/readout.rs:43`;
`crates/kn-constraint/src/lone/solve.rs:198`.
- Hazard: `Network::solve(dt)` does not check `dt > 0`. Every state-carrying element divides by it. On the physics
  side `Settings { step, substeps, gravity }` is a plain public struct with no validation, and `h` feeds
  `c.lambda / h`, `1.0 / h` and `0.25 / h`.
- Scenario: `Settings::step = 0` (or a network stepped with `dt = 0` once, for example from a paused clock). The
  cylinder's flow is `(now - before) / 0`: infinity, or NaN when the two are equal. Newton never converges, the
  commit still runs, and `Cylinder::oil` becomes NaN. That state is kept, so every later step is NaN too, even after
  `dt` becomes valid again.
- Fix: reject `dt <= 0` or non-finite in `Network::solve`, and validate `Settings` (finite `step > 0`, `substeps >= 1`,
  finite `gravity`) at `World::new`.

**R4. risk: a port's damping is a finite difference with no guard on its sign or finiteness.**
`crates/kn-net-core/src/network/ports.rs:142`, `:119-123`.
- Hazard: `delta = 1e-3 * max(|rate|, 1.0)` and `damping = -(pushed - effort) / delta`. A non-finite `rate` makes
  `delta` NaN, hence NaN damping and a NaN right-hand side. An element whose effort is not monotonic in its rate over
  the nudge gives a negative damping. `Network::drive` returns it unchanged.
- Scenario: the multibody solver hands a NaN joint rate to `set_motion` after a fault. `drive()` yields NaN torque
  and damping; or a valve element yields negative damping, which the joint drive would otherwise solve as
  energy-injecting. In both cases the only guard is downstream: `World::set_joint_drive` clamps at
  `crates/kn-physics/src/world/api.rs:232` with `f64::max`, which also turns the NaN into 0 (see N2), hiding the
  fault. I did not observe a negative value; this is the absence of a guard, by reading.
- Fix: in `linearise_ports`, require `damping.is_finite() && damping >= 0.0` and otherwise report the port as
  failed rather than emit a line.

### kn-net-fluid

**R5. risk: constructors divide by parameters that can be zero, with no check.**
`crates/kn-net-fluid/src/valves.rs:35`, `:52-54`, `:178-179`, `:217`; `pump.rs:37`, `:69`, `:114`;
`motor.rs:39`, `:72`, `:116`.
- Hazard:
  - `Relief::new`: `slope = rated / (0.1 * cracking)`. `opening()`: `flow / rated`.
  - `Pump::new`, `HydraulicMotor::new`: `leakage = ... / rated`; `effort`: `... / efficiency`.
  - `Thermostat`: `opening()` divides by `full - opens`; `commit` computes `exp(-dt / lag)`.
- Scenario: a relief valve with `cracking = 0` has `slope = inf`; shut, its flow is `inf * open + leak`, so the
  node never converges. A pump with `efficiency = 0` reports `0 * Δp / 0 = NaN` as its torque at zero pressure, and
  that NaN becomes the shaft's drive. A thermostat with `lag < 0` gets `exp(+inf)` and a NaN wax temperature.
  Whether the content layer validates these was not checked; this crate does not.
- Fix: return `Option`/`Result` from these constructors (or clamp with a documented floor) for `cracking > 0`,
  `rated > 0`, `0 < efficiency <= 1`, `full > opens`, `lag > 0`.

### kn-physics

**R6. risk: public entry points accept non-finite values.**
`crates/kn-physics/src/world/api.rs:136-137`, `:222-234`, `:237-249`; `world/topology.rs:204-221`, `:311-360`.
- Hazard: `add_body` checks the shape's size and the density only (`limits.rs:77-94`), not the pose or the starting
  velocities. `apply_force`, `set_joint_drive` and `teleport` check nothing. `couple` accepts any `ratio`, including
  NaN and infinity.
- Scenario: a part with a NaN starting velocity, a NaN force, or a coupling ratio of `inf` enters the world. The
  solver then freezes the tree at its next `keep_momenta` and counts a fault, so the tree goes to sleep where it
  stood. That is a safe outcome, but the cause (bad input) is recorded as a solver fault, and a NaN coupling
  `rest` is kept for good.
- Fix: validate finite pose, velocity, force, drive and ratio at these four entry points and return an error.

**R7. risk: the loop armature is hidden history: path-dependent, never lowered, and reset by a teleport.**
`crates/kn-physics/src/world/loops.rs:45-67`, `:140-172`; `crates/kn-physics/src/world/topology.rs:346-351`.
- Hazard: `raise_loop_design` raises `LinkDynamics::loop_design` to `2 * max(weight share, actuator force)` and
  never lowers it. The module says the design force "depends only on the masses and joints", but the actuator term
  is `|effort - damping * qd|` taken from the **live** joint rate (`loops.rs:60-61`), which the armature itself
  changes. `teleport` sets `l.dyn_ = LinkDynamics::default()` (`topology.rs:350`), which zeroes `loop_design`;
  no other edit does.
- Scenario: two worlds with identical visible state (poses, velocities, impulses) give different armatures, and
  so different next steps, if one was teleported and the other was not, or if they reached that state by different
  routes. A replay or save that does not serialise `loop_design` diverges. Within one run it is deterministic.
- Fix: derive the design force from masses and the drive's `effort` alone (drop the `damping * rate` term), or
  make it a serialised, explicitly reset piece of state; do not reset it in `teleport` alone.

### kn-rope

**R8. risk: the two-circle tangent is a fixed 24-step iteration with no convergence check.**
`crates/kn-rope/src/tangent.rs:84-99`.
- Hazard: `common` alternates tangents for at most 24 rounds and stops when the move is under `scale * 1e-15`.
  It converges geometrically only "while the circles are apart". Nothing checks that it did.
- Scenario: two rims of the same rope whose centres are closer than the sum of their radii (a rope threaded
  through sheaves that touch or overlap after a crash). The iteration does not settle; the tangent points depend
  on where 24 rounds happened to stop, so the span length, and so the tension, jitters with tiny pose changes.
  `World::add_rope` (`world/ropes.rs:93-123`) validates each rim's size and axis, not their separation.
- Fix: after the loop, return `None` (or the last converged pair) when `moved > scale * 1e-9`, and have the rope
  treat that span as slack.

### kn-units

**R9. risk: `Kelvin::saturating_add` admits positive infinity.**
`crates/kn-units/src/temperature.rs:51-54`.
- Hazard: `Kelvin::new` rejects non-finite input (`:27`), but `saturating_add` keeps any `t` with `t > 0.0`, and
  infinity passes. The type's documented guarantee ("never below absolute zero", never NaN) therefore has a gap.
- Scenario: a heat network node solves to `+inf` (a divide by a zero conductance). The next `Kelvin + DeltaKelvin`
  stores `inf`; `to_celsius` and any later difference give `inf - inf = NaN`, one step after the check that was
  meant to catch it.
- Fix: in `saturating_add`, return `ABSOLUTE_ZERO` (or clamp) when `!t.is_finite()`, matching `new`.

### Rule breaches (nit)

**N1. nit: inherent `f64::max` / `f64::min` where the crate's convention is the deterministic versions.**
`crates/kn-structure/src/member.rs:113`, `:135`, `:151`, `:175`, `:192`; `crates/kn-structure/src/frame.rs:279`.
- Hazard: these drop a NaN operand instead of propagating it, and pick a signed zero by platform convention.
  `kn-units` documents the opposite rule (`crates/kn-units/src/lib.rs:18-19`).
- Scenario: with finite inputs the results are identical (traced: the signed-zero cases feed squares or a
  `<= 0.0` test). With a NaN section dimension or load, the stress comes out finite instead of NaN, so a bad
  input is hidden rather than flagged.
- Fix: use `kn_math::det::max` / `det::min` at these six sites.

**N2. nit: `World::set_joint_drive` masks a NaN damping as zero.**
`crates/kn-physics/src/world/api.rs:232`.
- Hazard: `damping.max(0.0)` is the inherent `f64::max` on a bare `f64` (the unit was unwrapped at `:227-228`), so
  `NaN.max(0.0)` is `0.0`.
- Scenario: see R4. A NaN drive damping from a failed port becomes a joint with no damping and no NaN to trip
  the solver's non-finite check.
- Fix: `damping = kn_math::det::max(damping, 0.0)` (or reject a non-finite drive, R6).

**N3. nit: `soft_positive` yields a NaN slope for `eps = 0` at `x = 0`, and for infinite `x`.**
`crates/kn-net-core/src/stamp.rs:35-38`.
- Hazard: `x / r` with `r = sqrt(x*x + eps*eps)`.
- Scenario: not reachable today: the only callers pass `KNEE = 2e4` (`valves.rs:40`, `:99`). It is a trap for the
  next caller, and `x = inf` gives a NaN slope (the line search then backs off).
- Fix: assert or clamp `eps > 0`, and return `(inf, 0.0)` for non-finite `x`.

**N4. nit: `Complex::div` by zero gives NaN with no guard.**
`crates/kn-math/src/complex.rs:103-114`.
- Hazard: Smith's algorithm computes `o.im / o.re = 0/0` for `o = 0`.
- Scenario: an AC element dividing by a zero impedance yields NaN flows and a residual that never converges,
  rather than `SolveError::Singular`.
- Fix: document it, or have callers test the divisor's magnitude first.

**N5. nit: the pivot inverse can overflow.**
`crates/kn-sparse/src/lu.rs:206-212`.
- Hazard: a pivot that is finite but below about `5e-309` passes the check, and `1 / pivot` becomes infinity.
- Scenario: unlikely with the `1e-10 * diagonal` shunts (`kn-net-core/src/network/component.rs:22`); frames built by
  `kn-structure` have no shunt.
- Fix: also require `(S::ONE / pivot).finite()` before accepting the pivot.

**N6. nit: `base * MAX_SPLIT` can overflow in a debug build.**
`crates/kn-physics/src/world/step.rs:138`.
- Hazard: with an absurd `settings.substeps` (above `usize::MAX / 16`) the bound wraps, or panics in debug.
- Scenario: only with an invalid `Settings`; see R3.
- Fix: `base.saturating_mul(MAX_SPLIT)`.

**N7. nit: unguarded divisions in `kn-rope`, unreachable through the world API.**
`crates/kn-rope/src/spool.rs:30-31`; `crates/kn-rope/src/rope.rs:285-287`, `:293-301`.
- Hazard: `width / diameter`, `stiffness / free`, and `soft` returns `(NaN, 0)` when `free = 0` (`inf / inf`).
- Scenario: `Rope::new` always sets `free >= 1e-3`, and `World::add_rope` validates `diameter > 0` and
  `stiffness > 0` (`world/ropes.rs:117-118`). The fields of `Rope` are public, so a hand-built rope can reach it.
- Fix: validate in `Rope::new` and return `Result`, or make the fields private.

**N8. nit: a NaN stress never breaks a member.**
`crates/kn-physics/src/world/readout.rs:77`.
- Hazard: `stress.utilisation >= 1.0` is false for NaN.
- Scenario: a NaN joint load leaves the member intact with `stress = Some(NaN …)` shown to the player. The tree
  is frozen elsewhere, so this is a display and consistency issue.
- Fix: treat a non-finite `von_mises` as broken (or as a fault).

**N9. nit: a zero-area section gives infinite or NaN stresses; the inertia inverse has no scale test.**
`crates/kn-structure/src/member.rs:164-199`; `crates/kn-structure/src/frame.rs:325-330`.
- Hazard: `force.x / area` and `moment / iy` with zero section properties; `inertia.inverse()` is guarded only by
  `det != 0` and finite.
- Scenario: a `Rectangle` section with a zero side. A frame built with it fails to factorise (singular), but
  `Section::stress` on its own returns NaN or infinity.
- Fix: reject non-positive section dimensions in `Member`, and scale-test the determinant as `spread` does
  (`frame.rs:280`).

**N10. nit: readouts divide by unvalidated sizes.**
`crates/kn-net-fluid/src/tank.rs:34-36`, `:46-48`; `crates/kn-net-fluid/src/hose.rs:155-158`.
- Hazard: `contents / floor`, `contents / capacity`, `flow / bore area`.
- Scenario: a tank with zero floor area, or a hose with a zero bore (whose `law` is a safe zero), reports
  infinite level, fill or speed to the UI.
- Fix: validate the constructor arguments, or return zero for a zero divisor.

### kn-constraint (outside the ten crates; read because `World::step` depends on it)

**N11. nit: a panic inside a stage block hangs the barrier instead of crashing.**
`crates/kn-constraint/src/lone/stages.rs:192-210`.
- Hazard: each thread claims blocks with `fetch_add` and then spins until `finished == n`. If a block panics, its
  `fetch_add` on `finished` never runs and every other thread spins forever.
- Scenario: no panic path was found in library code, so this is a defence gap only.
- Fix: wrap `self.work(...)` so a panic still increments `finished` (a guard), or bound the wait.

## Checked and found sound

- **`World::step` and its phases** (`kn-physics/src/world/step.rs`, `islands.rs`, `pool.rs`): every parallel result
  is `collect`ed in index order or written to disjoint trees. The float reductions are `kn_math::det::max`, which is
  associative and commutative (NaN absorbing, a true order otherwise). The integer reductions (`step.rs:265`,
  `kn-constraint/src/substep.rs:141-164`) are order-independent. The union-find for islands is sequential and roots on
  the lower index. Which pool a step runs on (`pool.rs:39-61`) depends on thread count and tree count, but not any
  result.
- **Reused buffers**: `lone.speeds` is rewritten for every tree on every step (`kn-constraint/src/lone/substep.rs:243-272`)
  before `update_sleep` reads it. `Lu::scratch` is taken and returned per call. The per-thread scratch in
  `linearise_ports` and `correct_for_motion` is fresh (`for_each_init`). `Component::work` buffers are cleared where
  they are filled.
- **`kn-net-core`**: components are solved independently in parallel and scattered in order; the port nudge list is
  built sequentially and its lines pushed in element order. `commit`'s imbalance is a sequential fold. The line
  search backs off on a NaN residual.
- **`kn-sparse`**: sequential; minimum-degree ordering uses `BTreeSet`, so ties break on index. `solve_block` performs
  each side's arithmetic in the same order as `solve_using`, so a case's bits do not depend on its place in a chunk.
- **`kn-contact/src/broad.rs`**: all parallel outputs are sorted (`par_sort_unstable` over `(usize, usize)` or
  `(u64, u32)`, a total order) and merged deterministically.
- **`kn-constraint/src/lone/stages.rs`**: block claiming is scheduling-independent because a colour has at most one
  constraint on any body, so no two blocks of a stage touch the same body; stage barriers use Release on the done
  counter and Acquire on the wait. The serial path (`bundles < 256` or one thread) visits stages and blocks in the
  same order. The four-lane `Wide::max`/`min` (`lone/wide.rs:121-131`) reproduce `kn_math::det` exactly.
- **`kn-math`**: every transcendental function goes through `libm`; `rotation_vector` uses `atan2`, so no `acos`
  domain problem. No `mul_add` anywhere in the ten crates.
- **`Hose::law`** (`kn-net-fluid/src/hose.rs:100-145`): the bracket is valid (`phi(Re) >= 64 Re` on the whole range),
  and the iteration count is fixed, so it is deterministic.
- **`orifice_flow`** (`kn-net-fluid/src/orifice.rs:18-26`): `dp * dp` overflows only above about `1e154 Pa`, which is
  not reachable.
- **Library-code rule**: no `unwrap`, `expect`, `panic!`, `unreachable!`, `as` casts or slice indexing outside tests
  in the ten crates. The `unwrap`s in `kn-stress/src/fuzz/circuits/reduce.rs:25-44` are inside an `#[ignore]`d test
  tool.
- **Wall-clock time**: `Instant` appears only in benchmark and stress harness code (`kn-stress/src/bench.rs`,
  `stage.rs`, `composite.rs`) and in an example, and feeds timing output only.

## Coverage limits

- Nothing was executed, so every finding is by reading. The two that most deserve a test are R1 (a full-state hash
  across thread counts on a rope-and-loop scene) and R2 (commit after a singular solve).
- `kn-contact/src/narrow.rs` and `set.rs`, `kn-constraint/src/block*`, `dense.rs`, `part/`, `rows.rs`, and
  `kn-articulation` were checked by search (parallel iterators, reductions, sorts, hash maps, transcendental calls),
  not read line by line. Their reductions are sequential `.sum()`/`.fold()` over iterators, with no rayon use in
  `kn-articulation`.
- `kn-net-ac`, `kn-net-dc`, `kn-net-heat`, `kn-net-protection`, `kn-body`, `kn-geom`, `kn-couple` were not audited,
  beyond `kn-couple/src/port.rs` to trace how a port's damping reaches the joint drive.
- Whether the content layer validates the constructor arguments in R5, and whether saves serialise `loop_design`
  (R7), was not checked.
