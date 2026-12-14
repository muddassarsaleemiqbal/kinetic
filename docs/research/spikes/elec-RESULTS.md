# Spike E: exact speed-ups for the electrical network solvers

**Scene D (5,000-bus AC grid): 0.866 → 0.077 ms a step, 11× on average (16× at ×4). Its event steps fall from 1.06
to 0.82 ms, and its worst step from 1.27–2.03 to 0.96–1.09 ms. Scene C (10,000-node DC harness): 0.407 → 0.346 ms, 1.18×, bit
for bit.** The lever for D is exact latency: a part whose inputs did not change is not solved again. At a tolerance of zero
that is safe, and D changes nothing on 97 % of its steps. C has no such lever. Every zone genuinely changes every step: its
battery discharges, and its lamps and relay coils move after the switching, which reaches every zone within a few steps.
So C gains only from scheduling and dropping redundant passes, which are bit-identical. At the owner's bar (C ×6, 13,464
cables) C still costs 1.8 ms a step, 7.2 ms a frame. **The electrics' headroom problem is now C, not D.**

## Setup

- Crates copied from the rebuild at `b3bc73e`: `kn-units`, `kn-math`, `kn-sparse`, `kn-net-core`, `kn-net-protection`,
  `kn-net-heat`, `kn-net-dc`, `kn-net-ac`.
- The [bench](bench/src) rebuilds scenes C and D exactly as `kn-stress/src/scenes/{harness,grid,parts}.rs` do. That
  includes the same seed (1), the 240 Hz step, D's faults every 120 steps for 3 steps, breaker trips and recloses after
  240 steps, and C's 22 switch toggles a step. Neither scene links a port to the world, so a stage's step is the scene's
  controls, `solve` and `commit`. Those two are timed: the stress bench's "network step".
- Baseline reproduces the core: D 0.84–0.94 ms (core 0.88–0.90), C 0.40–0.41 ms (core 0.39).
- Apple M4 (4 performance and 6 efficiency cores), ten Rayon workers, release with thin LTO. The 1-minute load was under
  5 before every run (`waitload.sh`). Each lever is a field of `Settings`, so A/B runs share one binary.
- Final figures: four interleaved runs of each, 720 measured steps after 240 warm ([final-timings.txt](final-timings.txt),
  [scale-timings.txt](scale-timings.txt)). Both paths carry the same phase timers.

| Scene | Baseline avg / median | Fast avg / median | Gain | Event steps, avg / worst | Worst step |
|---|---:|---:|---:|---:|---:|
| D ×1 | 0.866 / 0.847 ms | **0.077 / 0.043 ms** | 11.2× | 1.06 / 1.81 → 0.82 / 1.09 ms | 1.27–2.03 → 0.96–1.09 ms |
| D ×4 | 2.90–3.17 ms | **0.18 ms** | 16–17× | 2.92–3.26 → 0.86–0.87 ms | 3.57–3.82 → 0.96–0.98 ms |
| C ×1 | 0.407 / 0.404 ms | **0.346 / 0.343 ms** | 1.18× | every step is an event | 0.55–0.57 → 0.48–0.72 ms |
| C ×6 (13,464 cables) | 2.13–2.19 ms | **1.79–1.89 ms** | 1.17× | every step is an event | 2.9 → 2.2 ms |

Excluded outliers: one C baseline run (worst 9.8 ms) and one C ×6 fast run (worst 13.6 ms) each had a single system
stall; their medians match the other runs.

"Fast" is `latency + lean + sched` (below).
- **D:** 2,842 of its 2,880 part-steps are skipped. What remains on a quiet step is 200 breaker commits, four port lines
  and the fork-joins.
- **Event step:** one 5,157-node part solved on one thread while the other three rest.

## What C and D cost (profile, one thread)

- **D:** stamping 45 %, triangular solve 18 %, the two residual passes 18 %, commit 3 %. The factorisation is 4 %, because
  `Lu::factor` already keeps it while the stamped matrix is unchanged.
- **C:** stamping 32 %, factorisation 27 %, triangular solve 19 %, commits about 15 %.
- **C at ten threads:** the 44 zones' Newton CPU totals 1.84 ms a step against 1.16 ms on one thread (efficiency cores
  and contention). The heaviest zone takes 0.10 ms. Untouched zones still average 2.9 Newton iterations a step and are 57 %
  of the CPU: lamps warm, relay coils move and the battery discharges.

D is not a bitwise fixed point on quiet steps:
- Each step's linear solve is one refinement step. It moves every potential by its rounding, at most 3e-12 of any load
  or line reading.
- The 16 nodes of the four generators' unearthed sides (star point and delta primary) are tied to earth only by GMIN, so
  their common mode random-walks about 0.05 V a step.
- No skip can therefore be bit-identical to the baseline on D. The standard used is the baseline's own error, measured
  below.

## The levers

### 1. Exact latency (`Settings::latency`, [latency.rs](crates/kn-net-core/src/network/latency.rs)): adopted

This is SPICE latency at a tolerance of zero (Rabbat, Sangiovanni-Vincentelli & Hsieh, *IEEE Trans. Circuits Syst.*
23(12), 1976; Newton & Sangiovanni-Vincentelli, *IEEE Trans. CAD* 3(4), 1984). A part's solve reads its potentials, its
elements' stamps (`eval` takes `&self`), the step and frequency, and its junctions' last linearisation points. A part is
skipped when all of these hold:
- **Its last solve rested.** A nonlinear part must have converged at its first iteration with its points unchanged. A
  repeat is then the same computation, bit for bit.
- **Linear parts:** the refinement must have stagnated (residual not halving, the stopping rule of Moler, *J. ACM*
  14(2), 1967; Higham, *Accuracy and Stability*, §12.1) for two solves in a row.
- **The commit did not move it.** No port rate moved and no Newton finish ran.
- **Elements that may change their own stamp at commit gave the same stamp after it.** That means `steady() == false`:
  a breaker's trip, a battery's charge.
- **Every element handed out since gives the same stamp as before.** That covers `get_mut` and `set_motion`.
- **The step and frequency are equal.**

"Same stamp" means the element's `stamp_key()` when it gives one (breaker, fault and switch: open or closed; generator:
speed), else its flows and Jacobian compared bit for bit.

Inside a skipped part:
- Steady, untouched elements do not commit, since their commit is a function of their potentials.
- Port lines are reused.
- Nothing is gathered or scattered.

A part whose commit changed a stamp is untracked for a doubling cooldown of up to 64 steps. That is why C pays nothing
for it (its hash is unchanged).

Two element-API additions:
- `steady()`: true for line, load, generator, fault, transformer, resistor, switch, diode, convection and conductance.
- `stamp_key()`: given by breaker, fault, switch and generator.

The default for both is the safe one.

### 2. Lean linear commit (`Settings::lean`): adopted, bit for bit

A linear part's solve already computes the residual at its answer. The commit's check evaluated every element again at the
same potentials to find the same number. D's hash is unchanged (`3251a8879e7cc849`). It removes one of D's four element
passes on every solved step.

### 3. Scheduling and empty passes (`Settings::sched`): adopted, bit for bit

- Parts are solved heaviest first: touched since the last solve, then last iterations × unknowns, one part a task.
- At the commit, a part whose residual is already known within tolerance takes no task and no gather.
- A motion correction with nothing to move skips its parallel pass. That pass cost about 20 µs of fork-join on ten
  threads.
- Each part's nonlinear flags are kept, so a stamp no longer asks all 340 elements to find its 12 diodes.
- Element commits run in smaller tasks.

C's hash is unchanged, at 1 and 10 threads. C 0.41 → 0.33–0.35 ms.

### Measured, not adopted

- **Cable heat nodes out of the electrical parts** (`Settings::split_decoupled`, `Element::groups`: the cable's
  terminals as {a, b} and {heat}).
  - The equations are the same: the cable's heat and resistance come from its last commit, so its Jacobian couples
    nothing. In C every potential and current agrees to 5e-11 relative, every one of the 501 fuses blows on the same step
    at the same time, and the heat audit (Σ C ΔT against Σ dt (I²R − UA ΔT)) closes to 9e-11 of the flows (baseline
    6e-12).
  - Alone it was slower: 2,244 one-node parts, 0.60 against 0.42 ms.
  - Bundling small linear parts into block-diagonal bundles made it 0.38 ms at ten threads, 0 % at one, and nothing on top
    of `sched`.
  - Bundling also broke the copied test `a_part_that_cannot_be_factorised_does_not_stop_the_others`: a singular part in a
    bundle stops its neighbours.
  - The model-reduction report's "C 25–35 % from thermal decoupling" does not hold: the heat rows are cheap to eliminate.
- **Partial refactorisation along the elimination tree** (`Settings::partial`, `Lu::set_partial`, `Program::run_marked`).
  - It redoes only rows whose values changed and their ancestors (Liu, *SIAM J. Matrix Anal. Appl.* 11(1), 1990), and is
    bit for bit (C and D hashes unchanged).
  - C redoes 30 % of rows, but every diode row's ancestors include the bus row, which carries most of the elimination
    work. No gain: C 0.407 against 0.398.
  - D's event steps redo 4 % of rows, but the factorisation is not where D's event step goes.
- **Kron reduction of passive feeders**: not built. With latency, D's average is already 11–16×, so the report's
  estimate of 4–6× on D's average is superseded.
  - What remains is event steps (2.5 % of steps, 0.82 ms, inside the 16.7 ms hitch budget).
  - On an event the LV bus voltage moves, so every feeder of that generator needs its interior potentials and every
    element's commit anyway. Kron would save the stamps and factorisation of the 24 unchanged feeders, about half the event
    step at most.
  - It would not change bits less than latency already does.
- **Multirate cable heat at 60 Hz** (the brief's slower, conservative coupling): not taken. It cannot make C's zones
  latent, because batteries, lamps and relays still change every step. Split heat nodes are already free (above), so it
  would save nothing.

## Exactness ([verify.txt](verify.txt), [hashes.txt](hashes.txt))

**D, fast against baseline, 1,440 steps (6 s, 11 trips):**
- **Protection:** identical. Same breakers, same steps, same trip times; the closed/open state matches every step.
  Breaker thermal state agrees to 3.5e-14.
- **Currents and voltages:**
  - Line and breaker currents: within 3.7e-8 A (5e-12 of the 3.6 kA fault current). The largest relative differences,
    1.7e-8, are on milliamp neutral currents.
  - Load voltages: within 9.2e-10 V.
- **These sit at the baseline's own error.**
  - The difference appears on event steps, where both runs make one refinement solve from starting points a rounding
    apart.
  - The baseline corrects its own event-step answer by up to 8.6e-9 A on the next step; the variant differs by about
    twice that, two independent roundings.
  - On quiet steps the baseline itself moves load readings by up to 2.1e-10 V.
  - The floating HV common mode differs by up to 0.12 V. It random-walks in the baseline too, and no element's voltage
    or current depends on it.
- **Conservation:** worst KCL imbalance 0.13 of tolerance (baseline 0.12). Load power plus line loss agrees to 7e-14.

**C, fast against baseline, 1,440 steps:** the full state is identical bit for bit at every step. This covers all 501
fuse blows and the heat audit.

**Circuit fuzz** (the rebuild's `NetTrial`, ported to [fuzz.rs](bench/src/fuzz.rs)): 300 random circuits, seeds
200000 onward, 240 steps each, baseline and variant side by side.
- **sched:** 300 of 300 identical bit for bit.
- **latent / fast:** 282 of 300 identical. Worst current difference through any element (each element's own law at both
  runs' potentials, in its end-of-run state) is **1.5e-11 A**, against the 1e-6 A tolerance.
  - The worst node difference, 5.6e-6 V (seed 200826), is the common mode of a battery stack tied to earth only by GMIN
    and open elements.
  - Before the stagnation rule, a stop after two solves left an ill-conditioned circuit 1.2e-5 V off its refined answer
    (seed 200846). The rule cut that to 2.5e-12 V.
- Every variant holds the fuzzer's invariants on 299 seeds. **Seed 200082 fails at step 0 in the baseline as well**
  (unconverged after 100 iterations, residual 3.5e-5): a fault in the rebuild's core, not this spike's.

**Determinism:** every variant's every-step full-state hash is the same at 1 and 10 threads and on repeats.

| Scene, 480 steps | base | sched | latent | fast |
|---|---|---|---|---|
| D | `99a02eccf178b831` | `99a02eccf178b831` | `8b6cd73db5293587` | `8b6cd73db5293587` |
| C | `05a1bf8ce64e3689` | `05a1bf8ce64e3689` | `05a1bf8ce64e3689` | `05a1bf8ce64e3689` |

**Copied tests:** all 33 pass with the default settings, with `KN_SPIKE=latent` and with `KN_SPIKE=fast` (the settings
default reads it, so the crates' own tests run every lever). With `KN_SPIKE=split`, 32 pass and the singular-part test
fails (above).

## Adoption recipe

1. **`lean` first** (one line in `Component::iterate`'s linear branch): bit for bit. Gate it on the scene hashes being
   unchanged.
2. **`sched`** (`newton.rs::schedule`, the commit's idle parts, the empty motion correction, `nl_flags`, commit task
   size): bit for bit. Gate on every scene's hash at 1 and N threads.
3. **`latency`:**
   - Add `Element::steady` and `Element::stamp_key` with safe defaults, and opt in the elements listed above.
   - Add `network/latency.rs`, the component fields (`latent_ready`, `calm`, `cooldown`, `residuals`, …) and the touch
     hooks in `get_mut` and `set_motion`.
   - D's hash changes.
   - Gates:
     - D's trip log identical to the old core over at least 1,440 steps.
     - Readings within twice the old core's own next-step correction.
     - The circuit fuzz's element-current difference under 1e-9 A.
     - Hashes at 1 and N threads.
     - A debug shadow check that re-solves a skipped part and compares currents (not built here).
   - Element authors must set `steady` and `stamp_key` truthfully; the shadow check is what catches a wrong one.
4. **Leave out** `split_decoupled` with its bundling, and `partial`.
5. **Next for C:**
   - Its cost is genuine Newton work on zones that all change, and no exact lever is left.
   - The candidates are engineering: typed SoA stamps (#78), a cheaper commit (lamp `pow`), keeping work off the efficiency
     cores.
   - Or tolerance-level reformulations: condensation onto the diode nodes (network-solvers lever 1), or tearing each zone
     at its bus (Kron's diakoptics). Each needs its own proof.
   - Seed 200082 should be filed against the core.

Spike-only additions, not for adoption:
- `kn_net_core::phases` (timers), `Network::skipped_parts` and `Network::element`;
- `KN_SPIKE` in `Settings::default`;
- the `kn_sparse` partial-row counters.

## Reproduce

From this directory:
- `./build.sh` builds this workspace only, at one job and nice 10, refusing at load ≥ 6.
- `./build.sh run time <c|d> <base|lean|latent|sched|fast|all|split|partial> [steps] [warm] [threads]`.
- `./build.sh run compare <c|d> <variant> <steps> <threads>`.
- `./build.sh run hash <c|d> <variant> <steps> <threads>`.
- `./build.sh run fuzz - <variant> <from> <seeds>`.
- `KN_SPIKE=fast ./build.sh test -p kn-net-dc …`.
- `ELEC_K=6` scales the scenes.
- Every run sets `KINETIC_SILENT=1`.
