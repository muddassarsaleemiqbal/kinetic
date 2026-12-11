# Spike M: maximal coordinates with a direct sparse LDLᵀ — results

Standalone crate, safe Rust (`#![forbid(unsafe_code)]`), `f64` throughout, one dependency (`rayon`, MIT or
Apache-2.0). Built against `../SPEC.md`. Measured on an Apple M4 (4 performance + 6 efficiency cores), release
build, `rustc 1.99.1`, one run at a time. Each run started only when the 1-minute load average was under 5
(1 thread) or 4 (10 threads). Other agents were using the machine (load 3.6–5.5 during the runs), so the
**worst** step times include scheduler noise. Means and p99s are medians over 3 repeats.

## Verdict

**Don't switch the core to this method yet.** Its linear algebra is excellent, and on smooth scenes it is about
3× faster than Spike R at equal or better accuracy. But its contact solve does not converge through an impact or
in a pile, and that is the part a game core can least do without.

- **Smooth scenes: fast and exact, at one setting.** S1's 360-body train runs at 0.38 ms a step (Spike R: 1.00 ms).
  S2's 91-body loop machine runs at 0.16 ms (R: 0.50). The 910-body, 300-loop machine runs at 1.72 ms on 1 thread
  and 0.54 ms on 10 (R: 5.48 / 1.47). The contacts are rigid: penetration is 6e-14 m (R's soft contacts: 9e-5 m),
  joints close to 1e-13 m, and the friction cone holds to 1.2e-6. All of S3 passes. State hashes are bit-identical
  on 1 and 10 threads in every scene.
- **Impacts and piles: the contact solve fails.** I dropped the same train from 5 cm (S1-drop). Newton hits its
  16-iteration cap in 428 of 480 steps (89 %) and does not recover in 2 s. The step costs 3.9 ms, 10× the smooth
  cost, and the answer is unconverged. On piles of touching boxes (S4), every step from 64 boxes up is
  unconverged. At 180 boxes the cost is 125 ms a step and the pile drifts 1.2 m (it collapses).
- **Root cause (diagnosed, not fixed).** Each contact is solved by an augmented Lagrangian with a single global
  penalty, ρ = 2000 × the body's mass. Its sticking band is about 1e-4 m/s wide, so every Newton step jumps across
  it and the sliding friction flips sign. A wheel's contacts feel the whole 331 t train through the hitches, so a
  smaller ρ would converge at about 0.9995 an iteration. The inherited global "slip-reversal" step clamp hides the
  chatter in steady rolling, but after an impact it pins the step at 2–5 % of a Newton step. I fixed three
  inherited defects and tried six remedies (listed below); none converges the drop. The standard fixes are a
  per-contact ρ scaled by the Delassus diagonal with a merit-function line search (Alart & Curnier's proximal
  form), or a convex or interior-point contact solve (Todorov 2014; Castro et al. 2022). Either is a new contact
  solver, not a tuning change, and it is exactly the "unpriced LCP/friction active set" that `verify-claims.md`
  §1.4 warned about.
- **Parallelism is islands, not the factor.** S1 is one island, and 10 threads give 0–10 % (nested dissection);
  the proposal's 29.7× does not appear. S2-10's ten arms are ten islands: 3.2× on 10 threads.

**What would justify a switch:** a follow-up spike that keeps this LDLᵀ and replaces the contact solve, then
converges S1-drop and the 180-box pile in about 2–3 factorizations a step. Short of that, the reduced core
(Spike R) is the safer choice. Its own weak points are soft contacts, one core per island, and dense O(L³) loop
blocks. This spike's sparse LDLᵀ is a proven answer to the last of those: S2's 300 loops close to 4e-14 m at
0.16 ms per 30-loop arm. A hybrid (R's tree and contact solver, with loop rows solved by a sparse LDLᵀ) is
worth weighing.

## Results (primary: minimum-degree ordering, BDF2, 1 substep; one setting for every scene)

### S1, S2 (and extras): ms a step, median of 3 runs (p99 in brackets; worst in the last column)

| Scene | Bodies, loops | 1 thread | 10 threads | Worst (1 / 10 threads) | Newton its a step (max) | Unconverged steps |
|---|---|---|---|---|---|---|
| **S1** train, 2,000 N·m | 360, 0 (1 island) | **0.378** (0.557) | 0.367 (0.381) | 3.8 / 27.6 | 1.00 (10) | **0** / 2,400 |
| S1-slip (extra), 4,500 N·m | 360, 0 | 0.391 (0.505) | 0.377 (0.490) | 2.7 / 5.3 | 1.09 (10) | 0 / 2,400 |
| **S1-drop (extra)**, released 5 cm up | 360, 0 | **3.915** (4.71) | 3.802 (5.10) | 10.6 / 19.1 | 14.6 (16) | **428 / 480** |
| **S2** K = 30 | 91, 30 | **0.162** (0.195) | 0.161 (0.192) | 0.25 / 0.21 | 2.02 (3) | 0 / 1,200 |
| **S2** K = 30 + 9 arms, islands | 910, 300 (10 islands) | 1.716 (2.127) | **0.536** (0.688) | 2.6 / 37.1 | 2.02 (3) | 0 / 1,200 |
| S2 K = 30 + 9 arms, one KKT | 910, 300 (1 system) | 1.707 (2.494) | 1.139 (1.456) | 6.8 / 25.0 | 2.02 (3) | 0 / 1,200 |

The 10-thread worst cases (27.6 ms, 37.1 ms) are single scheduler stalls on a loaded machine: the p99 in the
same runs is 0.38 ms and 0.69 ms.

### S4 (extra): piles of touching 1 m steel cubes on the ground, 2 s, 1 thread

| Pile | ms a step (p99) | Newton its a step | Unconverged | Factor FLOPs | Max front | Drift | Penetration |
|---|---|---|---|---|---|---|---|
| 3×3×3 = 27 | 0.088 (0.090) | 0.03 | 0 / 480 | 0.38 M | 72 | 4e-20 m | 5e-23 m |
| 4×4×4 = 64 | 8.7 (10.7) | 16.0 | 480 / 480 | 2.6 M | 144 | 2.2e-5 m | 3.0e-6 m |
| 5×5×4 = 100 | 22.6 (34.5) | 16.0 | 480 / 480 | 6.5 M | 180 | 4.0e-5 m | 1.9e-5 m |
| 6×6×5 = 180 | 125 (375) | 16.0 | 480 / 480 | 34.8 M | 348 | **1.21 m** | 1.6e-3 m |

The factor grows as the separators widen in a 3D contact graph (George 1973): 35 MFLOPs for 180 boxes. Even a
converging contact solve would make piles expensive in this method; the architecture review already proposed
keeping a PGS solver for them. Hashes match on 1 and 10 threads here too.

### S1 and S2 accuracy (identical on 1 and 10 threads)

| Scene | Checks |
|---|---|
| S1 | speed at 10 s **0.503905 m/s**, against the exact rolling answer `a = (4·2000/0.45)/(M + ΣI/r²)` 0.503905 (0.0000 %). Penetration max **6.4e-14 m**, mean 1e-16 m (rigid contacts). Hitch gap 1.1e-13 m. Wheel load against weight at rest **0.00017 %** (tol 0.5 %), 0.00000 % at 10 s |
| S1-slip | Front driven wheels slide and rear driven wheels stick (load moves to the rear axle under the drawbar pull, as on a real loco). The train's speed equals the measured traction impulse over the rolling mass to 0.0000 %. On the cone, \|λt\|/(μλn) is at most **1 + 1.2e-6**. The 284 rolling wheels slip at most 3e-13 m/s |
| S1-drop | unconverged; speed at 2 s 0.056 m/s, penetration up to 2.1 mm. Not a trustworthy answer |
| S2 (both sizes) | loop closure **4.3e-14 m**. Tip error against the rigid kinematic target **0.227 m**, the same as Spike R's 0.227 m. It is physics: forward kinematics of the *measured* actuator lengths puts the tip within **6e-13 m** of the simulated tip, so all of the 0.227 m is the 1e7 N/m actuators' compliance (24 mm at most) plus the residual swing (kinetic energy at 5 s: 230 J per arm). Energy while holding: never rises (max rise 0 J in both holds); the dampers and the integrator dissipate 2.1 J (hold 1) and 197 J (hold 2) per arm, against 1.0e5 J moved by the +5 % stroke. 90 pivots dropped per arm = exactly 3 redundant rows per planar loop, as theory says |

### S3 (same settings; 1 and 10 threads give identical results)

| Test | Result | Error | ms a step |
|---|---|---|---|
| 1. Pendulum, 10° | PASS | period 2.010429 s against 2.009886 s: **0.027 %** (the 5 cm cube's own inertia and BDF2's phase error); swing energy after 10 s −0.029 % | 0.0008 |
| 2. Gear train 27:1, output locked | PASS | 270.000000000 N·m: **2e-14 %** | 0.0007 |
| 3. Whipping chain, 50 links, 3 s | PASS | energy rise **0** (BDF2 only dissipates: it loses **1.09 %** of the fall energy by 3 s); link gap 1.1e-11 m | 0.072 |
| 4. Mass ratio 10,000, hanging 5 s | PASS | gap 7e-13 m; energy rise 0 J; top joint force 98,198.1 N = hanging weight to 7 digits | 0.0010 |
| 5. Stack of 10 steel cubes, 10 s | PASS | drift **5.8e-12 m**; penetration 9e-13 m; ground load 100.0000 % of weight | 0.015 |

The dissipation is a real accuracy cost against Spike R: R's RK4 gains at most 0.001 % on the chain and loses
next to nothing, while BDF2 loses 1.09 % in 3 s. It's harmless for machines; it would damp a swinging rope or a
pendulum ride visibly over a minute.

### Determinism, threads, memory

- **Hashes: bit-identical on 1 and 10 threads in all 11 scenes of every run** (3 repeats × 2 thread counts for
  the primary configuration, plus the nested-dissection and TR-BDF2 configurations and S4). The hash covers every
  body's position, orientation, velocity, angular velocity and BDF2 history, every joint impulse, gear phase and
  drive target, every contact's normal and tangent impulses, and the previous effective step.
- 1 against 10 threads: single islands (S1, S2-1) gain nothing. Their arithmetic is serial below about 100k
  FLOPs of subtree factor work, because measured fork/join costs exceed the work. S2-10 gains 3.2× from islands.
- Peak RSS for a whole `--scene all` run: **56–58 MB**. For the S4 run (up to 180 boxes, with a 35 MFLOP factor): 395 MB.

## Settings (the same for every scene)

| Setting | Value |
|---|---|
| Step | 1/240 s, **1 substep**, BDF2 (backward Euler on the first step), velocity-level Newton on the index-3 DAE (Baraff 1996 KKT form) |
| Newton | at most 16 iterations; converged when joint gap < 1e-8 m, momentum residual < 1e-6 m/s, contact multiplier change < 1e-6 m/s and < 1e-5 relative, penetration < 1e-7 m. The factor is reused when the active set is unchanged and the error fell by more than 0.35× |
| Linear solve | multifrontal block LDLᵀ of the full KKT (6×6 body blocks, joint row blocks), constrained minimum-degree ordering, static pivot order with exact zero-pivot dropping for redundant rows |
| Joints | ball, hinge, slider (with implicit PD drive as a compliant row), gear (integrated phase), angular lock; local geometric stiffness (Tournier et al. 2015; Andrews et al. 2017) projected to SPD in the Newton matrix |
| Contacts | rigid, unilateral, isotropic Coulomb disk μ = 0.8. Augmented Lagrangian semismooth Newton (Alart & Curnier 1991), ρ = 2000·m, velocity-level gap `g0 + h·J·v` (Stewart & Trinkle 1996; Anitescu & Potra 1997). Wheels: two rim-edge points on a smooth cylinder; boxes: corners (ground), SAT and clipping (box–box) |
| Parallelism | islands in parallel (one rayon task each, serial inside); inside an island, elimination-tree subtrees above 100k FLOPs fork |

## Against `verify-claims.md`

- **"Real wheeled contacts with Coulomb friction as inequality constraints, not springs folded into diagonal
  blocks."** Done. Contacts are unilateral inequalities, and the friction is the exact Coulomb disk. The penalty ρ
  only shapes the Newton matrix: at convergence the multipliers carry the force, and penetration is 6e-14 m. S1
  and S1-slip are the full 360-body wheeled train with 576 frictional contacts, sticking and sliding. **And the
  claim's warning was right:** pricing the friction active set is where this method fails (S1-drop, S4).
- **"One honest ordering."** Every table uses one ordering. The primary is minimum degree: 630 fill on S1, 6,900
  on S2-1, elimination-tree depth 74 and 90. Nested dissection is an appendix: S1 fill 1,170 at depth 10. ND buys
  ≤ 10 % at 10 threads on S1 and costs 25–30 % on S2. Neither ordering is ever quoted for the other's numbers.
- **Wall-clock times.** Every number here is measured wall-clock time of the step alone, with no FLOP-to-ms
  conversion.

## What I changed from the inherited code, and why

The inherited crate (about 6,700 lines) already had the core: maximal-coordinate bodies, joints with analytic
geometric stiffness (finite-difference tested), a deterministic multifrontal LDLᵀ with two orderings, BDF2 and
TR-BDF2 steppers, augmented-Lagrangian contacts and SHA-256 state hashing. I reviewed it and kept all of that. I
changed the following.

1. **Ordering safety made checkable.** The minimum-degree picker fell back to an arbitrary node when no joint was
   safe to eliminate, which could hand the factor a zero pivot block silently. It now counts such picks; a test
   asserts zero on every scene. I also tried relaxing the safety rule to "any one incident body eliminated" and
   rejected it: once a second joint on the same body has been eliminated, the joint sees the body's inverse
   projected (two ball joints on a link leave rotation about the line through them free). Its pivot drops, and
   the whipping chain and S2 failed at once. The inherited "all bodies, or right after a leaf body" rule is
   correct; the reason is documented in `sparse.rs`.
2. **Full-state hash.** It now includes the BDF2 history (previous pose and velocities), the previous effective
   step, the gear phase history and the drive targets. The next step depends on all of them.
3. **Unconverged solves are counted and reported.** The inherited code silently accepted a solve that hit the
   iteration cap. Every table above reports unconverged steps and the largest Newton count.
4. **Parallel thresholds set by measurement.** The inherited thresholds (parallel loops from 256 items, forks from
   45k FLOPs) made S1 *slower* on 10 threads than on 1 (0.52 against 0.43 ms in a back-to-back test). They are now
   4,096 items and 100k FLOPs, and both are configurable.
5. **Island splitting** (`islands.rs`): standard per-island stepping, so S2-10's arms run on separate cores with
   unchanged arithmetic (3.2×). One-KKT numbers are kept for comparison.
6. **S2 geometry matched to Spike R** (pins 0.6 m off the joint, L0 = 1.2 m, period-8 side pattern, 1 m load
   cube, arms 4 m apart), so both spikes solve the same machine. The inherited geometry was different. Its tip
   target disagreed with its own result by 0.88 m, and I did not trust it. Both spikes now report 0.227 m of
   physical sag, and the new forward-kinematics check proves it is physics.
7. **Contact multiplier update.** Contacts inactive in the last factorization were never updated, so a contact
   that had opened kept its stale positive multiplier. After an impact, the convergence test could then never
   pass (a relative change of 100 % on 560 contacts). Such multipliers may now fall. They may not rise: a contact
   outside the linearization would jump by ρ·penetration/h, and one 150 kg wheel got 1.8e5 N·s when I allowed it.
8. **Velocity-level (linearized) contact gap**, the standard time-stepping form. It removes the rim-point
   nonlinearity from the Newton iteration. It made no measurable difference on the smooth scenes, and it did not
   fix the drop.
9. **Timing and metrics.** Only the step is timed, with p99 alongside. Added a forward-kinematics tip check and
   the end kinetic energy for S2; energy lost by the integrator and the top-joint force for S3; ground load for
   the stack.
10. **New scenes:** S1-slip (traction-limited wheels: cone and momentum checks), S1-drop (impact transient) and
    S4 (piles). The spec's scenes are all smooth, and warm-started Newton converges in one iteration on them;
    these extras show where the method stands outside that.
11. Scripts: `build.sh` (one job, niced, load-gated), `bench.sh` (repeats, hash comparison), `summarize.py`,
    `final.sh`, `waitload.sh`. Unit tests: 7, all pass, two of them new (ordering safety, island determinism on
    1 and 4 threads).

**Tried for the impact failure, and none converged S1-drop:** removing the slip clamp (steady rolling then
chatters: S1 goes unconverged in 2,369 of 2,400 steps, so the clamp stays); ρ from 20× to 2e7× the mass; no
geometric stiffness; a looser rotation cap (explodes to 34–65 m/s); compliant contacts at 60 and 120 Hz with
damping ratio 1 and 4 (the contact design's Family B ceiling); 40 iterations instead of 16. All stay available
as flags (`--no-slip-clamp`, `--al-scale`, `--no-gstiff`, `--max-rot`, `--contact-hz`, `--max-newton`,
`--nonlinear-contact`, `--legacy-contact`) for whoever continues.

**Inherited problem found and left alone:** the TR-BDF2 stepper passes S3 but loses *more* energy than BDF2:
pendulum −8.3 % swing energy in 10 s (BDF2: −0.03 %), chain 4.4 % (BDF2: 1.1 %), at twice the cost. A correct
TR-BDF2 should be less dissipative, so its stage coupling probably has an error. It is not used for any result
(appendix only).

## Appendix: the other ordering and the other integrator (1 run each, ms a step, 1 / 10 threads)

| Scene | Nested dissection + BDF2 | Minimum degree + TR-BDF2 |
|---|---|---|
| S1 | 0.364 / 0.330 | 0.764 / 0.781 |
| S1-drop | 3.98 / 3.22 (same 428 unconverged) | 8.38 / 8.86 |
| S2-1 | 0.219 / 0.183 | 0.304 / 0.328 |
| S2-10 islands | 2.106 / 0.715 | 3.212 / 1.063 |
| S3 | all pass, same errors | all pass (see above) |

Nested dissection's hashes differ from minimum degree's, as they should (a different summation order), and the
answers agree to the printed digits. Each configuration matches itself on 1 and 10 threads.

## Comparing with Spike R fairly

- Same machine, same spec, same S2 geometry, same load-gating, and both report means of the step alone.
- R's contacts are soft (60 Hz: penetration 9e-5 m, stack settles 7.3 mm); M's are rigid (6e-14 m, 6e-12 m).
  That flatters M's accuracy columns. M's speed is measured on scenes where its Newton converges in 1–2 iterations
  with warm starts.
- On an impact M's cost rises 10× and its answer goes unconverged. R did not run a drop scene. Its fixed 4 + 1
  sweeps bound its cost, but how accurate it stays through an impact is unmeasured. Running S1-drop on R would
  complete the comparison.
- R's RK4 conserves energy far better than M's BDF2.
- Neither method gets parallel speed-up inside one island.
- The reference core's scene I (~28 ms a step) has welds and networks that S1 lacks. Don't read 0.38 ms against
  28 ms as a 74× claim.

## What is missing against a full game core

- **A robust contact solver** (above): impacts, piles, and stick–slip chatter outside the steady state.
- **Dense piles** cost O(separator³) even with a converging solver (35 MFLOPs at 180 boxes). A second solver
  (PGS) would be needed for loose piles, as the architecture review proposes, with coupling between the two.
- **Ropes, welds as composite bodies, breakable joints, networks** (electrical, hydraulic): none.
- **Joint limits and motors** other than the slider's PD drive: none. (A limit would be a unilateral joint row,
  inheriting the contact solver's active-set problem.)
- **Collision:** ground plane, box, and a smooth cylinder as two rim points. Box–box SAT is O(n²) with no broad
  phase. No hulls, meshes, compound shapes, contact patches, CCD or restitution. Contact-graph changes rebuild
  the symbolic factorization (cheap at these sizes, but not incremental).
- **Tyres:** rigid cylinders; no tyre model, slip curves or rolling resistance.
- **Islands:** found once from joints; no dynamic merging or splitting when bodies touch; no sleeping.
- **Energy:** BDF2 is L-stable and dissipative (1.1 % in 3 s on the whipping chain); the less dissipative
  TR-BDF2 path is suspect.
- **Cross-platform determinism:** 1-against-N-thread hashes match. `sin`/`cos`/`exp` come from the platform
  libm, so cross-platform identity would need a `libm`-style implementation.

## Running it

```
./build.sh                       # release build (one job, niced, waits for load < 6)
./build.sh test -- --test-threads=1
KINETIC_SILENT=1 ./target/release/spike-maximal --scene all --threads 1    # or --threads 10
KINETIC_SILENT=1 ./target/release/spike-maximal --scene s4                 # piles (minutes)
./bench.sh LABEL REPS [flags]     # repeats on 1 and 10 threads, compares every hash; results/LABEL-*.txt
python3 summarize.py LABEL        # medians table
```

Scenes: `s1`, `s1slip`, `s1drop`, `s2-1`, `s2-10`, `s2-10g` (one KKT), `s3`, `s4`, `all`. The raw logs of
every run quoted here are in `results/` (`cmd-*` primary, `nd-*`, `trbdf2-*`, `s4-*`, `test.txt`).
`examples/drop_debug.rs` traces Newton iterations through the drop (`StepConfig::trace`).
