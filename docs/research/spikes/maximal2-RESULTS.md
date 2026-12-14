# Spike M2: Spike M's sparse LDLᵀ core with a convergent contact solve — results

Standalone crate, safe Rust (`#![forbid(unsafe_code)]`), `f64` throughout, one dependency (`rayon`, MIT or
Apache-2.0). Built against `../SPEC.md`. It keeps Spike M's maximal coordinates, multifrontal sparse `LDLᵀ`,
joints and BDF2, and replaces the contact solve. Measured on an Apple M4 (4 performance + 6 efficiency cores),
release build, one run at a time, each started only when the 1-minute load average was under 5 (1 thread) or
4 (10 threads). Other agents were using the machine (load 4–13 during this work), so **worst** step times
include scheduler noise.

## Verdict

**M2 meets the target that Spike M missed, on the scenes it was set: S1-drop and the 180-box pile converge on
every step, with penalty-free residual checks, at about one factorization a step. All of S1, S2 and S3 still
pass.** On articulated scenes it is the fastest and most accurate core measured so far. **It is not yet a
safe game core, because its cost on a real (unaligned, moving) pile is heavy-tailed: 8.6 ms a step on
average for 180 boxes, but 144 ms at p99 and about 1 s in the worst step.** Three contact defects inherited from
Spike M had to be fixed first; without them every pile that is not perfectly axis-aligned explodes.

| | S1 train | S1-drop | S1-slip | S2, 1 arm | S2, 10 arms (10 thr) | 180-box aligned pile | 180-box jittered pile |
|---|---|---|---|---|---|---|---|
| **M2** ms a step | **0.36** | **0.76** | 1.04 | 0.19 | **0.64** | **0.78** | 8.6 (p99 144, worst 963) |
| M2 unconverged | 0 / 2,400 | **0 / 480** | 0 / 2,400 | 0 | 0 | **0 / 480** | 0 / 480 |
| Spike M ms a step | 0.38 | 3.9 | 0.39 | 0.16 | 0.54 | 125 | not run |
| Spike M unconverged | 0 | **428 / 480** | 0 | 0 | 0 | **480 / 480** (collapses) | — |
| Spike R ms a step (as published) | 1.00 | 3.1 | 26.1 | 0.50 | 1.47 | 3.0 | 0.60 |
| Spike R with the wheel fix | 1.08 | 1.00 | 11.4 | 0.52 | 1.47 | 3.0 | 0.60 |
| Spike R accuracy note | exact | half speed (fixed: 0.008 %) | blows up (fixed: 12 % off, box friction) | loops 1.6e-10 m | | 1.2 cm creep, residual 0.12 m/s | not at rest at 2 s, 10 cm drift |

(Spike R's columns are its own fixed 4 + 1 Gauss-Seidel sweeps: it never converges to M2's 1e-6 m/s on a pile;
see `../reduced/RESULTS.md`, "Spike M's extra scenes".)

**What the numbers say about switching:** see "The three options" at the end.

## Results (one setting for every scene)

### S1, S2 and extras: ms a step (median of 2 runs on each thread count; p99 and worst over the runs)

| Scene | Bodies, loops | 1 thread (p99) | 10 threads (p99) | Worst 1 / 10 | Newton its a step | Factorizations a step (max) | Inner its a step | Unconverged |
|---|---|---|---|---|---|---|---|---|
| **S1** train, 2,000 N·m | 360, 0 | **0.360** (0.545) | 0.367 (0.591) | 1.7 / 1.7 | 1.00 | 1.00 (2) | 1.0 ADMM | **0** / 2,400 |
| S1-slip, 4,500 N·m | 360, 0 | 1.044 (2.00) | 1.006 (1.83) | 4.6 / 35.9 | 1.00 | 1.00 (2) | 9.0 ADMM | **0** / 2,400 |
| **S1-drop**, released 5 cm up | 360, 0 | **0.757** (1.60) | 0.656 (0.87) | 53.9 / 20.7 | 1.01 | **1.02 (4)** | 5.0 ADMM | **0** / 480 |
| S2 K = 30 | 91, 30 | 0.191 (0.353) | 0.166 (0.232) | 0.7 / 0.4 | 2.02 | 1.00 (1) | — | 0 / 1,200 |
| S2 K = 30 + 9 arms, islands | 910, 300 | 2.55 (11.0) | **0.642** (1.19) | 63 / 7.1 | 2.02 | 1.00 (1) | — | 0 / 1,200 |
| S2 K = 30 + 9 arms, one KKT | 910, 300 | 2.26 (4.63) | 1.27 (2.74) | 9.3 / 17.1 | 2.02 | 1.00 (1) | — | 0 / 1,200 |

S2 has no contacts, so it runs Spike M's unchanged code; its 1-thread numbers here are inflated by machine load
(the load average reached 13 during these runs). Spike M's quieter figures (0.16 ms, 1.72 ms) are the fair ones.
The worst-step outliers (35.9, 53.9, 63 ms) are single scheduler stalls: the p99s of the same runs are 1–11 ms.

### S4 (extra): piles of 1 m steel cubes on the ground, 2 s (1 run on each thread count; same answers and hashes)

| Pile | ms a step 1 / 10 thr (p99) | Worst | Inner Newton its a step (max) | PCG its a step | Unconverged | Drift | Penetration (true, start of step) | End KE |
|---|---|---|---|---|---|---|---|---|
| aligned 3×3×3 = 27 | 0.067 / 0.069 (0.11) | 0.27 | 0.38 (11) | 1.1 | 0 / 480 | 6e-9 m | 3e-9 m | 3e-10 J |
| aligned 4×4×4 = 64 | 0.219 / 0.227 (0.33) | 0.80 | 0.92 (14) | 3.7 | 0 / 480 | 8e-9 m | 3e-9 m | 7e-9 J |
| aligned 5×5×4 = 100 | 0.390 / 0.375 (0.70) | 1.3 | 0.92 (14) | 3.7 | 0 / 480 | 8e-9 m | 3e-9 m | 1e-8 J |
| **aligned 6×6×5 = 180** | **0.779 / 0.781** (1.52) | 2.9 | **1.08 (17)** | 5.4 | **0 / 480** | 9e-9 m | 3e-9 m | 4e-8 J |
| **jittered 4×4×4 = 64** | 2.19 / 2.25 (**37**) | **167** | 16.4 (502) | 367 | 0 / 480 | 1.8 cm lateral | 0.57 mm | 1e-9 J |
| **jittered 6×6×5 = 180** | 8.61 / 8.57 (**144**) | **963–1,031** | 16.5 (1,114) | 611 | 0 / 480 | 2.0 cm lateral | 7e-6 m | 6e-9 J |

- Spike M on the aligned piles: 8.7, 22.6 and 125 ms a step, **every step unconverged** from 64 boxes up, and the
  180-box pile collapsed (1.21 m drift). M2: every step converged, 0.78 ms at 180 boxes, 9e-9 m drift.
- **The aligned pile is an easy case** (every force vertical, no friction needed, the warm start is already the
  answer on most steps: 0.31 Newton iterations a step). So I added **S4-jitter**, also in Spike R: each cube
  turned about y by up to 0.04 rad and moved sideways by up to 1.5 cm, on a 1.08 m pitch with 1 cm gaps between
  layers (no overlap at the start), all sliding sideways at up to 0.15 m/s. The physical answer is a pile that
  stops within a few cm and rests. M2 gets that answer exactly (converged on every step, at rest to 1e-6 m/s,
  lateral drift 1.8–2.0 cm, the vertical drift is the 1 cm gaps closing), but **the cost is heavy-tailed**: the
  landing steps take up to 1,114 inner Newton iterations and about 1 s. The mean (8.6 ms) is acceptable; the
  tail is not, for a game.
- Joint-free islands never factor anything: their "factorization" is a block-Jacobi preconditioner build (one an
  inner Newton iteration) and their linear solves are PCG iterations. Both are counted and shown.

### S1 and S2 accuracy (identical on 1 and 10 threads)

| Scene | Checks |
|---|---|
| S1 | speed at 10 s **0.503905 m/s** against the exact rolling answer 0.503905 (0.0000 %). Penetration max 2.2e-13 m. Hitch gap 1.1e-13 m. Wheel load against weight 0.00000 % at rest and at 10 s |
| S1-slip | the train's speed 0.884013 m/s equals the measured traction impulse over the rolling mass to 0.0000 %. Friction cone `\|λt\|/(μλn)` at most **1.000000000**, sliding contacts on the cone to 2e-16. Rolling wheels slip at most 9e-13 m/s. Front driven wheels slide, rear ones stick (load moves back under the drawbar pull), as in Spike M |
| **S1-drop** | **converged on every step.** Speed at 2 s **0.100820 m/s**; the exact answer is 0.100781 m/s, because by linear momentum `(M + ΣI/r²) v(T) = 4τT/r` however long the wheels were in the air (they spin up in flight and hand that back through friction). The 0.04 % excess is BDF2's uneven weighting of the impulse history through the transient, not the contact solve. Penetration max 2.8e-11 m, hitch gap 1e-10 m, at rest vertically (\|vy\| 5e-13 m/s), ground load = weight to 0.00000 %. (Spike M: unconverged, 0.0557 m/s, 2.1 mm penetration) |
| S2 (both sizes) | as Spike M: loop closure 4.3e-14 m; tip within 6.4e-13 m of the forward kinematics of the measured actuator lengths (0.227 m from the rigid target, all actuator compliance and swing); energy never rises while holding |

### S3 (same settings; 1 and 10 threads identical)

| Test | Result | Error | ms a step |
|---|---|---|---|
| 1. Pendulum, 10° | PASS | period error **0.027 %**; swing energy after 10 s −0.029 % | 0.0008 |
| 2. Gear train 27:1 | PASS | 270.000000000 N·m (2e-14 %) | 0.0008 |
| 3. Whipping chain, 50 links, 3 s | PASS | energy rise 0; BDF2 loses 1.09 % of the fall energy by 3 s; gap 1.1e-11 m | 0.072 |
| 4. Mass ratio 10,000, 5 s | PASS | gap 7e-13 m; energy rise 0; top joint force = hanging weight to 7 digits | 0.0010 |
| 5. Stack of 10 cubes, 10 s | PASS | drift **1.8e-8 m**; penetration 2.8e-9 m; ground load 100.001 % | 0.020 |

The stack's drift is 1.8e-8 m against Spike M's 6e-12 m: the joint-free path stops at its tolerance (1e-6 m/s
on velocities) where M's direct solve went to rounding. Both are far inside the spec's 1 cm.

### Determinism, threads, memory

- **Hashes bit-identical on 1 and 10 threads in every scene and every run**: 4 runs × 11 scenes (S1, S1-slip,
  S1-drop, S2 three ways, S3 five tests), 2 runs × 4 aligned piles, 2 runs × 2 jittered piles. The hash covers
  Spike M's full state plus the contact multipliers.
- Parallelism is still islands only. S1 is one island: 10 threads give nothing. S2-10's ten arms: 4× on 10
  threads. The piles are one island each.
- Peak RSS: 55–60 MB for a full `--scene all` run, 5–6 MB for the pile runs.
- Unit tests: 9, all pass (`results/test-m2.txt`).

## Review of the inherited M2 code (written by an earlier agent that ran out of quota)

**Kept.** Its design is sound and its checks are honest:
- Contacts leave the KKT matrix. On articulated islands the `LDLᵀ` is factored once a Newton iteration with each
  ground contact's penalty folded into its body's own 6×6 block (no fill), and an over-relaxed ADMM with the
  exact Coulomb-disk projection runs on that fixed factor (Boyd et al. 2011; Stellato et al. 2020 for the
  over-relaxation and residual balancing; Deng & Yin 2016 for the proximal split of body–body contacts). That is
  how S1-drop converges at 1.02 factorizations a step, against Spike M's 14.4.
- **Convergence is judged outside the inner solvers** by penalty-free natural-map residuals in m/s: normal
  `|u_n − max(0, u_n − w_n λ_n)|`, Coulomb `w_t ‖λ_t − proj_{μλn}(λ_t − u_t / w_t)‖` (Alart & Curnier 1991), the
  body momentum residual with every contact impulse, the cone and the end penetration. I checked these; a step
  that passes them is solved, whatever the inner solver believed. Unconverged steps are counted, never hidden.
- A backward-Euler restart on impact steps (Moreau–Jean style): BDF2's base `(4v_n − v_{n−1})/3` across an
  inelastic impact puts back a third of the impact velocity as a rebound.

**Fixed: three contact defects inherited from Spike M**, found by a jittered pile (which no scene of Spike M had).
Before them, every non-aligned pile exploded, on "converged" steps:
1. **Box–box manifolds dropped points.** After clipping, the code kept the first 4 vertices in clipping order.
   Two cubes with a small relative yaw clip to an octagon, so part of the overlap had no contact point, and the
   same vertices were dropped every step: those corners sank freely (22 cm in the jittered pile) while every
   reported contact converged. All clipped vertices (at most 8) are now kept. (`contact.rs`)
2. **Contacts were found a step late.** The speculative margin was a fixed 1.5 cm, which a cube closing at
   3.6 m/s crosses in one step, so contacts first appeared already penetrating. It is now
   `1.5 cm + h (|v| + |ω| r)` per body (speculative contacts; Catto, GDC 2013; Mirtich 1996's motion bound).
3. **Penetration was removed at any speed.** A rigid velocity-level contact clears a start-of-step penetration
   within the step and keeps the push as kinetic energy (`λn · (−g0/h)` of work): 1.6 cm at 240 Hz is 3.8 m/s.
   This was the energy pump of the explosion. Push-out is now capped at 0.2 m/s (`max_push_velocity`, the bounded
   stabilisation of Box2D v3 and ODE's error-reduction parameter); it only acts when a step starts penetrating,
   which no spec scene does. The true start-of-step penetration is reported in every run (`base_pen`).

**Also changed:**
- The inherited adversarial example's test B started with cubes overlapping by up to 3 cm (1.04 m pitch with
  ±1.5 cm jitter and yaw). That is a broken test, not a solver result; S4-jitter uses a 1.08 m pitch.
  `examples/m2_diag.rs` now passes all three of its cases (B: 2.5 ms a step, 0 unconverged, at rest).
- One unit test required a block to stop to 1e-7 m/s, ten times tighter than the solver's own 1e-6 m/s
  convergence test, so it passed or failed on rounding; it now uses `cfg.vel_tol`.
- The documentation contradicted itself (lib.rs and the enum described a block-PGS + NNCG loose solver that does
  not exist; the file header said "the same unified ADMM for both"). Corrected. `pgs_max_iters` and `pgs_nncg`
  are dead settings, marked as such.
- Reporting: linear solves a step and the true start-of-step penetration in every timing line; `examples/m2_probe.rs`
  traces a pile step by step; `SCENE=… ./bench.sh` runs any scene through the hash-checked matrix.

**Tried and rejected for the pile tail** (flags kept): starting the joint-free penalty stiffer (`--loose-gamma
200`: better at 64 boxes, minutes a run at 180, because PCG's conditioning collapses), and solving joint-free
islands with the articulated path's ADMM (`--loose-admm`: never a spike, but 150–200 iterations on every step,
23 ms a step on the aligned 180 pile). A converge-to-1e-6 method on a dense moving pile is either heavy-tailed
(Newton–PCG) or uniformly slow (ADMM) here.

## Limits against a full game core

- **Moving piles: heavy-tailed cost** (above). A bounded-cost Gauss–Seidel pass for joint-free islands, accepting
  and reporting a residual like Spike R does, is the obvious next step; it was not built here.
- **Mixed islands** (a vehicle resting in a pile of loose bodies) go through the articulated ADMM with body–body
  proximal splitting, which took 150–200 iterations a step on piles. Not measured with a vehicle; expect it slow.
- **Narrow phase:** no edge–edge box contacts. The same jittered pile started *touching* (cubes up to 5 cm inside
  each other at the start) still fails: 36 unconverged steps, 313 ms a step, energy gained. A game must not spawn
  bodies inside each other, but real collision geometry would need edge–edge features, hulls and meshes.
- **BDF2 dissipates** (1.1 % of the whipping chain's energy in 3 s) and biases impulse through transients (S1-drop
  +0.04 %).
- One island, one core; no sleeping, ropes, welds, networks, tyres, restitution or CCD beyond speculative margins.
- The inner solvers are about 2,100 lines with many safeguards (Anderson acceleration, residual balancing,
  penalty escalation, refactor limits). It works, but it is not small, and no part of it has a convergence
  guarantee for Coulomb friction: the outer residual check is what makes it safe.

## Running it

```
./build.sh                                   # release build (one job, niced, waits for load < 6)
./build.sh test -- --test-threads=1          # 9 unit tests
KINETIC_SILENT=1 ./target/release/spike-maximal2 --scene all --threads 1      # S1, S1-slip, S1-drop, S2 x3, S3
KINETIC_SILENT=1 ./target/release/spike-maximal2 --scene s4 --threads 1       # aligned piles
KINETIC_SILENT=1 ./target/release/spike-maximal2 --scene s4jitter --threads 1 # jittered piles
./bench.sh LABEL REPS ; SCENE=s4jitter ./bench.sh LABEL REPS ; python3 summarize.py LABEL
```

Flags: `--contact-solver legacy` (Spike M's solve), `--max-push`, `--loose-gamma`, `--loose-admm`, `--trace`, and
Spike M's. Raw logs: `results/m2-*`, `results/m2s4-*`, `results/m2jit-*`, `results/test-m2.txt`.

## Settings

| Setting | Value |
|---|---|
| Step | 1/240 s, 1 substep, BDF2 (backward Euler on the first step and on any step a contact is predicted to close faster than `max(1.5 g h, 0.05 m/s)`, then BDF2 history restarts) |
| Outer Newton | at most 16 iterations; a step is converged only when joint gap < 1e-8 m, hard-row residual · h < 1e-8 m, momentum residual < 1e-6 m/s, normal and Coulomb natural-map residuals < 1e-6 m/s, cone excess < 1e-5 and end penetration < 1e-7 m |
| Joints | Spike M's, unchanged: multifrontal `LDLᵀ`, constrained minimum-degree ordering, local geometric stiffness |
| Contacts, articulated islands | out of the KKT: per-contact Delassus-scaled penalties folded into each body's diagonal block (no fill), one factorization a Newton iteration, over-relaxed ADMM (α = 1.6) with exact Coulomb-disk projection, residual-balancing penalty updates (≤ 2 refactorizations), Anderson acceleration when no contact joins two bodies, proximal split for body–body contacts |
| Contacts, joint-free islands | primal augmented Lagrangian (γ from 40, doubling to 1,600 on stalls), semismooth Newton subproblems with a backtracking line search, matrix-free block-Jacobi PCG (≤ 160 iterations) |
| Contact geometry | rigid, velocity-level (`g0/h + J v ≥ 0`), isotropic Coulomb disk μ = 0.8; speculative margin 1.5 cm + `h (|v| + |ω| r)`; penetration removed at ≤ 0.2 m/s |
| Parallelism | islands in parallel (rayon), subtree forks above 100k FLOPs |
</content>
</invoke>

## The three options

**Recommendation: keep R (option 1), with its two cheap fixes, and do not switch to M2 now.** Revisit the switch
only if M2 gets a bounded-cost pile path and a measured mixed scene (below). Option 3 as worded does not work in
reduced coordinates; its workable form is a later, separate decision.

**1. Keep R.**
- *For:* cost is fixed by its 4 + 1 sweeps, so it is bounded and small everywhere: 0.6 ms for 180 tumbling
  cubes, 1.0 ms for the train dropped from 5 cm. RK4 keeps energy far better than BDF2 (chain +0.001 % against
  −1.09 %). It is the family the game already uses, so it needs no rewrite.
- *Against, measured here:*
  - A real bug made every spinning wheel lose its contact (S1-drop at half speed, S1-slip blown up). It is fixed
    by `--cylinder-support`, which should become the default.
  - Friction is a box, not a disk (up to 41 % too strong diagonally). The fix is small.
  - Wheelspin costs ~10 ms a step (the RK4 turn limit).
  - Piles never converge: residual 0.1–0.7 m/s, and unaligned piles still move after 2 s with 5× the physical
    drift.
- *Verdict:* the bugs are cheap; pile accuracy and wheelspin cost are R's real open items.

**2. Switch to M2.**
- *For:* on everything articulated it is better on both axes. Against R with its fix:
  - the train runs 3× faster (0.36 against 1.08 ms);
  - S1-drop runs 1.3× faster (0.76 against 1.00 ms), converged on every step;
  - S1-slip runs 11× faster (1.04 against 11.4 ms), with exact Coulomb friction, where R is 12 % off its own
    traction balance;
  - contacts are rigid (1e-11 m against 1e-3 m), and loops close sparsely to 4e-14 m.
  
  And it converges piles to the physical answer.
- *Against:*
  - A moving 180-cube pile costs 8.6 ms on average, 144 ms at p99 and about 1 s in the worst step: unusable in
    a frame budget. Neither cure I tried removes that.
  - Mixed vehicle-in-pile scenes are untested and likely slow (the articulated ADMM took 150–200 iterations a
    step on piles).
  - Its narrow phase needed three fixes and still lacks edge–edge contacts.
  - BDF2 is dissipative.
  - There is no parallelism inside an island, the same as R.
  - It is about 2,100 lines of safeguarded iterative solvers with no convergence guarantee, made safe only by
    the outer residual check.
  - Switching means rewriting the core.
- *Verdict:* the target set for M2 is met, and the decision still doesn't flip, because the pile tail is
  exactly the robustness problem that sank Spike M, moved from "unconverged" to "unbounded cost".
- *What would flip it:* a bounded-cost Gauss–Seidel path for joint-free islands, plus a measured vehicle in a
  pile under ~2 ms. With those, M2 would be the better core for a machine-heavy game.

**3. Hybrid: R's tree and contacts, with a sparse `LDLᵀ` only for loop rows.**
- *The obstacle:* the sparsity that lets M close 300 loops to 4e-14 m comes from the maximal-coordinate KKT
  `[M Jᵀ; J 0]`, which is sparse. In reduced coordinates a loop row's Delassus block is `J_L H⁻¹ J_Lᵀ`, and
  `H⁻¹` couples every link of a tree, so the loop rows of one tree form a **dense** block whatever the
  factorization. A serial chain's `H` is itself dense. A sparse `LDLᵀ` of R's loop rows would buy nothing.
- *The workable form* is the reverse: cut a loop-dense sub-machine out of R's tree and solve it in maximal form
  with M2's articulated path (`LDLᵀ` + ADMM), coupled to R through its Delassus response. That is two cores and
  an interface, a large project.
- *Is it needed?* Not yet. R's dense blocks cost about 1 MFLOP a substep at 30 loops in a tree, and S2's
  30-loop arm runs in 0.5 ms. The ready-built crane and excavator have a handful of cylinders each. Dense
  O(L³) only hurts past roughly 50–100 loops in one tree (a lattice boom or truss).
- *Verdict:* record it as the plan for that case. Don't build it now.
