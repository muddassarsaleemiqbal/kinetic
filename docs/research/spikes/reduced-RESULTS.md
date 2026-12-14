# Spike R: reduced coordinates with Ω per-link row batching — results

Standalone crate, safe Rust (`#![forbid(unsafe_code)]`), `f64` throughout, one dependency (`rayon`, MIT or
Apache-2.0). Built against `../SPEC.md`. All numbers below were measured on an Apple M4 (4 performance + 6
efficiency cores, 16 GB), release build, `rustc 1.99.1`, one run at a time, each started only when the 1-minute
load average was under 6 (1 thread) or under 4 (10 threads). Other agents were using the machine, so the
**worst** step times include scheduler noise; the means are stable to about ±5 % between repeats.

## Verdict

**The reduced-coordinate core with Ω batching is fast and accurate on these scenes, at one setting for all of
them.**
- **Speed.** S1's 360-body train runs at 1.0 ms a step, 17.6 times faster than the same solver row by row (17.7 ms,
  the stand-in for today's core). S2's 91-body loop machine runs at 0.5 ms. The 910-body, 300-loop machine runs at
  5.5 ms on 1 thread and 1.5 ms on 10.
- **Accuracy.** All of S3 passes at 1 substep and 4 + 1 sweeps, the settings S1 and S2 use. S1's speed matches
  the exact rolling answer. Tree joints are closed by construction (1e-14 m), and loops are closed by exact blocks
  (1.6e-10 m). Hashes are bit-identical between 1 and 10 threads.
- **Most of the gain is where the research predicted.** Ω masses, batched sweeps and the batched warm start give
  about 13× on S1, and the centroid root another 1.3×. Each S1 sweep now costs ~0.1 ms, mostly arithmetic,
  not walks.

**Two weaknesses were real, and the inherited code had hidden both with heuristics.** Both now have principled
fixes, and they are the method's weak points to watch:
1. Gauss-Seidel contact on a tall stack does not converge in 4 + 1 sweeps. The stack slid 3 cm. Exact per-face
   normal blocks fix it (0 lateral drift), but the block must be skipped for nearly redundant rows, such as a
   wheel's two edges.
2. Explicit RK4 free motion goes unstable on a light link carrying a heavy load, an excited geometric-stiffness
   mode at ~2,700 rad/s. It is stable now because the microstep is bounded by that frequency, which costs ~6
   microsteps a step on such chains and nothing elsewhere.

**Structural limits that no fix here removes:**
- One island runs on one core, so S1 cannot use the other nine.
- Loops in one tree are solved as one dense block, O(L³). That is fine at 30 loops a tree, but it would hurt at
  hundreds.
- Plenty of a game core is absent (listed at the end).

Spike M should beat about 1 ms a step on S1 at equal accuracy, or scale within a single island, before a switch
is justified on these numbers.

## Results

### S1 and S2: time a step (mean, worst in brackets), 240 Hz

| Scene | Bodies, loops | Ω, 1 thread | Ω, 10 threads | Plain, 1 thread | Plain, 10 threads | Ω gain (1 thread) |
|---|---|---|---|---|---|---|
| S1 train | 360, 0 (one island) | **1.00 ms** (1.38) | 1.04 ms (1.32) | 17.67 ms (55.0) | 16.34 ms (61.9) | **17.6×** |
| S2 K = 30 | 91, 30 (one island) | **0.50 ms** (0.57) | 0.51 ms (0.86) | 1.41 ms (23.5) | 0.84 ms (1.61) | 2.8× (1.7× against plain's quieter run) |
| S2 K = 30 + 9 branches | 910, 300 (ten islands) | 5.48 ms (20.9) | **1.47 ms** (2.70) | 8.73 ms (23.6) | 2.00 ms (12.3) | 1.6× |

- A repeat of S1 Ω on 1 thread gave 1.07 ms (2.15); a repeat of S2-10 Ω on 10 threads gave 1.44 ms (4.67).
- **Ω without the centroid root**, S1, 1 thread: 1.33 ms (5.10). So of the 17.6×, re-rooting the train at its
  middle is about 1.3× and the batching (Ω masses, per-subtree sweeps, batched warm start) about 13×.
- S1 and S2-1 are single islands and run serially, so 10 threads do not speed them up (the differences are
  noise; plain S2-1's 1-thread mean was hit by a busy machine, its 10-thread run is the cleaner number).
  S2-10's ten arms hang from a fixed base, so they are ten islands: 3.7× on 10 threads (4 performance + 6
  efficiency cores).

### Where an S1 step goes (Ω, 1 thread, ms)

| Contact detection | Free motion (RK4 ABA) + Ω | Rows, masses, blocks | Warm start | 4 biased sweeps | Positions | 1 relaxing sweep | Momenta, store |
|---|---|---|---|---|---|---|---|
| 0.08 | 0.28 | 0.07 | 0.01 | 0.38 | 0.01 | 0.10 | 0.07 |

In plain mode the same step is 3.5 ms of row masses, 10.9 ms of biased sweeps and 2.7 ms of relaxing sweep: the
walk to the root a row that Ω removes. For S2-10 (Ω, 1 thread) the exact loop blocks dominate: 2.5 ms building them
(one ABA response a loop row) and 1.8 ms solving them.

### S1 and S2 accuracy (identical in every mode and thread count to the printed digits)

| Scene | Checks |
|---|---|
| S1 | speed at 10 s **0.5039 m/s** (exact rolling answer 0.5039); penetration max 9.0e-5 m, mean 4.2e-5 m; hitch gap 5.7e-14 m; wheel load against weight at rest **0.0000 %** (0.0048 % at 10 s, accelerating) |
| S2 (both sizes) | loop closure max **1.6e-10 m**; tip error against the rigid kinematic target 0.227 m (actuator length error 0.024 m at the end, tip still moving at 0.11 m/s); largest energy rise while holding 4.6e-3 J (hold 1) and 0 J (hold 2) per arm, against net dissipation of 2.2 J and 222 J and an energy scale `M g L` = 1.1e8 J per arm |

### S3 (Ω, 1 thread; plain and 10 threads give the same pass/fail and errors)

| Test | Result | Error | ms a step |
|---|---|---|---|
| 1. Pendulum, 10° | PASS | period 2.010311 s against 2.009886 s: **0.021 %** (all of it the 5 cm cube's own inertia, which the formula ignores) | 0.002 |
| 2. Gear train 27:1, output locked | PASS | 270.0000 N·m: **0.000000 %** | 0.011 |
| 3. Whipping chain, 50 links, 3 s | PASS | energy rise **0.0010 %**; link gap 8.9e-16 m | 0.111 |
| 4. Mass ratio 10,000, hanging 5 s | PASS | gap 0 m; energy rise 0 J | 0.063 |
| 4b. (extra) same chain released 30°, 5 s | PASS | energy rise 0 %; energy at 5 s / start = 1.000000; gap 4.6e-16 m | 0.062 |
| 5. Stack of 10 steel cubes, 10 s | PASS | largest displacement **7.3 mm**: 7.3 mm vertical (the ten soft contacts settling in series), **0.0000 m** lateral | 0.036 |

### Determinism and memory

- **Hashes: every scene matches bit for bit between 1 and 10 threads, in both Ω and plain mode** (S1, S2-1,
  S2-10, S3.1–S3.5 and S3.4b; logs in `bench/`).
- Peak RSS for a whole `--scene all` run: **18.7 MB** (Ω, 1 thread), 18.9 MB (Ω, 10 threads), 18.0–19.1 MB (plain).


## Settings (the same for S1, S2 and S3)

| Setting | Value |
|---|---|
| Step | 1/240 s, **1 substep** |
| Contact sweeps | **4 biased + 1 relaxing** (Catto's soft step), symmetric order (forward, reverse, …) |
| Soft contact | 60 Hz (a quarter of the substep rate), damping ratio 4, push-out at most 3 m/s |
| Friction | Coulomb, μ = 0.8, two tangent rows a point, each clamped to μλₙ |
| Joint, loop, limit and coupling rows | exact dense `L D Lᵀ` block per tree (active set when limits are in it), solved after every contact sweep, then post-stabilised (Cline & Pai 2003) |
| Contact faces | exact normal block per contact pair of 2–4 points (see below) |
| Free motion | Featherstone ABA, RK4 on the Lie group (Munthe-Kaas), microsteps limited to 0.05 rad of joint turn and to `dt·ω ≤ 2` on the geometric-stiffness frequency; PD drives implicit (`h k_d + h² k_p` on the joint's `D`) |
| Ω mode | Ω from one O(n) outward pass a substep; O(1) row masses; rows batched per link and per subtree handle (a wagon and its wheels); one read and one push a cluster; batched warm start; joint blocks read once and pushed once; centroid re-rooting of free trees |
| Plain mode | the same solver row by row: a walk to the root for each row's mass, each read and each push; no re-rooting |

## What each scene checks

**S1, the train** (72 wagons + 288 wheels, one island, 2,400 steps). Speed at 10 s against the exact rolling
answer `a = (4·2000/0.45) / (M + Σ I/r²)`: **0.5039 m/s, equal to the analytic 0.5039 m/s to four figures**.
Penetration 9.0e-5 m worst, 4.2e-5 m mean (the soft contact's spring). Hitch gap 5.7e-14 m: the hitches are tree
joints, closed by construction in reduced coordinates. Wheel load against weight at rest (a separate 1 s run with
no drive): **0.0000 %** (0.0048 % at 10 s while accelerating).

**S2, the loop machine.** The arm hangs from the fixed base (Spike M also hangs it; a 90 m horizontal steel arm
cannot be held by 1e7 N/m actuators). Each actuator is a cylinder pinned to the section above, a rod pinned to the
section below, a slider between them, the loop closed at the rod's pin; its pins sit 0.6 m to one side of the joint
(1.2 m actuator), alternating sides in an 8-section pattern. Loop closure error **1.6e-10 m**. Tip error against
the rigid kinematic target (every actuator exactly +5 %) is **0.227 m**, almost all of it the PD drives' static
compliance under the bent arm's weight (largest actuator length error at the end 0.024 m on a 1.26 m actuator) and
the arm still swinging after 1 s of hold (tip speed 0.11 m/s); it is physics, not solver error. Energy
(kinetic + gravity + PD springs, in joules): the drives dissipate 2.2 J in hold 1 and 222 J in hold 2; the largest
**rise** above the hold's starting energy is 4.6e-3 J in hold 1 and 0 J in hold 2, against an energy scale
`M g L` of 1.1e8 J (a relative 4e-11).

**S3.** All five pass at the settings above, plus one extra test of mine (S3.4b), described below with the
changes.

## Determinism

The state hash (`World::state_hash`) covers every body's position, orientation, linear and angular velocity, every
joint's reduced coordinates and rates, every loop, limit and coupling impulse, and every contact point's normal
and tangent impulses. Each island is solved serially; islands run in parallel with rayon and are written back in a
fixed order. No `HashMap`, no FMA (Rust does not contract), `det::{min, max, clamp}` and the crate's own
range-reduced `sin`, `cos`, `atan2` in simulation code. The 1- and 10-thread hashes match in every scene (above).

Plain and Ω modes are the same algorithm with different summation order, so their hashes differ while their
answers agree to rounding (unit tests: the train without re-rooting to 1e-10 m and m/s over 20 steps; the loop
machine to 1e-9 m over 240 steps).

## What I changed from the inherited code, and why

The inherited crate (about 7,400 lines) already had the Featherstone core, the Ω recursion, the per-link and
per-subtree cluster sweep, the single-link push, the batched warm start, centroid re-rooting, the contact
narrow phase, deterministic maths and full-state hashing. I reviewed it against the spec and the research
reports and kept all of that: the Ω recursion is checked against the ABA response on random 3-D trees to 1e-11,
the sibling cross term and single-link push to 1e-12, and the batched sweep against the row-by-row sweep. I
changed six things.

1. **Removed selective mass scaling.** The inherited step added a fictitious "geometric-stiffness armature" to
   hinge and ball joints (`h²·(weight × lever) − own inertia`, plus a ratcheting "loop design" term from actuator
   forces): on the 1 kg links of the 10,000:1 chain it was about 0.33 kg·m², 33 times the link's own inertia about
   its joint. The spec asks for real inertias, so it went. S1, S2 and the five S3 tests give the same results
   without it. It was, however, hiding item 2.
2. **Bounded the RK4 microstep by the geometric-stiffness frequency.** Without mass scaling, the 10,000:1 chain
   released 1° off vertical exploded (energy 1e136 J within 0.5 s). A 1 kg link carrying 98 kN has a
   string-of-beads mode near 2,700 rad/s, `h·ω ≈ 11` at 240 Hz, far past explicit RK4's limit of 2√2, and the
   microstep control only looked at joint speeds, which are zero until the mode is excited. The free motion now
   computes `ω² ≤ 4 Σ|F| r / J` from the forces the ABA already transmits (children's `I^A a + p^A`, own weight,
   held forces) and the link's own inertia about its joint, and keeps `dt·ω ≤ 2`, where RK4 is stable and slightly
   dissipative. Real inertias, no energy gain: the chain released at 30° keeps its swing energy to 6 figures over
   5 s (S3.4b), and at 89° loses 0.0002 %. It costs nothing in S1 and S2 (hashes unchanged); S3.4 takes ~6
   microsteps a step.
3. **Exact normal blocks per contact face** (`src/solver/group.rs`). The inherited S3.5 failed: the stack slid
   and yawed 3 cm in 10 s. Every step's single relaxing sweep and the four coupled corners of each box face left a
   Gauss-Seidel residual that random-walked. I measured the alternatives first: more iterations (8+2, 16+2) and
   substeps (2, 4) gave erratic 5–55 mm; alternating the sweep order step by step halved it; static-friction
   anchors made the stack oscillate (worse the stiffer the anchor). Iterating each face's normals to convergence
   brought lateral drift to 1–2 mm, so I built that properly: each contact pair's 2–4 normals form a block
   `W = J M⁻¹ Jᵀ`, built once a substep (from Ω in Ω mode, from the ABA response in plain mode, from the inverse
   inertia for free bodies), and its small LCP is solved exactly by enumerating active sets (Box2D v2's two-point
   block solver, generalised; projected Gauss-Seidel as fallback), with the soft-step terms written into the block
   so one row reduces exactly to the ordinary update. Two guards, both found by measurement: a block is solved
   exactly only when all its rows touch (a speculative row still apart is ill-posed), and not at all when two of
   its rows are nearly the same constraint (correlation ≥ 0.9 in the `M⁻¹` metric). A wheel's two tread-edge
   points correlate at 0.99; solving them exactly made the wheels chatter between edges and the train lose 11 %
   of its energy, so they stay row by row and S1 is bit-identical to before. The stack now has **0.0000 m**
   lateral drift; its 7.3 mm is the vertical settle of ten soft contacts in series.
4. **Batched joint blocks in Ω mode.** The exact loop block of a 30-section arm has 150 rows; each row read its
   velocity with a walk to the root and pushed its impulse with another, at depth up to 90. In Ω mode the block's
   trees are now flushed once, every row is read directly, and all its impulse changes go up in one multi-source
   push. Same answer by linearity. S2-1: 0.74 → 0.49 ms a step.
5. **The joint block's `L D Lᵀ` is factored once a substep** and reused by its four sweeps and its projection
   (bit-identical: same matrix, same factor).
6. **Honest S2 metrics and a profile.** The inherited energy drift was divided by the machine's potential energy
   above y = 0 (1e8 J) and left out the actuator springs, which made any drift print as 0.00000 %. Energies are now
   in joules and include the PD springs, with the actuator length error and the tip's speed beside the tip error.
   Every step is profiled by phase (wall-clock time is used only for reporting). Plus three unit tests (plain
   against Ω on the loop machine; the stack in both modes; the block LCP against converged projected
   Gauss-Seidel on 500 random blocks) and S3.4b.

## Comparing with Spike M fairly

- S1 is one island, so 10 threads cannot help Spike R there: a tree's Gauss-Seidel is serial (splitting it
  bit-identically was rejected in round 6). S2-10's ten arms share a **fixed** base, so they are ten independent
  islands in any method, and both spikes may run them in parallel.
- S2 geometry is a free choice in the spec; the two spikes' actuator pins and load cube differ (Spike R: pins 0.6 m
  off the joint, 1 m cube; Spike M: 0.70/0.35 m levers, steel-density cube). Tip errors are dominated by the PD
  compliance under each geometry's own bending moments, so compare them loosely.
- Reduced coordinates close tree joints exactly (hitch gap 1e-14 m, chain gaps 1e-16 m); only loop rows can drift,
  and they are solved exactly here (1.6e-10 m).
- The reference core's scene I is ~28 ms a step with welds and networks; S1 has neither, so S1's 1.0 ms is not a
  like-for-like 28× claim. Plain mode (17 ms a step on S1) is the closer stand-in for the current core's solver.

## What is missing against a full game core

- **Ropes, welds as composite bodies, breakable joints, networks** (electrical, hydraulic fluid): none. Fixed
  joints exist as 0-DOF tree joints but are simulated as a mechanism (scene G's problem).
- **Collision:** only plane–box, plane–cylinder (two-point line contact) and box–box (SAT and clipping). No
  convex hulls, meshes, compound shapes, contact patches or self-collision inside a tree; broad phase is O(n²)
  over boxes; no continuous collision; no restitution.
- **Tyres:** wheels are rigid cylinders; no tyre model, slip curves or rolling resistance.
- **Sleeping**, per-island substep counts, a gyroscopic integrator for fast spin, LOD: none.
- **Loops scale with dense blocks:** every loop row of a tree goes into one dense `L D Lᵀ`, O(L³) a substep in the
  loops of one tree. It is cheap at 30 loops a tree (S2) and would not be at a few hundred loops in one tree.
- **One island is one core:** S1 gets no parallel speed-up. Ranks 3 and 4 of the island report (per-island
  substeps, cutting long trees) are not attempted.
- Rows with two sides on one tree in different clusters (self-contact) take the general row path; none occur
  in these scenes.
- Contact rows on trees are batched only for single-link rows (plus a free body or a static side).

## Running it

```
CARGO_BUILD_JOBS=1 nice -n 10 cargo build --release
./target/release/spike-reduced --scene all --mode omega --threads 1      # or plain; --threads 10
./target/release/spike-reduced --scene s1 --no-reroot                    # Ω without the centroid root
./bench.sh                                                               # the matrix above; logs in bench/
CARGO_BUILD_JOBS=1 nice -n 10 cargo test --release                        # 9 unit tests
```

Other flags: `--substeps`, `--biased`, `--relax`, `--hertz`, `--damping`. `waitload.sh` waits for a quiet machine
before each run.

## Spike M's extra scenes (added for the Spike M2 comparison)

Same definitions as `../maximal/` (and `../maximal2/`): **S1-slip** (4,500 N·m on wagon 0's wheels, 10 s),
**S1-drop** (the driven train released 5 cm up, 2 s), **S4** (aligned piles of touching 1 m steel cubes, 27–180
boxes, 2 s), plus **S4-jitter**, written for this comparison and identical in M2: each cube turned about y by up
to 0.04 rad and moved sideways by up to 1.5 cm, on a 1.08 m pitch with 1 cm gaps between layers (no overlap at
the start), all sliding sideways at up to 0.15 m/s; the physical answer is a pile that stops within a few cm and
rests. Settings unchanged (1 substep, 4 + 1 sweeps, 60 Hz soft contacts). Logs: `bench/extras2-*`,
`bench/extras-cyl-*`, `bench/all-cyl-*` (`./bench_extras.sh`). **Hashes match on 1 and 10 threads in every
run**, and with the new flag off the published hashes are reproduced bit for bit.

**"Converged" here** means R's worst closing normal velocity at a touching contact after the step, the nearest
analogue of M2's residual. R runs a fixed 4 + 1 sweeps and never iterates to a tolerance, so I count the steps
where that velocity exceeds **1e-3 m/s**: a thousand times looser than M2's 1e-6 m/s test.

### Results, 1 thread (10 threads: same answers and hashes; times within noise, except where noted)

| Scene | ms a step (p99) | Steps closing > 1 mm/s | Accuracy |
|---|---|---|---|
| S1-slip, as published | **26.1** (51) | — | **fails**: the sliding front wheel sinks through the ground (centre at −0.01 m by 1 s), the wagon is then thrown 5 m up and runs backwards at 7.9 m/s; penetration 0.36 m; speed 68 % off its own traction impulse |
| S1-slip, `--cylinder-support` | 11.4 (17) | — | no blow-up, but speed 0.832 m/s is **11.6 % off** its own traction impulse (M2: 0.0000 %); `\|λt\|/(μλn)` up to **1.414** (each tangent row clamped alone: a box, not Coulomb's disk); rolling wheels slip up to 0.8 m/s (M2: 9e-13); all four driven wheels slide (M and M2: the rear pair sticks). 10.7 of the 11.4 ms is free motion: RK4's 0.05 rad turn limit needs ~36 microsteps a step on a wheel spinning at ~440 rad/s |
| S1-drop, as published | 3.13 (5.5) | 19 / 480 | **speed at 2 s 0.0503 m/s, half the exact 0.100781** (`(M + ΣI/r²) v = 4τT/r` by linear momentum); one driven wheel never regains traction and spins freely at exactly τ/I; penetration 1.8 mm |
| **S1-drop, `--cylinder-support`** | **1.00** (1.08) | 22 / 480 | **0.100789 m/s (0.008 %)**; penetration 0.96 mm peak, 4e-5 m at rest; energy never rises (5.6e-9 J); load = weight to 0.0000 % |
| S4 aligned 3×3×3 | 0.35 (0.39) | 480 / 480 | drift 2.1 mm, penetration 0.6 mm |
| S4 aligned 4×4×4 | 0.95 (2.3) | 480 / 480 | drift 3.9 mm, penetration 1.1 mm |
| S4 aligned 5×5×4 | 1.55 (1.8) | 480 / 480 | drift 4.9 mm, penetration 1.0 mm |
| S4 aligned 6×6×5 = 180 | **3.00** (3.5) | 480 / 480 | drift **1.2 cm**, penetration 2.2 mm, still moving at 6 cm/s at 2 s (M2: 9e-9 m, at rest) |
| S4-jitter 4×4×4 = 64 | 0.19 (0.24) | 470 / 480 | drift 7.7 cm (6.4 cm lateral), penetration 3.5 mm, **not at rest at 2 s** (KE 94 J, 8 cm/s); closing residual up to 0.57 m/s |
| S4-jitter 6×6×5 = 180 | **0.60** (0.66) | 470 / 480 | drift 11.8 cm (10.4 cm lateral), penetration 5.8 mm, **not at rest** (KE 562 J, 19 cm/s); residual up to 0.73 m/s. (M2: converged, 2 cm, at rest, but 8.6 ms mean and ~1 s worst step) |

The piles and S1-slip times on 10 threads were 3.3 ms (180 aligned) and 13.3 ms (slip): one island each, so
the difference is machine load. Energy never rose in any pile (R's soft contacts and relax sweep only dissipate).

### What failed, and the fix

**A spinning wheel's contact point was a material point.** The narrow phase finds a cylinder's lowest tread
points, but the solver stored them in the wheel's body frame and re-read the gap from that material point at
the current pose (`solver.rs`, `separation`). On a smooth wheel the contact point belongs to the shape, not
the material: at ω the stored point rises `r (1 − cos ωh)` a step, 0.7 mm at 13 rad/s, ten times the soft
contact's penetration. The wheel then reads as lifted, gets no normal force and so no friction, spins faster,
and never re-engages. Rolling at 1 rad/s (S1) hides it; any wheelspin (the drop's airborne wheels, the slip)
exposes it. The flag `--cylinder-support` (`SolverConfig::cylinder_support`, off by default so published
results reproduce) re-derives the tread-edge support point at the current pose. With it, S1-drop is exact and
**S1, S2 and S3 still pass** (`bench/all-cyl-*`): S1 speed 0.5039 m/s exact and penetration 3.5e-5 m (was
9.0e-5: the rolling wheels' points no longer rise); S2 and S3 unchanged. It should become the default.

**What the fix does not cure** (R's real weaknesses on these scenes):
1. **Friction is a box**, not Coulomb's disk: up to 41 % too much friction diagonally. Projecting the 2-vector
   onto the disk is a small change, not made here.
2. **Spinning wheels are expensive**: the RK4 turn limit costs ~10 ms a step for one wagon of wheelspin.
3. **Piles never converge** in 4 + 1 sweeps: every step leaves closing velocities of 2–70 cm/s, an aligned
   180-cube pile creeps 1.2 cm, and an unaligned pile is still moving after 2 s with ~10 cm of drift where the
   physical answer is ~2 cm and rest. The cost, though, is **bounded and small** (0.6–3 ms at 180 cubes): the
   opposite trade from M2.

Unit tests after these changes: 9, all pass (`bench/test-r.txt`). New code: `World::add_dynamic_moving`, `scenes::run_s4_jitter`, the `--cylinder-support` flag, `--scene s4jitter` (also in `--scene extras`), `bench_extras.sh`.
