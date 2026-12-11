# Kernels and fleets: where the core's time goes, and how fleets fit their budgets

Research for the core stress gate, written 2026-12-11 against `kinetic-rebuild` at `aa0bcbd` (after round 7,
`docs/decisions.md` §22). The research is from reading the code and the recorded measurements only. No build, test or
profiler was run. Every gain below is an estimate, with its reasoning, until a later round measures it. Paths are
relative to the repository root. The prototypes are small single-threaded Python models in `kernels-and-fleets/`
beside this file.

## Verdict

**Part 1, kernels.** The best bet is **link-local contact rows** (K1). The contact rows of one manifold sit on one link,
with the static ground or a lone body on the other side. Read that link's velocity once. Update it row by row through
the link's operational-space inverse inertia, a 6×6 matrix built once a substep along the link's path. Push the
manifold's summed impulse up the tree once. Add a single-source fast path for the push.

This is the same Gauss-Seidel in the same order, so the answers change only in their rounding. It removes almost every
root-to-link walk, and those walks are what scene I's prepare and sweeps spend their time on. The visit model
reproduces the measured 3.7 ms biased sweep at 4–8 ns a link visit, and predicts 14–50× fewer visits for scene I. I
expect I's prepare and sweeps to fall from 10.6 ms to about 1–2 ms a substep, and the row work of every deep or
contact-heavy tree to fall 3–8×.

Confidence: high that the walk count drops (it is a restatement of the current arithmetic). Medium on the wall-clock
factor, since nobody has measured the cost per visit after the change.

**Part 2, fleets.** The best bet is a **cluster LOD built exact-first**. A cluster is one island with the networks coupled
to it. The tiers, from most to least exact:

1. Exact tiers first:
   - a drive no longer holds a resting island awake;
   - a network component is skipped while it sits at a verified fixed point;
   - locked joints and sticking cargo are folded into composite bodies while their holding conditions are met.
2. Then deterministic staggered rate reduction: whole clusters step at 60 or 30 Hz, phased by cluster index. They
   promote back exactly before they meet a faster cluster, and fluid chambers are quasi-static at the slower rates.

The budget model (`fleet_lod.py`) gives these results:
- **B fleet** falls to about 4–5 ms, but only after scene A's networks are fixed and Part 1 lands. Before that, no
  LOD reaches 6 ms while even one machine is at full detail, because that machine's own serial frame chain is 6.4–10.3
  ms.
- **B pickups** needs all of it, plus the cargo welding and a fix for wheel spin. It comes out at about 6–9 ms. This is
  the hardest scene; confidence is medium-low.
- **F** lands at about 9 ms. It hinges on the real CPU work of scenes C, D and E, which the bench does not report yet.

**The facts behind the ranking** were found in the code and checked against the measurements:
1. **The fleet is work-bound, not schedule-bound.** A greedy P/E scheduling model reproduces the measured 14 ms a step
   for B fleet to within 10 %. No reordering of today's work beats the bound of total work over core capacity by more
   than about 1.2×.
2. **Below 4,000 awake trees, a world's physics runs on a pool of half the threads**
   (`crates/kn-physics/src/world/pool.rs:15`, `:49`). B fleet's physics runs on 5 threads.
3. **A joint drive keeps its island awake forever** (`crates/kn-physics/src/world/step.rs:217-224`). Every port-coupled
   motor has a drive damping, so parked machines and pickups never sleep.
4. **Wheel spin splits work for whole trees and the whole world.** A Runge-Kutta step turns at most 0.05 rad
   (`crates/kn-articulation/src/rk4.rs:20`, `:83`), so a tree's whole free motion is cut into microsteps once any joint
   spins faster than 12 rad/s at 240 Hz. Any joint faster than 60 rad/s splits every island's substeps
   (`crates/kn-physics/src/world/step.rs:121-142`). A 0.35 m wheel passes 12 rad/s at 4 m/s.
5. **The end of every step has serial passes over every tree:** `sync_velocities` and `transmitted_forces`
   (`crates/kn-physics/src/world/step.rs:105`, `crates/kn-physics/src/world/readout.rs:19`).
6. **Scene B pickups carries 9,600 loose crates.** That is scene H's size: about 1.8 ms a step on all cores, or about
   7 ms a frame, before a single truck is stepped.

---

## Part 1: kernel efficiency

### 1.1 The machine and the measured kernels

**The Apple M4**, from `sysctl`:
- **Performance cores:** 4, each with a 128 KB L1D; they share a 16 MB L2.
- **Efficiency cores:** 6, each with a 64 KB L1D; they share a 4 MB L2.
- **Cache lines:** 128 bytes.

**Peak throughput.** Each P core has four 128-bit floating-point pipes. Under the determinism rule, a multiply and an
add are separate instructions (no fused multiply-add). So the scalar f64 peak is about 4 operations a cycle, and NEON
f64x2 gives about 8. Dependency-bound 3×3 and 6×6 algebra sustains roughly 1.5–3 operations a cycle on a P core. An E
core runs this kind of code at roughly 0.33–0.5 of a P core's speed; this report assumes 0.4.

| Kernel | Measured | Work estimate | Achieved | Gap and why |
| --- | --- | --- | --- | --- |
| Contact sweep, scene I (`solve.rs:197`) | 3.7 ms a substep | 1,728–3,456 rows; 0.45–0.9 M link visits (`walks.py`) | 4–8 ns, or 18–36 cycles, a visit | About 7 visits a row, 3 of them arithmetic of ~90 flops on 3-column 1-DOF data. Each visit chases a `parent` index to a new link record of about 1.5–2 KB, so the walk is latency-bound. |
| Row masses, scene I (`solve.rs:140`, `sparse.rs:32`, `:58`) | 3.3 ms a substep | 5 visits a row (span, mark, unmark, inward, outward) | Same | Twelve rows on one wheel each walk the same path again. |
| Free motion, scene A (`rk4.rs:158`) | 0.19 ms a substep for 112 links | At least 5 articulated-body passes, 5 kinematics passes and 4 rotation passes: about 8–9 kflop a link a substep | About 5 Gflop/s, or ~1.1 flop a cycle | About 3× below a P core's practical scalar rate. About a third of the flops are wasted (§1.2, K6); the rest is AoS loads and 9 allocations a Runge-Kutta step. |
| Sparse LU, scene E (`lu.rs:180`) | 15.5 µs a factorisation, about 4 a step | 2,820 multiply-subtracts | 0.36 Gflop/s, 0.08 flop a cycle | About 40× below scalar. The work is bookkeeping: an O(nnz) compare, two clones, scatter, gather, and range and diagonal lookups per entry. |
| Network stamps, scene E (`component.rs:399`) | Most of 0.296 ms a step | About 1,700 elements × 6 stamps | About 20 ns an element | A `Box<dyn Element>` call each, a `libm` transcendental in each hose, and AoS element data. |
| Packed contacts, scene H (`lone/wide.rs`) | 1.84 ms a step for 10,000 boxes | Four f64 lanes | — | Already wide, and already meets its budget. Leave it. |
| Narrow phase | 1.08 ms for scene H (round 1 profile) | parry SAT with a body-pair manifold cache | — | Not in any fleet or monster profile as a leading cost. Leave it. |

### 1.2 Ranked wins

Each entry gives the change, where it goes, the expected gain and its reasoning, the effect on accuracy and
determinism, the risks, and an experiment with its acceptance test and the files it touches.

#### K1. Link-local contact rows: one walk a manifold, not seven a row (biggest kernel win)

**What.** Three changes in `crates/kn-constraint/src/solve.rs:197-259` and `crates/kn-articulation/src/sparse.rs`:

- **(a) A single-source push.** `push_impulse` (`sparse.rs:89`) runs `span` with marks, then an unmark pass, a
  `sort_unstable` (`:53`), a clear pass, the inward pass and the pending pass. For a row on one link, the path is simply
  the parent chain. Run the inward pass and the pending update in one walk up that chain, with no marks, sort or clear.
  This cuts the visits for the push from 5 to 1.
- **(b) Link-local batching.** Contact rows come out of `contact_rows` (`rows.rs`) in runs of normal, friction and
  friction for each point of a pair. When a run's moving sides are one tree link `k`, plus at most a lone body or a
  static:
  1. Read `v_k` once with `velocity_at`.
  2. Solve each row of the run against `v_k + Λ_k⁻¹ Σ j δ`, where `Λ_k⁻¹` is the link's 6×6 operational-space inverse
     inertia: its velocity response at its own reference point to a spatial impulse there.
  3. Push the run's summed spatial impulse once at the end.

  This is Gauss-Seidel in exactly today's row order; only the association of the sums changes.
- **(c) Masses from Λ⁻¹.** `prepare_row` (`solve.rs:87`) finds each row's mass with its own span and response walk.
  Instead, compute `Λ_k⁻¹` once a substep for each contact link, with one inward and outward pass carrying 6 right-hand
  sides along the link's path. Then each row's mass is `1 / (jᵀ Λ_k⁻¹ j)`, plus the lone side's
  `jᵀ I_root⁻¹ j`, which is already in `row.fast`. The lazy masses of rows with `NaN` mass become free.

This is the classic operational-space inverse-inertia recursion:
- Kreutz-Delgado, Jain and Rodriguez, "Recursive formulation of operational space control", *IJRR* 11(4), 1992.
- Chang and Khatib, "Operational space dynamics: efficient algorithms for modeling and control of branching
  mechanisms", ICRA 2000.
- Wensing, Featherstone and Orin, "A reduced-order recursive algorithm for the computation of the operational-space
  inertia matrix", ICRA 2012.

It is applied to impulses as in Mirtich (PhD thesis, UC Berkeley, 1996). Box2D v3 (MIT) keeps a body's velocity local
through its contact solve for the same reason; this extends that to a link inside a tree.

**Gain.** From `walks.py`, calibrated on the measured 3.7 ms:

| Case | Visits a sweep, today | (a) alone | (a) + (b) | + re-rooting (K4) |
| --- | --- | --- | --- | --- |
| Scene I, 2 points a wheel | 453,600 | 194,400 (2.3×) | 32,400 (14×) | 17,280 (26×) |
| Scene I, 4 points a wheel | 907,200 | 388,800 (2.3×) | 32,400 (28×) | 17,280 (52×) |
| A pickup rig (wheels, chain, bed) | 20,580 | 8,820 (2.3×) | 2,688 (7.7×) | 2,562 (8×) |

Prepare falls 5–10× on scene I and 2.7× on a pickup.

The per-row arithmetic that remains is about 50–80 flops: a dot product with the 6×6 response and a clamp. For scene
I's 1,728–3,456 rows, that is about 0.1 ms a sweep. So I's prepare plus two sweeps, 10.6 ms a substep today, should land
near 1–2 ms. The visits are no longer the limit; the per-row arithmetic and the warm start are. The warm start
(`solve.rs:173`) pushes once a row too, so batch it the same way.

**Accuracy and determinism.**
- Exact in exact arithmetic. The rounding differs, so every hash with tree contacts changes once.
- Determinism holds: the batching depends only on the row order, which depends only on the model.
- The box hashes (pile, lab, tilted) use only the packed solver. They must stay **unchanged**, which makes a sharp
  check.

**Risks.**
- **Rows with two links of one tree (self-contact, #43's chains).** Keep them on the general path.
- **Rows shared with the packed solver's hand-off** (`lone_hand_out` and `lone_take_back`). Batch only runs whose lone
  side is in the general solver's hands for the whole pass.
- **The relaxing sweep's `touched` bookkeeping** (`solve.rs:205`) must still mark the tree.

**Experiment.**
1. A unit test in `crates/kn-articulation/src/sparse/tests.rs`. For random trees of 1–200 links with hinges, sliders
   and balls, the 6-column response must equal six single pushes read back with `pending_at`, within 1e-12 relative.
2. A test in `crates/kn-constraint` (or `crates/kn-physics/src/tests`). A batched sweep and an unbatched sweep over the
   same rows must give link velocities within 1e-12 relative after one substep.
3. All hand-value tests must pass: chains, gear train, ropes, branches and slung loads.
4. `probe i --features profile`: prepare, biased and relaxing together at no more than 2.5 ms a substep, down from
   10.6. Scene A's physics a step must not get worse.
5. The box hashes must be unchanged, and every stress hash must agree on 1 and 10 threads.

**Files:** `crates/kn-articulation/src/sparse.rs`, `crates/kn-articulation/src/response.rs` (the 6-column response),
`crates/kn-constraint/src/solve.rs`, `crates/kn-constraint/src/rows.rs` (mark each run's link), and
`crates/kn-constraint/src/held.rs` and `drift.rs` (only if a run's rows are held).

#### K2. One task an island a step, its own substep count, and no serial whole-world passes

**What.** Three changes:

- **(a) A step is one task an island.** Today a substep is about eight parallel loops with a barrier after each
  (`crates/kn-constraint/src/substep.rs:74-123`):
  - free motion over trees;
  - building rows, prepare and blocks, and the biased pass over islands;
  - positions over trees;
  - the projection and the relaxing pass over islands;
  - momenta over trees.

  Then come serial `store_impulses` and `record_impulses` (`solve.rs:264`, `substep.rs:170`). Instead, run an
  island's whole step, every substep, as one task on the pool.
- **(b) Each island its own substep count.** Today `substeps_needed` (`step.rs:121`) takes the fastest joint of the
  whole world. Decision §22 names this as G's lever.
- **(c) Parallel tree passes.** The serial loops at `step.rs:105` (`sync_velocities`) and `readout.rs:19`
  (`transmitted_forces`) become parallel passes over trees. Each tree is independent, so this is bit-identical.

**Gain.**
- **(c)** Estimated about 0.3–0.6 ms a step for 5,000 tree links (B pickups), which is 1–2.5 ms of its frame, and 0.1
  ms a step for B fleet.
- **(b)** Each island pays only its own splits. G (7.2 substeps a step, from one flung member, #60) should drop toward
  the main island's 1–2: about 2–4× on G's physics. A fleet stops paying for one whipping chain or one fast wheel
  anywhere.
- **(a)** Removes about 8 × 1.4 barriers a step, and lets a heavy island and light ones overlap. `schedule.py` says this
  is only a 1.05–1.2× gain for B fleet's 20 equal machines: their tasks are coarse, and the fleet is work-bound. It is
  worth more for mixed worlds (F) once it is combined with K3's ordering.

**Accuracy and determinism.**
- (a) and (c) are bit-identical on any world.
- (b) is bit-identical on a world of one island. Elsewhere it changes only the islands whose own count differs from
  the world's. Determinism holds, because each island's count depends only on its own state.

**Risks.**
- The packed solver's colours span every lone body, and it takes turns with the general solver pass by pass
  (`lone_hand_out` and `lone_take_back`). Islands with shared lone bodies keep today's barrier path at first; islands
  with no shared bodies (the cranes) take the fused path.
- Per-island substeps make `rescale_impulses` (`step.rs:75`) per island. Contact points hold their island's substep
  length.

**Experiment.**
1. Land (c) alone: every hash must be unchanged, and `finish` per step must fall (`probe b-pickups --features profile`).
2. Land (a) for islands without shared lone bodies: every hash must be unchanged. B fleet's physics wall a step must
   fall by at least 1.1×.
3. Land (b): G's mean substeps a step must fall to 3 or fewer; G's frame must fall by at least 1.8×; every hand-value
   test must pass.

**Files:** `crates/kn-physics/src/world/step.rs`, `crates/kn-physics/src/world/readout.rs`,
`crates/kn-constraint/src/substep.rs`, `crates/kn-constraint/src/part/split.rs`, and `crates/kn-constraint/src/lone/*`
(the hand-off guard).

#### K3. Where threads run: the pool by work, the longest island first, and performance cores for the critical island

**What.** Three changes:

- **(a) Choose the pool by work.** `pool.rs:49` sends any world with fewer than 4,000 awake trees to a pool of half
  the threads. That rule was tuned on box piles (`pool.rs:1-9`), but it also catches B fleet: 20 heavy islands, under 4,000
  trees. Choose the pool by estimated work, such as the sum over islands of rows times mean depth plus links, not by
  tree count.
- **(b) Start the longest island first.** `run_parts` (`split.rs:273`) hands islands out in index order. Sort the task
  list by estimated cost, longest first (Graham, "Bounds on multiprocessing timing anomalies", *SIAM J. Appl. Math.*
  17(2), 1969). Rayon's work stealing (Blumofe and Leiserson, *JACM* 46(5), 1999) then starts the big island first.
- **(c) Put the serial island on a performance core.** One island's Gauss-Seidel is one sequence on one core. On an E
  core it runs about 2–3× slower. Apple's guidance is that threads of higher quality-of-service class are placed on P
  cores ("Apple Silicon CPU Optimization Guide", 2024). Give the simulation workers a higher QoS class through a small
  audited boundary call (`pthread_set_qos_class_self_np`) from rayon's `start_handler`. Alternatively, run two pools:
  four threads at high QoS for the heavy islands, and six at utility QoS for light islands, far LOD tiers and
  background preparation.

**Gain.**
- **(b)** For a mix such as F (one big island among many small ones), `schedule.py` gives 21.2 → 12.3 ms a step with
  the big island last against first: up to 1.7×. For 20 equal machines it gains nothing.
- **(a)** About 1.0–1.2× on B fleet's physics phase.
- **(c)** Up to 2–3× on single-island scenes (A at 1.15 cores, I at 1.73, G at 2.8), wherever the island lands on an E
  core today. This is unmeasured.

**Accuracy and determinism.** None of the three changes any value: the pool never changes results
(`tests::one_thread_and_many_give_the_same_bits`).

**Risks.**
- QoS raises power use.
- The unsafe call must live in a crate on the design document's audited boundary list, not in a physics crate.

**Experiment.**
1. Record P and E cluster residency with `powermetrics --samplers cpu_power` during `stress a 1 120 0` and
   `stress i 1 240 0`. If the busy thread shows E residency, (c) is worth doing.
2. Build with `SMALL` set to 0: B fleet's hash must be unchanged and its physics split must fall.
3. Add the LPT order: hashes unchanged; F's frame must fall.

**Files:** `crates/kn-physics/src/world/pool.rs`, `crates/kn-constraint/src/part/split.rs`, and the app's or a
boundary crate's thread setup.

#### K4. Hot link records in SoA, and tree order: DFS with the heavy child first, the root at the centroid

**What.** `Link` (`crates/kn-articulation/src/tree.rs:35-62`) holds `LinkDynamics` (`:86-146`) and the Runge-Kutta
`Stage` (`:66-82`): about 1.5–2 KB a link, read whole on every walk. A path walk needs only `parent`, `at`, the motion
subspace columns, `U`, `D⁻¹`, `pending_u`, `sp` and `su`.

- **(a) A compact walk record.** Split those out into a struct-of-arrays, specialised by degrees of freedom: about
  190 bytes, or 2 cache lines, for a hinge or slider; a side table for 3-DOF balls; none for fixed links. Keep parents
  as a `u32` array, so a whole path's indices load from one or two cache lines before the arithmetic starts. This turns
  the pointer chase into independent loads.
- **(b) DFS order.** Renumber links at topology time in depth-first preorder with the heaviest subtree first, after
  heavy-light decomposition (Sleator and Tarjan, *JCSS* 26(3), 1983). Every root path then crosses O(log n) contiguous
  runs, and every subtree is contiguous. Decision §21 found that contiguity is the precondition for doing the
  branch-parallel articulated-body passes in place.
- **(c) Re-root at the centroid.** Re-root a tree at its row-weighted centroid when that shortens the mean row depth.
  Any link may be the floating base (Featherstone, *RBDA*, 2008, §9).

**Gain.**
- **(a)** About 2–3× on each visit. The walk is latency-bound at 18–36 cycles a visit against about 35 flops of useful
  1-DOF arithmetic, and two lines replace about 12. It also removes 3-column work on 1-DOF links: `ut` and `u_mul`
  over three columns (`dynamics.rs:38-45`), and a 3×3 `D⁻¹` product.
- **(c)** Scene I's mean row depth goes from 36.5 to 19.0: 1.9× on its walks. On a pickup it barely changes things, so
  apply it only where it pays.
- **(b)** About 1.1–1.3× on walks, more from the in-place branch passes it enables.

**Accuracy and determinism.**
- (a) is bit-identical if every operation keeps its order (except signed zeros from dropped `+ 0.0` terms).
- (b) and (c) change the order of children's sums and the reference of the root, so hashes change. The answers are the
  same to rounding.

**Risks.**
- The topology code (`crates/kn-physics/src/world/topology.rs`) and `JointPlace::Tree { tree, link }` indices
  everywhere must map through the new order.
- The readouts must report loads in the user's joint terms after re-rooting.

**Experiment.**
1. Land (a) with every hash unchanged.
2. Then land (b) and (c) behind a setting, and compare against the old order:
   - every hand-value test passes;
   - scene I's prepare and sweeps fall by at least 1.7× for (c);
   - re-rooting gives joint loads within 1e-9 relative of the unrooted tree's on the cantilever, pendulum and cart
     tests.

**Files:** `crates/kn-articulation/src/{tree,sparse,dynamics,response}.rs`, `crates/kn-physics/src/world/topology.rs`.

#### K5. A spinning wheel must not shorten anyone's step

**What.** Two limits key off a spinning wheel:
- `step_length` (`rk4.rs:83`) cuts a tree's whole free motion into Runge-Kutta microsteps so that no joint turns more
  than 0.05 rad in one.
- `substeps_for` (`step.rs:134-142`) splits the world's substeps at 0.25 rad.

Both count a wheel's spin about its own axle. When a hinge's child is axisymmetric about the hinge axis (its centre of
mass on the axis, its two transverse principal inertias equal) and it has no children of its own, its articulated-body
quantities do not depend on its angle. The motion subspace, the world inertia and the bias terms are all invariant, so
its spin needs no short step. Exclude such joints from both limits.

The real coupling is the contact. Kept manifolds anchor points in the wheel's material (`narrow.rs:83-90`); at 57 rad/s,
an anchor travels 0.24 rad around the rim in one 240 Hz substep. So a body of revolution needs its contact anchor
re-placed each substep at the support point along the normal. The tyre model of plan §17.6 needs exactly that
contact patch anyway (`docs/design/tyres.md`).

**Gain.** For a driving rig (wheels of radius 0.35 m):

| Road speed | Wheel spin | Runge-Kutta microsteps for the whole 50-link tree |
| --- | --- | --- |
| 10 m/s | 29 rad/s | 3 |
| 20 m/s | 57 rad/s | 5 |
| 30 m/s | 86 rad/s | 7, and every island in the world takes 2 substeps |

So expect 3–5× on a moving vehicle's free motion, and up to 2× world-wide at road speed. B pickups' DC motors have a
no-load speed of 96 rad/s (`pickups.rs:104`, 48 V over 0.5 V·s/rad), so they plausibly run in this regime. This is
unverified.

**Accuracy and determinism.** The exclusion is exact for a truly axisymmetric child. A wheel whose inertia is nearly but
not exactly axisymmetric needs a tolerance, for example a transverse inertia difference of no more than 1e-6 relative.
Hashes change wherever a wheel spins fast.

**Risks.**
- An unbalanced wheel or a cam is not axisymmetric and must keep the limit.
- The contact re-anchoring changes rolling friction behaviour, so the rolling-wheel tests must be rerun.

**Experiment.**
1. **Measure first.** Add counters for Runge-Kutta microsteps a tree a substep and substeps a step to the probe. Run
   `probe b-pickups`: if the mean microsteps exceed 1.5 while the rigs drive, this item is worth it.
2. **Then the test.** A wheel rolling on flat ground at 30 m/s for 10 s:
   - travel equals `r ω` within 0.1 %;
   - no vertical bounce over 0.1 mm;
   - no energy gain;
   - the same at 1 and 10 threads.

**Files:** `crates/kn-articulation/src/rk4.rs`, `crates/kn-physics/src/world/step.rs`, and
`crates/kn-contact/src/narrow.rs` (anchors on bodies of revolution).

#### K6. The free motion's wasted flops and allocations

**What**, in `crates/kn-articulation`:

| Waste | Where | Cost |
| --- | --- | --- |
| `about_anchor` computed for every joint, but used only for balls | `dynamics.rs:159` | A spatial `shift`: about 220 flops a link a pass, roughly 15 % of a pass |
| `U = Iᴬ S` formed for all three columns whatever the joint's DOF | `dynamics.rs:147` | 132 wasted flops on a 1-DOF link |
| The parent joint frame's pose composed three times a link a stage | `motion_subspace` (`kinematics.rs:65`), `compliance` (`dynamics.rs:90`), `parent_rotations` (`rk4.rs:49`) | Two of the three are redundant: compose once a stage into a scratch field |
| Nine heap allocations every Runge-Kutta step | `rk4.rs:107`, `:111`, `:120`, plus `parent_rotations` at `:227` and `:254` | `rates`, four `theta` and four `rot` vectors: use per-tree scratch vectors |
| A `BTreeMap` of drives built every substep and looked up per link | `substep.rs:43`, `:54`; `entry.rs:67` | Use a per-link field set when the drive changes |

**Gain.** About 1.3–1.6× on the free motion, which is 0.19 of A's 0.53 ms physics substep.

**Accuracy and determinism.** Bit-identical, except where a dropped `+ 0.0` changes a signed zero. Check every hash.

**Experiment.** Land these one at a time. Every hash must be unchanged. A's `sub.free` must fall by at least 1.25×.

**Files:** `crates/kn-articulation/src/{dynamics,kinematics,rk4,entry}.rs`, `crates/kn-constraint/src/substep.rs`.

#### K7. Network kernels: typed element arenas, an LU program, and no wasted checks

**What.** Three changes:

- **(a) Typed element arenas.** Elements are `Vec<Box<dyn Element<S>>>` (`crates/kn-net-core/src/network.rs:75`,
  `component.rs:35`). Keep one arena an element type, with an enum or a per-type `Vec`, ordered as today. A stamp then
  iterates each type's slice in a tight loop: no virtual call, contiguous data, and branches that predict.
  Transcendentals stay on `libm`, scalar.
- **(b) An LU factorisation program.** `Lu::factor` (`crates/kn-sparse/src/lu.rs:180-195`) compares the whole matrix
  to the last factorised one, clones the matrix twice, then scatters, eliminates and gathers through a work vector with
  range and diagonal lookups per entry (`:218-245`).
  - For a fixed pattern, compile the elimination once at `symbolic` into a flat program of `(dst, l, u)` slot triples
    and pivot slots, in today's order. A factorisation then runs that list in place on `factors`: the same subtractions
    in the same order, so the results are bit-identical. The same applies to `solve_using`'s two sweeps, as KLU's
    refactorisation does (Davis and Palamadai Natarajan, "Algorithm 907: KLU", *ACM TOMS* 37(3), 2010).
- **(c) A cheap unchanged-matrix check.** Replace the O(nnz) unchanged-matrix compare with a flag the stamp sets when
  any slot's value changes. The comparison can stay in debug builds.

**Gain.**
- **(b)** About 3–5× on a factorisation: E from about 60 µs to about 15 µs a step, about 15 % of E's step.
- **(a)** About 1.3–1.5× on stamps, which are most of E and C.
- Together, about 1.3–1.5× on E, from 0.296 ms to about 0.2–0.23 ms. That would give E a real margin instead of 1–2 %.

**Accuracy and determinism.** (b) and (c) are bit-identical. (a) is bit-identical if each element's arithmetic and the
order of the node sums are kept.

**Risks.** (a) is a broad refactor of `kn-net-*`, since every domain's elements move. Do it type by type, starting with
cables, resistors, hoses and volumes.

**Experiment.**
1. (b) first: hashes for C, D, E and I must be unchanged, and E's factorisation must take no more than 5 µs on the
   `kn-sparse` bench.
2. (a) for one type at a time: hashes unchanged. E's network step must be no more than 0.24 ms at load 5 or less.

**Files:** `crates/kn-sparse/src/lu.rs` and `lu/pattern.rs`, `crates/kn-net-core/src/{network,element}.rs` and
`network/component.rs`, and each `kn-net-*` crate's element module.

#### K8. Smaller items, cheap and bit-identical

| Item | Where | Fix |
| --- | --- | --- |
| A ~500-byte `Row` copied by value for every row of every sweep | `solve.rs:129`, `:212` | Read fields through a reference. Also shrink `Row`: `Kind::Normal` carries two anchors and a normal that the friction rows do not need |
| `touched` allocated every relaxing sweep | `solve.rs:205` | Keep it in the `Part` |
| Two vectors of the world's size rebuilt for every pass, about 4 passes a substep | `run_parts`'s `mine` and `others` (`split.rs:236-252`) | Build once a substep (they are O(trees): 10,000 entries for B pickups) |
| BTreeMaps and vectors built for every block every substep | `joint_blocks` (`block.rs:54-87`), `active_set` (`:263-290`), `dense.rs:40-41` | Small today (A's blocks are 0.04 ms a call); worth it only when touching that code |
| A linear search for every awake tree in sleeping | `driven.contains(&island)` (`step.rs:224`): O(trees × driven), about 4 M compares for B pickups on a step where some tree is still | A `Vec<bool>` by island |
| Every projected row on a tree runs `propagate` and `displace` over the whole tree, with forward kinematics and an allocation | `displace_row` (`project.rs:98-117`) | Today every general tree holds forces, so contact rows on trees skip projection. Only blocks pay. A latent O(rows × links) trap: if projection is ever re-enabled for tree contacts, use K1's path-local response |

**Branchiness and bounds checks.** The `no indexing` rule makes every access a `get` with a branch. In the walks and
the LU, iterate over zipped slices or `chunks_exact`, or check a range once before the loop (`if end > len { return }`)
so the compiler can hoist the checks. K4's and K7's flat arrays make that natural.

#### K9. Later: SIMD lanes across trees of the same design

A fleet of one design (a hundred traffic pickups) has identical topology, and its articulated-body passes are the same
operations on different data. Running two trees in the two f64 lanes of a NEON register, with no fused multiply-add and
the same operation order, gives the **same bits as the scalar code**, lane by lane. That is testable.

The gain is up to about 1.6–1.8× on the free motion of batched trees. It is a large change and needs SoA records (K4)
first. The idea is the batched-robot evaluation of accelerator simulators, for example MuJoCo's MJX (Apache-2.0), done
here on the CPU with bit-exact lanes. Rank it after K1–K7.

### 1.3 Considered and not recommended

- **f32.** The articulated-body quantities run to conditions of 1e8 by design (`BALL_CONDITION` = 1e-8,
  `dynamics.rs:280`). Mass ratios reach 1e4 across a joint (§20), hydraulic flows are converged to 1e-10
  m³/s, and positions span a 128 km world. f32's 6e-8 epsilon fails all of these. The only sound place is the packed
  solver's lanes (4 f32 lanes instead of 2 f64 per register, at most 2× there), and scene H already meets its budget.
  Not worth a second precision.
- **Gauss-Seidel within one tree in parallel, bit for bit.** It is impossible, as §21 showed: every row reaches the
  root. The block-parallel alternative is open question 1 of §21 and §22's decision, and other research covers it. Not
  repeated here.
- **Evaluating one component's elements in parallel.** Rejected in round 6 with measurements; K7(a) is the in-core
  alternative.
- **Nested dissection.** Rejected in round 5 with measurements.
- **False sharing between islands.** Not a real cost:
  - each island's rows are their own heap `Vec` (`split.rs:40`);
  - each tree's links are their own heap `Vec`;
  - only adjacent `Tree` headers in `Vec<Tree>` share a 128-byte line at their boundary, and those headers' written
    fields (`pending`, `pending_root`) change once a row.

  The scheduling model also needs no false-sharing term to reproduce the measured fleet frame.
- **Contact generation.** It is not a leading cost in any monster profile. The body-pair manifold cache already keeps a
  manifold across steps (`narrow.rs:83-90`).

---

## Part 2: fleet level of detail

### 2.1 What the budgets need

`fleet_lod.py` combines the measured costs with the capacity of 4 P cores plus 6 E cores at 0.4. Its efficiency of 0.8
is the efficiency at which `schedule.py` reproduces the measured fleet. Two limits matter:

1. **Work over capacity.** The cores deliver about 5.1 P-core ms of work per ms of wall time. A 6 ms frame therefore
   holds about 31 P-core ms of work.
2. **The longest serial chain.** One full-detail machine's frame runs its island on one core. Today that is 10.3 ms
   for scene A, and 6.4 ms once its networks are back to round 6's cost. Both are over 6 ms whatever LOD does to the
   other nineteen machines.

| Scene, B fleet (20 machines working) | Work, ms | Wall, ms |
| --- | --- | --- |
| Today, all at full detail | 206 | 40 (measured 56) |
| Today, 2 full, 6 at 60 Hz, 12 at 30 Hz | 63 | 12.3: limited by one machine's 10.3 ms chain |
| Networks fixed, 2 full, 6 at 60 Hz, 6 at 30 Hz, 6 idle and locked | 34 | 6.6 |
| Networks fixed + Part 1, 2 full, 6 at 60 Hz, 12 at 30 Hz | 23 | **4.6** |
| Networks fixed + Part 1, with 6 idle and locked | 20 | **3.9** |
| Scene A's own gate met (1 ms a frame), all 20 at full detail | 20 | 3.9 |

**The point.** B fleet's budget is scene A's budget times a parallel efficiency of about 3.4. Once A meets its own gate,
the fleet fits even at full detail, and LOD becomes margin. Until A is under about 4 ms a frame, LOD cannot rescue the
fleet. So the first fleet lever is scene A's networks (6.9 of its 10.3 ms, with 6 unconverged solves; the
implementation round is on them), then K1–K7.

**B pickups.** 98 ms on 7.4 cores is about 7.25 P-core ms a rig a frame. Its 9,600 crates are scene H's size by
themselves: about 7 ms a frame on all cores.

| Per-rig cost at full detail | Near rigs at full detail | Wall, ms |
| --- | --- | --- |
| After Part 1 and cargo welding (2 ms a frame) | 10 | 10.9 |
| After Part 1 and cargo welding (2 ms a frame) | 20 | 14.3 |
| Plus K5's wheel fix (1.2 ms a frame) | 10 | **6.6** |
| Plus K5's wheel fix (1.2 ms a frame) | 20 | 8.6 |

A pickup at full detail must cost at most about 1.2 P-core ms a frame, and only about 10 may be at full detail, for 6
ms. **The cargo must be welded while it sticks** (F2). Without that, the crates alone cost the whole budget.

The bench's 100 rigs stand on a 126 m square, so distance bands alone would keep nearly all of them at full detail. The
deterministic work-unit budget of `docs/design/lod.md` §3.3 must do the demoting.

**F** (21 machines plus C, D and E) comes to about 9.3 ms. The uncertainty is the real CPU work of C, D and E: the bench
reports their wall time and the process CPU, and the CPU includes rayon's spin-waiting. Add a busy-CPU measurement to
the bench, the per-thread CPU time of the networks' tasks, before tuning F.

### 2.2 How this relates to `docs/design/lod*.md`

The LOD design documents already lay out five tiers, a deterministic work-unit budget, hysteresis, off-thread
preparation, multirate islands, Kron and Ward reductions, and reduced trees. The proposals below keep that frame. They
differ where the measurements and the code say otherwise:

1. **The per-vehicle costs in `lod.md` §2 are 15–30× below what is measured.** It assumes 250–600 µs a frame at full
   detail; scene A measures 10.3 ms and a pickup about 7.25 ms. The budget manager's work units must be calibrated from
   the bench, not set in advance.
2. **Exact tiers are missing or blocked in the code today:**
   - a resting island never sleeps if it carries a drive (`step.rs:217-224`);
   - no network component is ever skipped;
   - cargo in a bed is never merged.

   These are exact or near-exact, apply at any distance (even beside the player), and cost nothing in accuracy where
   their conditions hold. They come first.
3. **`lod-mechanical.md` §7.3 pins hydraulic machines to 240 Hz while their actuators move.** That leaves the fleet's
   working machines unreduced. The quasi-static chamber reduction (F3) is the way to unpin them. It needs proof in the
   real coupled code, because the linear toy below does not reproduce §4's nonlinear failure.
4. **Rate changes move resting bodies.** The soft contact's frequency is capped at `0.25 / h`
   (`solve.rs:199`), so the resting overlap depends on the rate: 0.28 mm at 240 Hz, 1.10 mm at 60 Hz, 3.87 mm at 30 Hz
   (`multirate.py`, for a 1 t body). A switch from 240 to 30 Hz settles the body by about 4 mm. That is far below a
   pixel beyond 100 m (a 1080p pixel at a 60° field of view spans about 1 mrad, or 0.3 m at 300 m), but it is not zero.
   The pop rule is to switch rates only at a distance where the settle subtends under 0.1 pixel, and to step through 60
   Hz rather than jumping to 30 Hz.
5. **Substeps per island** (K2b) are a precondition of any per-cluster rate. Today a step's substep count is the
   world's.

### 2.3 The proposals, ranked

#### F1. Exact tiers: a resting machine sleeps with its drives, and a resting network does no work (do first)

**What.**

- **(a) A drive no longer keeps a resting island awake by existing.** Today any joint with a drive or drive damping
  keeps its island awake (`step.rs:217-224`). Instead, a drive keeps its island awake only while it would move it. At
  the step's end, `|effort − held| > ε_τ`, or the port's line `effort − c (ω − ω₀)` changed since the last step, by
  more than its tolerance, from a new network answer. A held cylinder with its valve centred, or a parked truck's motor
  with its switch open, then sleeps with its island after the usual still time (`SLEEP_TIME`, `step.rs:12`).
- **(b) A network component goes dormant at a verified fixed point.** A component may skip its step only when both
  hold:
  - every input it reads is bit-identical to the last step's: port rates (exactly zero while the island sleeps), switch
    and valve commands, and element states;
  - its last Newton solve ended at its first iteration with a step of exactly zero.

  The skipped step's answer is then the same bits a solve would give. The skip is decided from state alone, so it is
  deterministic and exact.
- **(c) Slow states stay real.** Any element with an evolving state (a battery's charge under a parasitic load, a
  cooling heat node) breaks the fixed point and keeps its component solving. That is correct: a slow state is not
  faked. To make such components cheap, F4 steps slow states at their own fixed sub-rate.

**Gain.** An idle machine or parked vehicle costs about 0 physics and 0 network work, against 10.3 ms a frame today for
an A-class machine whose valves are centred. In a real work site most machines are idle at any instant. In the B fleet
bench, which works all 20 on schedules, the gain is whatever share is idle at a time.

**Accuracy and determinism.**
- Sleeping zeroes velocities under 0.05 m/s; that is today's rule.
- The dormant network is exact.
- Waking restores the exact stored pose and network state. Velocities are zero, the truth to within the sleep
  threshold, so there is no pop.
- Both decisions are functions of the state alone, so they are deterministic at any thread count.

**Risks.**
- A drive at balance on a load that creeps (a counterbalance valve leaking) must wake when the leak's motion passes the
  threshold. The still-time rule handles this, since the leak moves the joint.
- Very slow drifts below 0.05 m/s are frozen while asleep. That is the existing sleep contract.

**Experiment.** Scene A with every valve centred from 5 s:
- the island sleeps within 1 s, and its network components report dormant;
- a valve command at 8 s wakes it on that step;
- from 8 s to 18 s, joint positions are within 1 mm of an identical run where sleeping is disabled;
- the oil volume is conserved to 1e-12 relative throughout;
- the hash is identical at 1 and 10 threads.

**Files:** `crates/kn-physics/src/world/step.rs` (the sleep rule), `crates/kn-articulation/src/rest.rs`,
`crates/kn-net-core/src/network/component.rs` and `newton.rs` (the dormant flag), and `crates/kn-couple/src/port.rs`
(the port's line as a wake input).

#### F2. Fold what is locked: idle joints and sticking cargo become composite bodies while they hold

**What.** Fold the following into the link they hang from, as one composite rigid body. The composite's mass and
inertia come by the parallel-axis theorem; `BodyDesc::with_mass` and `World::set_mass` already do this for welded groups.

- **(a) Idle joints.** A joint whose rate has stayed under `ε` for `N` steps and which is held by one of:
  - its stop;
  - sticking joint friction;
  - a hydraulically locked actuator: its valve section centred and its counterbalance shut, as the network's answer
    shows;
  - a winch brake.

  This is Redon, Galoppo and Lin's adaptive articulated-body dynamics ("Adaptive dynamics of articulated bodies",
  *ACM TOG* 24(3), SIGGRAPH 2005), with a holding test in place of their acceleration metric.
- **(b) Sticking cargo.** A loose or lone body whose contacts with one link have stuck, with relative speed under `ε`
  and every friction impulse inside its cone with margin, for `N` steps. Its contacts become a temporary weld. This is
  a deterministic, velocity-level form of shock propagation's rest grouping:
  - Guendelman, Bridson and Fedkiw, "Nonconvex rigid bodies with stacking", *ACM TOG* 22(3), SIGGRAPH 2003;
  - Erleben, "Velocity-based shock propagation for multibody dynamics animation", *ACM TOG* 26(2), 2007.

**Unfold** at a step boundary when any of these holds:
- an input changes (a valve command, a brake release);
- the force the fold now carries leaves its holding set. Read that force from the composite's own acceleration by a
  short inverse-dynamics pass over the folded subtree:
  - a joint's needed torque passes its stop, friction or relief capacity;
  - a crate's needed friction passes `μ N`;
  - a crate's normal force goes negative;
- a new contact touches the folded part.

The unfolded joint starts at its exact stored `q` with `q̇ = 0`. The unfolded crate starts at its exact stored pose,
with the composite's rigid velocity at its own centre of mass. Neither moment shows a pop.

**Gain.**
- **B pickups:** 96 crates a rig go from about 400 contact points, plus their share of the packed solver, to one
  composite. That is the 7 ms a frame that scene H's size costs. Each rig's chassis link gains mass and inertia and
  loses about 288 rows.
- **A-class machines:** the outriggers, jacks and idle boom sections fold away. About 112 links become perhaps 15–30
  while a machine is working only one function. Valve schedules leave most functions idle at any moment.

**Accuracy.** Exact while the holding conditions hold: a held joint does not move, and a sticking crate does not slide.
The approximations are:
- the micro-motion inside the holding set is dropped (the oil column's 1–2 mm stiffness deflection under load, and a
  crate's contact jiggle);
- the unfold is detected one step late at most.

Motion still comes only from solver values: a composite is a solver body.

The member loads a folded joint carries stay readable, at 60 Hz, from the composite's statics. That is the same
inertia-relief readout scene I's frames use (decisions §18).

**Determinism.** The fold and unfold rules read only the state, so they are deterministic. Folding changes hashes; the
twin tests below are the accuracy proof.

**Risks.**
- **Fold flicker** at the edge of the friction cone. Use hysteresis: fold at 80 % of capacity, unfold at 100 %.
- **Loads during a fold.** A folded joint's member stress for breaking must still be checked. Breaking on a folded
  joint must unfold first.
- **Interaction with the packed solver** for lone bodies that are folded. They leave the packed set while folded.

**Experiment.** Twins, each run with folding on and off:
1. One B pickup rig driving a fixed 30 s course with braking:
   - the chassis path agrees within 1 cm;
   - crate positions relative to the bed agree within 2 cm;
   - a brake decel above `μ g` makes the crates slide on the same step ±1 against the hand value;
   - no energy gain at any fold or unfold (at most 1e-6 of kinetic energy).
2. Scene A with half its valves idle: boom-tip position within 1 mm, slung load within 5 mm over 20 s; the network's
   oil volume exact.
3. Measure the cost: B pickups' physics must fall by at least 3× with cargo folding.

**Files:** a new feature folder in `crates/kn-articulation` (`fold/`: composite, inverse dynamics, unfold),
`crates/kn-constraint/src/lone/*` (folded lone bodies), `crates/kn-physics/src/world/{edit,topology,step}.rs` (applied
at step boundaries), and `crates/kn-stress` (twin tests and a cargo-fold counter).

#### F3. Staggered reduced rates per cluster, with quasi-static chambers and exact promotion

**What.** A cluster is one island with the networks coupled to it. Clusters are independent between their phase
boundaries, so a cluster at a reduced rate is stepped as one unit.

**The schedule.**
- A cluster at **L1** steps once every 4 master ticks with `h = 4/240 s`. Its phase is `(cluster key mod 4)`, where the
  key is the lowest body ID in the cluster, a model-only quantity.
- A cluster at **L2** steps every 8 ticks.
- Load is flat across the four ticks of a frame: the `lod-mechanical.md` §7.1 rule.
- Each cluster's step runs as one task (K2a). Its networks step at its rate, in the same task.

**Promotion and merging.**
- A cluster's guard box is its bounds grown by `v_max · 8h₀ + 2 m`. When it meets a faster cluster's guard box, the
  slower cluster is promoted at once. It catches up by one exact step of length `(k_now − k_last) h₀`, then joins the
  faster rate (`lod-mechanical.md` §7.2).
- Two clusters at different phases that touch are merged at the step the faster one sees the contact, after the same
  catch-up.

**What changes at a rate switch, and the rule for each:**

| Quantity | At a rate switch | Rule |
| --- | --- | --- |
| Kept impulses | Scaled by `h_new / h_old` | Already done by `rescale_impulses` (`step.rs:75`) |
| Geometric-stiffness armature | It scales as `h²` (`stiff.rs:52-78`), and §17 rejected armature that changes during motion | Switch only when the armatured joints' kinetic energy `½ A q̇²` is under 1e-3 of the island's, or under 1 J. Otherwise wait, up to the dwell limit, then switch anyway and record the energy change in the ledger |
| Contact softness | The soft contact's frequency follows `min(30, 0.25/h)` | Accept the 0.8 mm (60 Hz) and 3.6 mm (30 Hz) settle at the switch distances above. Never jump 240 to 30 Hz directly |
| Fluid chambers | Stiff chambers need 240 Hz in the coupled scheme (§4) | At L1 and L2, a chamber's compliance is dropped: incompressible, the singular-perturbation limit (Kokotović, Khalil and O'Reilly, *Singular Perturbation Methods in Control*, Academic Press 1986; SIAM 1999). Conservation becomes exact flow balance |
| Series chains in networks | Hoses between quasi-static volumes, cable, fuse and switch runs | Such a chain carries one flow, so it collapses exactly to one element whose drop is the sum of its members' drops at that flow. The members' own states (a cable's heat, a fuse's I²t) still update from the shared flow |
| Electrical elements | — | Stay at the cluster's rate. Fuse and breaker trips land on the reduced step (±16.7 ms at L1), stated in the accuracy table |

The linear toy (`multirate.py` part 2) shows the reduction. The coupled scheme, a backward-Euler network with the port's
damping implicit in the joint, keeps a 200 kg lift's mean speed at the hand value (0.09994 m/s) at 240, 60 and 30 Hz.
The quasi-static model gives the same mean speed with one state fewer. The toy's valve is linear, so it cannot show
§4's nonlinear ringing at 60 Hz. The real test below must.

**Gain.** A cluster at L1 does one step's work a frame instead of four: about 4×, less the extra Newton iterations of a
longer step (assumed 1.3×), so about 3–3.5×. L2 doubles that.
- B fleet with 6 machines at L1 and 12 at L2: the work falls from 76 to 23 P-core ms a frame, after Part 1.
- With F1 and F2 on top: 20.

**Accuracy and determinism.**
- **Within tolerance at L1:** motion stays within the stated tolerances; joint positions within 1 % over 10 s of a
  full-rate twin.
- **What is lost:** sub-frame transients, such as pressure spikes and wheel hop above 7.5 Hz at L2.
- **Determinism:** rates and phases are functions of the state, the player anchor (a recorded input) and model keys.
  Clusters never read each other between phase boundaries, so results are bit-identical at 1 and N threads. LOD on and
  LOD off differ, as any model change does.
- **Visuals:** smooth through Hermite interpolation of solver states between a cluster's steps, in the renderer only.
  The physics never reads interpolated poses.

**Risks.**
- **Nonlinear valves and cavitation at 60 Hz with quasi-static chambers are unproven.** This is the crux experiment. If
  it fails, moving hydraulic machines stay at 240 Hz and get only F1 and F2. B fleet then needs Part 1 at its full
  estimate.
- **The armature switch condition** may delay demotion of a swinging slung load. Accept the delay; the dwell timers
  already exist.
- **Guard boxes on fast vehicles** grow large. A 30 m/s truck at L2 covers 8 m between steps, so its guard box is about
  10 m.

**Experiment.**
1. **Far-and-back twin** for an A machine and a B pickup. Run 240 Hz for 2 s, then L1 for 10 s, then L2 for 10 s, then
   back to L0; compare against the twin that stays at L0:
   - joint and body positions within 1 % (machine) and 0.5 m (pickup path);
   - oil volume exact to 1e-12 relative, and battery charge within 0.5 %;
   - an energy jump at each switch of at most 0.1 % of kinetic energy plus 1 J;
   - every switch logged in the energy ledger;
   - bit-identical at 1 and 10 threads.
2. **The crux.** Scene E's rigs at L1 with quasi-static chambers, against 240 Hz with compliant chambers:
   - actuator strokes within 1 % over 10 s;
   - no unconverged solve;
   - every relief and counterbalance event on the same 60 Hz step as the 240 Hz twin, ±1.
3. **Bench.** `stress b-fleet --lod <anchor>` and `stress b-pickups --lod <anchor>` with the camera anchor at a corner
   of the layout: B fleet's frame at no more than 6 ms average and 9 ms worst after Part 1.

**Files:**
- `crates/kn-physics/src/world/step.rs`: a step per cluster at its rate and phase, catch-up and guard promotion;
- `crates/kn-stress/src/stage.rs:73`: the coupled step per cluster, with sense, solve, drive, physics, settle and
  commit in one task;
- `crates/kn-net-fluid`: a quasi-static volume mode;
- `crates/kn-net-core`: series-chain collapse at the component level;
- a new `kn-lod-core` and `kn-lod-mech` (`lod.md` §7.1) for the tier state, keys and hysteresis.

#### F4. Slow states on their own clock, so a near-dormant network stays cheap

**What.** Thermal nodes, battery charge, wear and fatigue counters evolve on seconds-to-hours time constants. A
component that is otherwise at its fixed point (F1b) should step those states at a fixed sub-rate, such as 4 Hz, phased
by key. Each step uses an exact discrete integrator: zero-order hold for linear relaxations (Franklin, Powell and
Workman, *Digital Control of Dynamic Systems*, 3rd ed., 1998, §4.3, already cited in decision §17), with the integral
quantity (charge, heat) accumulated exactly from the held flow.

The component wakes to full rate when a slow state crosses an event threshold that a faster rate would see: a fuse's
I²t nearing its melt, or a battery's terminal voltage nearing a relay's drop-out.

**Gain.** A parked machine with a parasitic drain does about 1/60 of today's network work.

**Accuracy.** Conserved quantities stay exact. Event times are quantised to the sub-rate until the threshold guard
wakes the component.

**Experiment.** A parked truck with a 50 mA drain for 1 game hour. The state of charge must agree with a 240 Hz twin
within 0.5 %, and the relay must drop out at the same step ±1 after the guard wakes the component.

**Files:** `crates/kn-net-core/src/network/component.rs` and the stateful elements in `kn-net-dc` and `kn-net-heat`.

#### F5. The budget manager calibrated from the bench

`lod.md` §3.3's deterministic work units are right; wall-clock-adaptive LOD would break determinism. Calibrate the work
units of each tier from `stress` runs, as P-core ms of work, not from the design table. Promote and demote by priority
until the work fits about 31 P-core ms a frame, as §2.1 above computes. Keep a hard rule: **no full-detail cluster may
have a frame chain over 5 ms.** A cluster whose own chain exceeds that runs at L0 only if pinned (the player is in it),
and the overlay says why.

**Experiment.** `stress b-pickups --lod <anchor>` with the anchor moving along the rows. Frame time must stay under 6 ms
average and 9 ms worst, with no frame over 16.7 ms on a transition, and the same LOD transitions on the same steps at 1
and 10 threads.

#### F6. Not needed for B and F: lumped trees and statistical traffic

`lod-mechanical.md`'s `ReducedTree` and `lod-systems.md`'s statistical tier serve the 1,000-vehicle town of plan §3.1.
The stress gate's B and F scenes never put a vehicle beyond about 200 m, so F1–F5 carry the fleet scenes. Build those
tiers against the L1–L5 scenes of `lod.md` §5, after the gate.

### 2.4 Crossing levels without pops or energy errors

| Transition | State carried | What could pop | Rule |
| --- | --- | --- | --- |
| Awake to asleep (F1a) | Exact pose, `q`; velocities zeroed under 0.05 m/s | Nothing visible | Existing rule; now also for driven islands at balance |
| Network active to dormant (F1b) | Bit-identical answer | Nothing | Skip only at a verified fixed point with identical inputs |
| Joint or cargo fold and unfold (F2) | Exact `q` and pose; composite velocity at the part's centre | A crate's micro-jiggle stops | Hysteresis at 80 / 100 % of the holding capacity; unfold one step early on any input change |
| 240 to 60 to 30 Hz (F3) | Exact state; impulses rescaled | Contact settle of 0.8 / 3.6 mm; armature energy | Switch at a distance where the settle is under 0.1 pixel; one tier per dwell; armature switch only when slow |
| Compliant to quasi-static chambers (F3) | Oil held is exact; the pressure is re-solved from the flow balance | A pressure step equal to the compressed oil's `p V / β` | Switch only with valves steady (no command change in the dwell); the energy ledger records the dropped elastic energy, about `p² V / (2β)`: 0.5 J at 100 bar in 0.15 L |
| Promotion on approach (F3) | Exact catch-up step of `Δk h₀` | None if promoted before contact | Guard box `v_max · 8h₀ + 2 m`; synchronous promotion |

Every transition writes the cluster's energy and conserved quantities before and after to the ledger that
`lod.md` §1 asks for. The twin tests above assert on those entries.

### 2.5 Determinism, in one place

- The tier, rate, phase, fold state, dormant flag and slow-clock phase are each a function of the simulation state, the
  recorded player anchor and model keys. No wall clock, thread count or `HashMap` order enters.
- A cluster is a unit of work that reads no other cluster between its phase boundaries. Its results therefore do not
  depend on the thread count, as islands already do not (`crates/kn-constraint/src/part.rs:1-9`).
- Off-thread preparation, if any tier needs it (Kron blocks, frames), uses the existing deterministic take-up tick of
  `crates/kn-stress/src/scenes/vehicle/groups.rs`.
- The hash tests run each LOD scene at 1 and 10 threads, plus a save and restore round trip mid-run.

---

## Appendix A: the prototypes and their results

Run with `env -u HOME nice -n 10 python3 <file>` in `kernels-and-fleets/`; each takes under a second.

**`walks.py`: link visits per contact row, today against K1 and K4.** It calibrates on scene I's measured biased sweep,
giving 8.2 ns a visit with 2 points a wheel and 4.1 ns with 4. That predicts the biased sweep at:

| Scheme | Today's records | Compact records |
| --- | --- | --- |
| K1(a), single-source push | 1.59 ms | 0.63 ms |
| K1(a) + (b), batching | 0.26 ms (2 points), 0.13 ms (4 points) | 0.11 ms (2 points), 0.05 ms (4 points) |

Re-rooting halves those again. The prediction leaves out the per-row arithmetic (about 0.1 ms a sweep) and the warm start.

**`schedule.py`: greedy P/E scheduling of one step.** Today's cut of B fleet gives 12.8 ms a step at an E core speed of
0.4, against a measured 56 ms a frame, which is 14 ms a step. Other cuts of the same work give 12.3–14.7 ms; the lower
bound, total work over capacity, is 7.7 ms. For a mix with one 6 ms island, starting the longest task first takes the
step from 21.2 to 12.3 ms.

**`fleet_lod.py`: frame budgets for B fleet, B pickups and F with LOD.** The tables are in §2.1.

**`multirate.py`: what a lower rate does.**
1. A 1 t body's resting overlap is 0.276 mm at 240 and 120 Hz, 1.102 mm at 60 Hz and 3.873 mm at 30 Hz. Switching
   from 240 Hz moves it by up to 0.83 mm (to 60 Hz) or 4.09 mm (to 30 Hz), slowly, with no speed spike. Holding the
   contact frequency at the 30 Hz rate's cap at both rates cuts the switch to 0.10 mm, but softens full detail. It is
   not recommended.
2. A hydraulic lift in the coupled scheme keeps its mean speed at the hand value, 0.09994 m/s, at 240, 60 and 30 Hz,
   and so does the quasi-static model. The start-up pressure peak differs (25.5, 15.6 and 12.9 bar) because the
   transient is not resolved at the lower rates.

## Appendix B: what to measure next, cheaply, before building

1. **Busy CPU, not process CPU.** Add a per-task CPU time to the bench's split. The process CPU counts rayon's
   spinning, so 8.3 cores for C cannot be read as work.
2. **The split for B pickups.** Its physics, networks, coupling and control times are not in decisions §22; run
   `stress b-pickups 1 10 0 10` and record `split_ms`.
3. **Counters:**
   - Runge-Kutta microsteps a tree;
   - substeps a step and the island that caused them;
   - rows a manifold run;
   - mean row depth;
   - islands kept awake by drives alone.

   All of them come from `probe --features profile`.
4. **P and E residency** under `powermetrics` during A, G and I (K3c).

## References

**Multibody dynamics**
- Featherstone, R. *Rigid Body Dynamics Algorithms*. Springer, 2008.
- Mirtich, B. *Impulse-based Dynamic Simulation of Rigid Body Systems*. PhD thesis, UC Berkeley, 1996.
- Kreutz-Delgado, K., Jain, A., Rodriguez, G. "Recursive formulation of operational space control". *International
  Journal of Robotics Research* 11(4), 1992.
- Chang, K.-S., Khatib, O. "Operational space dynamics: efficient algorithms for modeling and control of branching
  mechanisms". *IEEE ICRA*, 2000.
- Wensing, P. M., Featherstone, R., Orin, D. E. "A reduced-order recursive algorithm for the computation of the
  operational-space inertia matrix". *IEEE ICRA*, 2012.
- Redon, S., Galoppo, N., Lin, M. C. "Adaptive dynamics of articulated bodies". *ACM Transactions on Graphics* 24(3),
  SIGGRAPH 2005.
- Guendelman, E., Bridson, R., Fedkiw, R. "Nonconvex rigid bodies with stacking". *ACM Transactions on Graphics*
  22(3), SIGGRAPH 2003.
- Erleben, K. "Velocity-based shock propagation for multibody dynamics animation". *ACM Transactions on Graphics*
  26(2), 2007.
- Andrews, S., Teichmann, M., Kry, P. G. "Geometric stiffness for real-time constrained multibody dynamics". *Computer
  Graphics Forum* 36(2), 2017.

**Contact solving and open-source engines** (ideas only; all permissively licensed)
- Catto, E. "Solver2D" and "SIMD Matters". Box2D blog, 2024. Box2D v3 is MIT-licensed.
- Jolt Physics (MIT): the body-pair cache and the large-island splitter.
- MuJoCo and MJX (Apache-2.0): batched evaluation of identical models.

**Numerical methods and scheduling**
- Kokotović, P., Khalil, H. K., O'Reilly, J. *Singular Perturbation Methods in Control: Analysis and Design*. Academic
  Press, 1986; SIAM Classics, 1999.
- Gear, C. W., Wells, D. R. "Multirate linear multistep methods". *BIT* 24, 1984.
- Franklin, G. F., Powell, J. D., Workman, M. *Digital Control of Dynamic Systems*, 3rd ed. Addison-Wesley, 1998.
- Davis, T. A., Palamadai Natarajan, E. "Algorithm 907: KLU, a direct sparse solver for circuit simulation problems".
  *ACM Transactions on Mathematical Software* 37(3), 2010.
- Sleator, D. D., Tarjan, R. E. "A data structure for dynamic trees". *Journal of Computer and System Sciences* 26(3),
  1983.
- Graham, R. L. "Bounds on multiprocessing timing anomalies". *SIAM Journal on Applied Mathematics* 17(2), 1969.
- Blumofe, R. D., Leiserson, C. E. "Scheduling multithreaded computations by work stealing". *Journal of the ACM* 46(5),
  1999.

**Hardware**
- Apple. "Apple Silicon CPU Optimization Guide", 2024: quality-of-service classes and P/E core placement.
