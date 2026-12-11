# One huge island: where a 10× can come from

Research only. No product code was written and no build was run. Sources read: `docs/decisions.md` §1–§22,
`docs/PLAN.md` §17, `crates/kn-stress` (scenes A, G, I), and the solver itself (`kn-constraint/src/{substep,solve,rows,block}.rs`,
`block/branch.rs`, `kn-articulation/src/{sparse,response,rk4,stiff,tree}.rs`, `kn-physics/src/world/{step,topology}.rs`).
The two prototypes are in `one-huge-island/` beside this file. Each runs in under a minute on the system Python with numpy.

## Verdict

**The single best bet is to stop paying a tree's depth for every row.** Gauss-Seidel would instead be batched by
small subtree, through each link's apparent inverse inertia Ω. Ω is computed for every link in one O(n) outward pass. Row masses
then cost O(1) instead of a walk to the root. Consecutive rows on one small subtree (a wagon and its four wheels) are
solved locally against their exact coupled block. They pay one read and one push at the subtree's handle instead of
one per row.

- **It is exact.** It is the same Gauss-Seidel in the same order, with the same answer to rounding. It stays serial
  inside the island, so 1 thread and N threads agree bit for bit as today, and no accuracy proof is needed beyond
  rounding.
- **Gain on scene I.** In the operation-count model fitted to round 6/7's profile, it cuts scene I's sweep work 9 to
  17 times and its prepare 50 to 90 times. Together with re-rooting the train at its middle, a substep falls from
  about 11.3 ms to about 1.5–2 ms (5–8×).
- **Second step for I.** Combined with per-island substep counts (rank 3: the train itself does not need the 2 to
  2.5 substeps a step it runs), I's physics should drop from 112.6 ms to about 6–8 ms a frame, 15–20×.
- **Confidence: high** that it is exact and that the work falls as counted (prototype 1 checks the recursion to
  1e-13 and the batching to 3e-16). **Medium** on the wall-clock numbers, which rest on a cost per link visit
  inferred from the profile.
- **Scene G** needs a different fix with the same root cause, rank 2: its welded arms are 0-DOF links simulated as a
  mechanism. Collapsing fixed-joint subtrees into composite bodies should take G from about 24 ms to about 2–4 ms.
- **Scene A's physics** has no 10× in it from solver algorithms: expect 1.5–3×. Scene I cannot meet its 8 ms frame on
  physics alone either: its networks (E ×16, C ×2) are about 30 ms of its frame.

## The measured problem, restated as operation counts

The general solver's cost per pass is **Σ over rows of (path length to the tree's root)**. This follows from the pending-impulse
scheme in `kn-articulation/src/sparse.rs`:
- a read (`velocity_at` → `pending_at`) collects the path, then walks it outward;
- a push (`push_impulse`) runs `span` (mark, collect, sort), the inward pass, and the pending add;
- a row mass (`row_mass`) runs `span`, then `respond` inward and outward.

**Scene I.** 72 chassis are chained by ball joints, each graft hanging a wagon's tree under the one in front
(`scenes/vehicle/train.rs`), so the wagon at place w sits at depth w.
- There are 288 wheels, about 2 contact points each (a cylinder's side segment against the ground), and 3 rows a
  point: about 1,728 rows on one tree, with mean depth about 37 and at most 73.
- The model gives 324,000 link visits a sweep and 194,000 a prepare.
- Against round 6/7's 3.7 ms a sweep and 3.3 ms a prepare, that is about 11 ns and 17 ns a link visit. That is
  plausible for 6-D `f64` spatial math through `Option` and bounds checks. The model fits the profile.

**Scene G.** It is one tree of 1,941 links rooted on the fixed base, and **every joint is `JointKind::Fixed`**: 0 DOF
(`scenes/collapse.rs`, `world/topology.rs`).
- Before the cascade, the whole tree has no degrees of freedom. Yet each substep runs four Runge-Kutta stages of the
  articulated-body algorithm over all 1,941 links (free motion 0.35 ms a substep).
- During the cascade, each broken-off arm is a chain of up to 23 fixed links with a free root: a rigid body
  simulated as a 24-link mechanism, whose contact rows walk up to 23 links.
- The world splits into 8 to 32 substeps for the fastest body in it (`substeps_needed` is global), and #60 spins
  pieces up.

**Scene A.** After round 7 it has 112 bodies, and its physics is 3.4 ms of a 10.3 ms frame. A substep is free motion 0.19,
prepare 0.10, biased sweep 0.11 and relaxing sweep 0.06 ms, at 1.4 substeps a 240 Hz step. That adds up to about 0.64 ms a
step against 0.85 measured, so about 0.2 ms a step is per-step overhead (broad and narrow phase, islands, loads,
sleep), paid four times a frame.

## Ranked approaches

Gains are for the physics, ×1, against round 7's figures. "Exact" means the same mathematical answer, with only rounding differing.

| Rank | Approach | I | G | A (physics) | Exact? | Parallel? | Confidence |
|---|---|---|---|---|---|---|---|
| 1 | Subtree-batched Gauss-Seidel through Ω, Ω row masses, centroid root | 5–8× a substep | 1.2–2× | 1.2–1.5× | yes | no (as today) | high |
| 2 | Weld groups (fixed-joint subtrees) as composite bodies | – | 6–12× | small | yes (dynamics) | yes (lone solver) | high (mechanism), medium (number) |
| 3 | Substeps per island, cyclic coordinates exempt, #60 fixed | 2–2.5× (if the hypothesis holds) | 1.8× | up to 1.4× | no (fewer splits) | yes | medium |
| 4 | Cut long trees at joints into bounded subtrees, coloured parallel contact sweeps, sparse exact cut-joint block | 3–8× more on 10 cores | – | – | no (block GS; needs 2 sweeps) | yes, bit for bit | medium |
| 5 | Kernels per joint type, links in structure-of-arrays, 2-lane SIMD without FMA | 1.5–2× | 1.3× | 1.5–2× | yes (rounding) | – | medium |
| 6 | Per-step overhead at 240 Hz: collision and islands once a frame where valid | – | – | ~1.2× | no | – | medium-low |
| 7 | Hierarchical handles (O(log n) a row on deep trees) | later | – | – | yes | no | low priority |

Below rank 7 are the candidates the brief named that this study rejects or finds dominated, with reasons.

---

### 1. Subtree-batched Gauss-Seidel through the apparent inverse inertia (the best bet)

**The idea.** For every link i, the *apparent inverse inertia* is Ω_i = J_i M⁻¹ J_iᵀ: the 6×6 map from a spatial
impulse on link i to link i's own velocity change, in the whole tree. It satisfies an outward recursion over the
articulated-body quantities the substep already has (`u`, `dinv`, `s`, shifts):

    Ω_root = (Iᴬ_root)⁻¹                                   (free root; 0 for a root on the world)
    Ω_i    = Q_i X Ω_parent Xᵀ Q_iᵀ + S_i D_i⁻¹ S_iᵀ,          Q_i = 1 − S_i D_i⁻¹ U_iᵀ

The cross term between two links a and b hanging under one handle h is Ω_ab = Q_a X Ω_h Xᵀ Q_bᵀ. It follows from
the impulse form of the articulated-body algorithm (Mirtich 1996, ch. 4; Featherstone 2008, ch. 7). It is also the
diagonal of the operational-space inverse inertia, which has known recursive forms (Kreutz-Delgado, Jain and
Rodriguez 1992; Chang and Khatib 2000; Wensing, Featherstone and Orin 2012).

Three uses follow, each exact:

1. **Row masses in O(1).**
   - A contact row on link a against a static body, or against another tree, has K = jᵀ Ω_a j (plus the other
     side's term). One outward pass over the tree replaces the walk to the root each row's mass now takes.
   - A joint-space row on joint i gets its mass from D_i⁻¹ and Ω_parent in closed form.
   - Rows with both sides in one tree keep today's `row_mass`.
2. **Batched sweeps.**
   - The rows are grouped into **clusters**: maximal runs of consecutive rows whose links all lie in one small
     subtree (at most K links, say 8) under a handle link h. The grouping depends only on topology.
   - A cluster pays one read at h, `pending_at(h)` (O(depth)), plus a local outward pass. Its rows are then solved
     by projected Gauss-Seidel on their own exact block W_gg, built from the Ω terms once a substep. Every update
     inside the cluster is exact because nothing outside it moves in between.
   - The summed sources go to the tree's pending sums in one `push_impulse` (O(depth + K)). By linearity, the
     pending sums afterwards equal those of row-by-row pushes.
3. **A centroid root.** The tree is re-rooted at the link that minimises the sum of rows' depths (in practice the
   middle of a chain). For a 72-wagon chain that halves the mean depth.

**Expected speedup** (prototype 1, `p1_handles.py`, scene I's layout):

| | Sweep (link visits) | Prepare (link visits) |
|---|---|---|
| Today (root at the front) | 324,000 | 194,400 |
| Batched by wagon, root at the front | 25,812 (12.6×) | 2,088 from Ω (93×) |
| Batched by wagon, root in the middle | 19,512 (16.6× against today) | 2,088 (93×) |

- At the inferred 11–17 ns a visit, a sweep falls from 3.7 to about 0.2–0.3 ms and the prepare from 3.3 to under
  0.1 ms. The Ω pass itself is about 1,000 flops a link: about 0.1 ms for 360 links.
- The substep then is about 0.1 + 0.25 + 0.25 + 0.38 (free motion) + 0.7 (rows, positions, projection, momenta) ≈
  1.7 ms, against 11.3. That is **5–8×** on I's physics. Free motion and the fixed part of the substep become the next costs.
- **G:** rows on the 0-DOF mast cost a walk today for an answer of zero; Ω is zero there and the rows are free.
  Expect 1.2–2× before rank 2, which supersedes it.
- **A:** prepare 0.10 → about 0.02 ms, and the sweeps about halved: 1.2–1.5× on physics.

**Accuracy and determinism.** This is the same Gauss-Seidel in the same order, so the answer is the same to
rounding (prototype 1: batched against row-by-row, 3.4e-16 relative). The island stays serial, so 1 thread and
N threads agree as today. The hashes change once, for rounding and for re-rooting.

**Risks.**
- Rows whose two sides are on one tree in different clusters (self-contacts, #43), and loop rows, stay row by row.
- A cluster must not straddle the exact joint blocks: blocks still run after the contacts, as now.
- Ω must use the same `dinv` (armature included) as the pending passes, or masses and responses disagree.
- Re-rooting moves which link holds the free root, so readouts that assume link 0 is the first body need care.
- The order of rows may need to be by tree, then cluster. Contacts are ordered by body pair today, which already
  keeps a wagon's wheels together.

**Experiment and acceptance.**
1. In `kn-articulation/src/sparse.rs`, or a new `handles.rs`: `Tree::omegas()` (one outward pass),
   `Tree::read_handle(h)`, and a multi-source push (exists).
   - Test: Ω_i against `respond` for every link of scene A's and I's trees, to 1e-12 relative.
   - Test: Ω masses against `row_mass` for every row, to 1e-12.
2. In `kn-constraint/src/solve.rs`: `prepare_row` from Ω; `sweep` gains the cluster path. In
   `kn-constraint/src/rows.rs`: cluster boundaries.
   - Test: from one saved state of scene I, one batched substep against one unbatched, with every λ within 1e-10
     relative and every velocity within 1e-12 m/s.
   - Test: I's 240 steps within 1e-6 m of the unbatched run.
   - Test: every hash identical on 1 and 10 threads.
3. In `kn-physics/src/world/topology.rs`: choose the root by the weighted centroid when trees are built and re-split.
   Test: mean row depth in I is about halved; the box hashes are unchanged (lone bodies are untouched).
4. Acceptance: `probe --features profile` on I ×1 shows prepare ≤ 0.3 ms and each sweep ≤ 0.6 ms a substep.

**Sources.**
- B. Mirtich, *Impulse-based Dynamic Simulation of Rigid Body Systems*, PhD thesis, UC Berkeley, 1996, ch. 4.
- R. Featherstone, *Rigid Body Dynamics Algorithms*, Springer, 2008, ch. 7.
- K. Kreutz-Delgado, A. Jain and G. Rodriguez, "Recursive formulation of operational space control", *IJRR* 11(4), 1992.
- K.-S. Chang and O. Khatib, "Operational space dynamics: efficient algorithms for modeling and control of branching
  mechanisms", *ICRA* 2000.
- P. Wensing, R. Featherstone and D. Orin, "A reduced-order recursive algorithm for the computation of the
  operational-space inertia matrix", *ICRA* 2012.

---

### 2. Weld groups as composite bodies, their loads by inverse dynamics (G's fix)

**The idea.** A subtree joined by fixed joints moves as one rigid body: in reduced coordinates it has exactly zero
internal degrees of freedom. So union-find over fixed joints merges each such group into one body, with summed mass
and composite inertia (`BodyDesc::with_mass`, §18) and a compound collision shape.

The welds' loads come from the group's motion:
- **A tree of welds** (G's arms and mast) is statically determinate. One backward pass of Newton–Euler inverse
  dynamics gives every weld exactly what the reduced-coordinate tree's transmitted forces give: subtree gravity,
  applied loads, inertial loads `m (a − g)` with the gyroscopic term, and the contact impulses on each member,
  attributed through the compound's sub-shape index that the narrow phase already keeps.
- **A weld graph with loops** (I's plates) uses the `kn-structure` frame, as scene I does now.

A break splits the group, as I's re-split does (0.08 ms). A group welded to the world is static.

**Expected speedup for G.**
- The 1,941-link mast becomes one static compound. Its free motion (0.35 ms a substep), and its rows' walks for a
  zero response, go.
- Each broken-off arm becomes a **lone body**, which the packed solver takes: graph-coloured, four lanes wide,
  parallel, bit for bit. That solver handles scene H's 10,000 boxes in about 0.46 ms a substep, and G has at most
  about 2,000 pieces.
- Per substep: 1.54 ms → about 0.1–0.2 ms, plus about 0.2 ms a step for the weld backward pass (1,940 welds).
- At 7.2 substeps that is about 1.5–2.5 ms a frame; at 4 substeps (rank 3), about 1–2 ms; plus broad and narrow
  phase, not separately measured.
- **Overall, G goes from 24 ms to about 2–4 ms (6–12×).** The worst frames, which are the cascade's bursts, fall by a
  similar factor.

**Accuracy and determinism.**
- The dynamics are identical in exact arithmetic: a fixed-joint subtree in reduced coordinates is a rigid body.
- The weld loads are the same quantities, computed by a different pass. They need the per-member attribution of
  contact impulses to match.
- Determinism: union-find in index order, a fixed root per group, and a packed solver that is already bit-identical
  across threads.

**Risks.**
- Break timing in G depends on loads read once a step rather than through the substeps. G's welds are read where the
  solver's joint load passes ultimate; keep the "sharp load" rule of §20.
- The cantilever hand values (§1: 34.180098 MPa at the root, 3618.1635 N of shear) must still come out exactly.
- Compound narrow phase against 1,941 sub-shapes needs parry's compound BVH, which it has.

**Experiment and acceptance.**
- Files: `kn-physics/src/world/topology.rs` (merge on `join`, split on break), `world/edit.rs`, `world/readout.rs`
  (the weld backward pass), and the break path in `world/step.rs` (`break_members`).
- Tests:
  - §1's cantilever root stress and shear, unchanged to 1e-9 relative.
  - A welded L-bracket in free fall carries no load.
  - G's broken-weld count against time over 6 s stays within ±10 % of today's at every second.
  - G's energy stays within its present tolerance.
  - Hashes agree on 1 and 10 threads.
- Acceptance: G ×1 at ≤ 6 ms a frame, its worst frame ≤ 33 ms.

**Sources.**
- R. Featherstone, *RBDA*, 2008, ch. 5 (recursive Newton–Euler inverse dynamics).
- J. Y. S. Luh, M. W. Walker and R. P. C. Paul, "On-line computational scheme for mechanical manipulators", *ASME J.
  Dyn. Sys. Meas. Control* 102, 1980.
- MSC Nastran inertia relief, as already cited in §18.
- For the lone-body path: E. Catto, "Solver2D" (2024) and Box2D v3's graph colouring (MIT, `constraint_graph.c`),
  already the packed solver's basis.

---

### 3. Substeps per island, cyclic coordinates exempt, and #60

**The idea.** `World::substeps_needed` takes the fastest joint or body anywhere in the world and splits *every*
island's step by it (`MAX_TURN` 0.25 rad a substep). In `rk4.rs`, `step_length` likewise shortens a tree's
Runge-Kutta steps for its fastest joint (0.05 rad a step).

Three changes:
1. **Per island.** Each island takes the substep count its own trees need, running its own substep loop inside its
   task. Islands share no rows within a step: the speculative contact margin already joins anything that could touch.
   The count is a function of the island's state, so the result does not depend on thread count.
2. **Cyclic coordinates.**
   - A hinge whose child subtree is axisymmetric about the hinge axis, in mass and in collision shape, has an angle
     that appears in neither the mass matrix nor any contact's geometry: an ignorable, cyclic coordinate (Goldstein,
     *Classical Mechanics*, 3rd ed., ch. 2). Wheels, drums, sheaves, pump and motor shafts are such hinges.
   - Turning fast through such an angle needs neither substeps nor Runge-Kutta microsteps. Exempt such joints from both
     rules, with a flag computed once at topology. The flag drops when an off-axis part is welded on.
3. **#60.** A fast oblique strike gains energy (2.3 kJ → 7.3 kJ), and that alone puts G at 28 substeps. Reduce it to
   a test first, per the project's rule. A likely suspect: the biased push-out combined with friction anchored at
   the step's start normal on a fast-turning body.
   - Free bodies not in contact also need no split for rotation. A lone body's rotation is integrated by Runge-Kutta
     with Munthe-Kaas corrections already.

**Expected speedup.**
- **G:** 7.2 → about 4 substeps a step for the main island, 1.8×. Only the spinning piece's island runs 28.
- **I:** it runs 2 to 2.5 substeps a 240 Hz step (112.6 ms of physics ÷ 11.3–14.3 ms a substep ÷ 4 steps), yet the
  train accelerates at about 0.05 m/s² and its wheels turn under 1 rad/s. **Hypothesis:** the split comes from
  elsewhere in the world. Candidates are scene E's 16 rigs carried in it (pump and motor shafts at 1,500 rpm turn
  0.65 rad in 1/240 s), or #59's spiking rims. If so, per-island counts give the train one substep a step: **2–2.5×**.
- **A:** 1.4 → about 1.0 substeps a step, if its split comes from winch motors or drums behind its 30:1 gearboxes:
  up to 1.4×. A's free motion (its largest phase) also loses its Runge-Kutta microsteps for those shafts.

**Accuracy and determinism.**
- Fewer splits change results. The tolerance tests must pass:
  - §17's 50-link chain energy;
  - `a_light_chain_holds_a_heavy_load`;
  - `a_slung_load_holds_at_the_set_substeps`;
  - the 500 rad/s shaft beside another (§3).
- Per-island counts are deterministic by construction.
- The lone packed solver "runs all its substeps in one broadcast". It needs per-island counts too, or lone islands
  keep the world's count, which is safe but gains less.

**Risks.**
- Two islands that meet mid-step at different counts. The speculative margin must make them one island at the
  step's start; test it with two bodies closing at 100 m/s (the real-range cap).
- The cyclic flag on a wheel whose tyre will later get a brush model with tread geometry: still axisymmetric. A
  gear is not, but gears mesh through couplings, not contacts.

**Experiment and acceptance.**
1. **Experiment 0 (cheap; do it first).** Log, every step of I and G, the substep count and the tree, link and rate
   that set it. That confirms or kills the I hypothesis in one probe run.
2. Files:
   - `kn-physics/src/world/step.rs` (`substeps_needed` per island, `general_substeps` per island);
   - `kn-constraint/src/substep.rs` (the loop moves into the island's task);
   - `kn-constraint/src/lone/substep.rs`;
   - `kn-articulation/src/rk4.rs` (`step_length` skips cyclic joints);
   - `kn-articulation/src/joint.rs` (the flag).
3. Acceptance:
   - G's main island at 4 substeps through the cascade.
   - A test where an oblique 17 m/s strike gains no energy (#60).
   - I's train at one substep a step, if experiment 0 points there.
   - Every hash agrees on 1 and 10 threads.

**Sources.**
- M. Macklin, K. Storey, M. Lu, P. Terdiman, N. Chentanez, S. Jeschke and M. Müller, "Small steps in physics
  simulation", *SCA* 2019 (substeps against iterations).
- H. Goldstein, C. Poole and J. Safko, *Classical Mechanics*, 3rd ed., 2002, ch. 2 (cyclic coordinates).
- E. Hairer, C. Lubich and G. Wanner, *Geometric Numerical Integration*, 2nd ed., Springer, 2006 (multirate and
  Lie-group integration).

---

### 4. Cut long trees into bounded subtrees, contacts in parallel by colour, the cut joints in one sparse exact block

**The idea.** One tree's rows are one Gauss-Seidel sequence (round 6). Parallelism inside a single machine therefore needs
more than one tree, and that is a modelling choice made at topology time.

1. **Cut joints.** A tree deeper than D (say 8–16 links), or a chain of heavy bodies like the train, is cut at
   joints chosen by the model (topology and mass, never by timing) into subtrees joined by loop joints. For I the
   cut points are the ball hitches: 72 trees of 5 links.
2. **Coloured contact sweeps.**
   - Contact rows on different trees never read each other's velocities, so rows are coloured so that no colour has
     two rows on one tree.
   - The colours are solved in order, each in parallel on the pool. The colour order *is* the serial order, so the
     result is bit-identical at any thread count. This is Box2D v3's scheme (Catto 2024), with trees in place of bodies.
   - Rows on one tree keep their relative order. For I, every ground contact is on one wagon, so all 1,728 rows fall
     into very few colours.
3. **The cut joints in one exact block** (213 ball rows for I), solved by a **sparse** LDLᵀ in leaf-first order of
   the block's own graph. That graph is a chain for a train, a tree in general, and has small fill with loops. The
   cost is O(blocks), not the dense O(m³) the present `dense.rs` solve would take.

**Expected speedup for I, on top of rank 1.**
- Rows now cost O(1–2 links): about 1,728 × 4 × 2 ≈ 14,000 link visits a sweep, spread over 10 cores.
- Free motion runs per wagon in parallel: 0.38 ms → about 0.05 ms.
- The cut block takes tens of microseconds.
- I's substep ≈ 0.5 ms (two sweeps; see accuracy below), about 3× below rank 1's.
- **It is the route to ×2–×8 scaling inside one machine.** Rank 1 stays serial.

**Accuracy (prototype 2, `p2_cut_train.py`).** The prototype is a planar train of 12 wagons on wavy ground, pulled at 60 kN,
5 m/s, 240 Hz, one velocity solve a step, each method warm-started from its own last impulses. Its one-step velocity
error is in the mass norm, as a share of the reference's velocity change.

| Method | Drift from converged R over 3 s: y (mm) / pitch (mrad) | One-step velocity error: mean / p99 |
|---|---|---|
| T: today, hitches exact inside every row, 1 sweep | 0.15 / 0.05–0.06 | 0.08–0.12 % / 1.5–1.9 % |
| C1: cut, 1 sweep then the exact hitch block | 0.44–0.94 / 0.12–0.29 | 0.17–0.22 % / 3.3–6.5 % |
| C2: cut, 2 sweeps | 0.22–0.29 / 0.05–0.09 | 0.11–0.15 % / 2.4–3.7 % |
| RC: cut, iterated to convergence | ≤ 0.003 / ≤ 0.001 | 0 |

The ranges cover the even train (10.9 t a wagon) and an uneven one (2 to 30 t).

- Cutting with one sweep is about **2× less accurate** a step than today.
- **Two sweeps restore today's accuracy class**, and still cost far less than today's one.
- Both converge to the same motion (RC against R).
- Cut-joint drift is held by the projection pass, as it holds every loop joint today.

**Risks.**
- A cut joint under heavy pull needs the loop armature of §18 (design force from weight shares), or its links swing.
  The hitch's pull is horizontal and its links are heavy, so the armature is small.
- Round 2 rejected cutting **ropes** into trees for loop growth. Ropes are now `kn-rope` spans, and the train's cut
  block is a chain, which a sparse solve handles in O(n).
- The "exact within each tree" property weakens to block Gauss-Seidel across cuts. That needs the accuracy test
  below, as §22 required of branch blocks.

**Experiment and acceptance.**
- Files:
  - `kn-physics/src/world/topology.rs` (cut policy);
  - `kn-constraint/src/block.rs` and a new `block/sparse.rs` (tree-ordered LDLᵀ for one block);
  - `kn-constraint/src/part/split.rs` (colour rows by tree);
  - `kn-constraint/src/solve.rs` (parallel colours, a second sweep where a tree was cut).
- Tests:
  - The prototype's case in 3-D (`tests/branches.rs` style): a 12-wagon train cut against uncut, positions within
    1 mm and pitch within 0.5 mrad over 3 s, at 1, 2 and 4 substeps.
  - Hashes equal at 1, 2 and 10 threads.
  - I ×8 physics scaling ×8/×1 ≤ 8.5.

**Sources.**
- E. Catto, "Solver2D" (2024) and Box2D v3 (MIT): graph colouring and determinism.
- J. Peiret, S. Andrews, J. Kövecses, P. Kry and M. Teichmann, "Schur complement-based substructuring of stiff
  multibody systems with contact", *ACM TOG* 38(5), 2019.
- R. Mukherjee and K. Anderson, *Nonlinear Dynamics* 48, 2007 (already cited in §21).
- D. Baraff, "Linear-time dynamics using Lagrange multipliers", *SIGGRAPH* 1996 (tree-ordered sparse solves of joint
  blocks).
- J. Rouwé, "Architecting Jolt Physics for Horizon Forbidden West", GDC 2022, and Jolt's large-island splitter (MIT):
  colouring a big island's constraints.

---

### 5. Kernels per joint type, structure-of-arrays links, 2-lane SIMD

**The idea.**
- Every link's articulated quantities are stored and multiplied as 3-DOF: `[Sv; 3]` columns of `U`, a `DMat3` for
  D⁻¹. Most joints in A and I are 1-DOF hinges or 0-DOF.
- The innermost loops (`inward`, `pending_at`, `flush`, `respond`) go through `Option` lookups, bounds checks and a
  `Link` struct that carries pose, Runge-Kutta bookkeeping and loads beside the hot fields.
- The changes:
  - per-kind kernels (0, 1 and 3 DOF);
  - the hot fields (`parent`, `at`, `s`, `u`, `dinv`, `pending_u`) in their own arrays in link order;
  - 6-vectors as three `f64x2`, as `lone/wide.rs` does, with no FMA so the bits stay the same on every machine.
  - `span` can drop its sort for the single-source case: the path is already in order.

**Expected speedup.** 1.5–2× on everything that walks a tree. That is A's free motion (0.19 ms, its largest phase)
and what remains of I after ranks 1 and 4. Confidence is medium; it is ordinary data-layout work.

**Accuracy and determinism.** Rounding only, if each kernel performs the same arithmetic in the same order as the
general one for its DOF. The general one multiplies zeros for the absent columns, which adds exact zeros, so
specialised kernels can even be bit-identical.

**Experiment.** Specialise `inward` and `pending_at` for 1-DOF links first (`kn-articulation/src/sparse.rs`,
`dynamics.rs`). Bench A's and I's sweeps interleaved in one binary. Acceptance: hashes unchanged (the zero-terms
argument) and the sweeps ≥ 1.3× faster.

**Sources.** Box2D v3 "SIMD Matters" (Catto 2024); J. Carpentier et al., "The Pinocchio C++ library", *IEEE/SICE
SII* 2019 (ABA performance by joint-specialised kernels).

---

### 6. Per-step overhead at 240 Hz

Coupled scenes step at 240 Hz with one substep, so broad phase, narrow phase, islands, loop designs, loads and sleep run four
times a frame. For A that is about 0.2 ms a step, about 20 % of its physics.

- The narrow phase already keeps manifolds while a pair moves less than its slack (§18).
- The broad phase could be run once a frame with bounds swept over four steps. Island finding could be reused while
  the contact graph's pairs are unchanged.

Expect about 1.2× on A's physics. Low risk of breaking determinism: the reuse must depend only on state, never on timing. Files:
`kn-physics/src/world/{step,detect,islands}.rs`.

---

### 7. Hierarchical handles: O(log n) a row on deep trees

Rank 1 is a two-level split: the path to a handle, then local work. Applied recursively, with handles at a centroid
decomposition of the tree, a row's read and push cost O(log n) instead of O(depth).
- This is the impulse analogue of Featherstone's divide-and-conquer algorithm.
- It is the elimination tree of a tree-structured system under nested dissection, which has one-vertex separators
  (Liu 1990, cited in §20).
- It is exact, but it is a second implementation of the response.
- It matters only for trees much deeper than I's once re-rooted (about 36). None of the gate's scenes needs it
  after ranks 1 and 4.

Sources: R. Featherstone, "A divide-and-conquer articulated-body algorithm for parallel O(log(n)) calculation of
rigid-body dynamics", Parts 1 and 2, *IJRR* 18(9), 1999; J. Liu, *SIAM J. Matrix Anal. Appl.* 11, 1990.

---

### Rejected or dominated

- **Graph-coloured Gauss-Seidel on one uncut tree.**
  - Every row's impulse reaches the root, so no two rows on one tree are independent. There is no colouring to
    find (round 6 is right).
  - Colouring becomes possible only after rank 4's cuts, and that is where it is proposed.
- **Block Jacobi or mass splitting between subtrees** (Tonge, Benevolenski and Voroshilov, "Mass splitting for
  jitter-free parallel rigid body simulation", *ACM TOG* 31(4), 2012).
  - Deterministic and parallel, but it needs relaxation, and converges slower than Gauss-Seidel per sweep.
  - After rank 4's cuts, contacts on different trees are exactly independent, so Jacobi buys nothing there. Inside a
    tree it is worse than rank 1, which is exact.
- **Full DCA for the articulated-body passes.**
  - Tried in round 6 (slower, through per-link copies), and free motion is not I's or G's bottleneck.
  - Rank 4 gets the passes' parallelism for free (one tree a wagon).
- **XPBD, vertex block descent, augmented VBD.**
  - These methods: M. Macklin, M. Müller and N. Chentanez, "XPBD", *MIG* 2016; M. Müller et al., "Detailed rigid
    body simulation with extended position based dynamics", *SCA* 2020; A. H. Chen, Z. Liu, Y. Yang and C. Yuksel,
    "Vertex Block Descent", *ACM TOG* 43(4), 2024; C. Giles, E. Diaz and C. Yuksel, "Augmented Vertex Block
    Descent", *ACM TOG* 44(4), 2025.
  - All are maximal-coordinate and local-iteration methods. They give up what §1 chose this solver for: joint loads
    exact enough for stress, chains and booms that do not sag or drift, and gear trains with exact ratios and
    torques.
  - Stiff chains at 1:10,000 mass ratios (§19's limit) need many iterations in them. Wrong fit.
- **An explicit Delassus matrix with a direct or iterative LCP over all rows.**
  - The matrix is O(rows²): 3 M entries for I, quadratic in scale, and more work to build than a sweep.
  - Kept only for the small sparse cut-joint block (rank 4).
- **TGS / soft step as a new lever.** The solver already is Catto's soft step: biased and relaxing passes, substeps
  rather than iterations. What remains of that family is the substep count, which is rank 3.
- **Warm starting and row reuse across substeps.**
  - Impulses are already warm-started and rescaled (`rescale_impulses`).
  - Reusing joint blocks across substeps once carried slings off (the note in `kn-constraint/src/substep.rs`), so
    the blocks stay per substep.
  - Rank 1 makes row masses cost O(1) anyway, so reusing them across substeps saves nothing.
- **Reduced-order or LOD substitution for resting parts**, such as adaptive dynamics (S. Redon, N. Galoppo and
  M. Lin, "Adaptive dynamics of articulated bodies", *ACM TOG* 24(3), 2005).
  - It approximates, it changes results with the time budget's tuning, and the gate's scenes move.
  - Sleep already covers whole islands at rest. Rank 2 is the exact version for what never moves (welds).
- **Semi-implicit Euler for the free motion.** §2 measured 124 % energy drift on the chain. No new evidence;
  rank 3's cyclic exemption takes the Runge-Kutta microsteps off spinning shafts instead.

## What is fundamentally wasteful in the current design

1. **Rows pay for structure they do not touch.**
   - In reduced coordinates every row's read, push and mass walks to the tree's root. The solver is
     O(rows × depth) a pass, where O(rows + links) is possible exactly (rank 1).
   - The spanning tree is chosen by graft order (the first body of a chain is the root), not by cost. A train of
     72 heavy wagons as one 73-deep tree is the worst case of reduced coordinates. They were chosen for chains of
     light links, ropes, which are now `kn-rope` spans.
   - Tree shape should be a cost-aware topology decision: re-root at the centroid, and cut where depth buys nothing
     (rank 4).
2. **Rigid things are simulated as mechanisms.**
   - A welded structure of fixed joints (G) is a 0-DOF tree. It costs four Runge-Kutta stages of the articulated-body
     algorithm over every link each substep, and a walk per row, to compute that nothing moves.
   - Scene I already shows the right pattern: a rigid group is one body and its stress is solved separately.
     Scene G's welds should use the same pattern (rank 2).
3. **One fast thing taxes the whole world.**
   - The substep count is global and set by the fastest joint anywhere. Runge-Kutta microsteps are set by the
     fastest joint in a tree, including wheels, drums and shafts whose angle is a cyclic coordinate that no
     contact or inertia depends on.
   - A pump shaft in one rig, or one spinning shard, can multiply a train's or a mast's cost (rank 3).
4. **Hot kernels are written for the general case.** 3-DOF math for 1-DOF and 0-DOF joints, `Option` and bounds
   checks in the inner path loops, a sort in `span`, and cold fields interleaved with hot ones (rank 5).
5. **Contact forces on redundant supports are not determined, and stresses read them.**
   - Prototype 2 found something beyond the brief. Its two converged solvers (R and RC) agree on the motion to
     3 µm but split the wheel forces differently, by 3–5 % of the train's weight on average.
   - A rigid body on four or more supports, or wagons linked by hitches, is statically indeterminate. Gauss-Seidel
     picks a split by row order and warm start, not by physics.
   - Weld and rim stresses computed from those loads inherit that arbitrariness, which may bear on #59's unexplained
     sideways rim loads. A physically determined split needs compliance in absolute units, such as tyre and
     suspension stiffness, which the planned brush tyre will provide.
   - This is an observation from a planar prototype, not a measurement in the solver. Worth a reduced test before
     #59 is worked further.
6. **The gate's single-machine budgets are not physics-only.**
   - I's frame is 112.6 ms of physics, 30.5 ms of networks and 8.4 ms of weld checks. E at ×16 alone is about
     16 × 0.296 ms × 4 steps ≈ 19 ms of networks a frame, by linear scaling.
   - A's frame is 6.9 ms of networks against 3.4 of physics.
   - Even a 20× on I's physics leaves I at about 45 ms a frame until its networks fall about fourfold, and A cannot
     reach 1 ms while its networks take 6.9. Those are other studies' problems, but they bound what this one can show.

## Suggested order for the implementation rounds

1. **Experiment 0 of rank 3:** log what sets I's and G's substep counts. It needs no design and answers I's 2–2.5
   substeps.
2. **Rank 2** (weld groups) for G, and **rank 3** (per-island counts, cyclic flag, #60 reduced to a test).
3. **Rank 1** (Ω masses, then batched clusters, then the centroid root) for I, and a little for A.
4. **Rank 5** kernels where the profile then points.
5. **Rank 4** cuts and colours, when ×2–×8 single machines must scale across cores.

## Prototypes

- `one-huge-island/p1_handles.py`: planar trees in reduced coordinates. It checks four things:
  - the O(n) Ω recursion against J M⁻¹ Jᵀ over 20 random trees (worst 1.6e-13 relative);
  - the sibling cross terms (6.4e-14);
  - batched against row-by-row projected Gauss-Seidel (3.4e-16);
  - the link-visit counts for scene I's train.
- `one-huge-island/p2_cut_train.py`: a planar train cut into one tree a wagon against exact hitches, with converged
  references. Results as tabled in rank 4. Its limits:
  - planar, with wheels merged into two contact points;
  - Baumgarte rather than the soft step;
  - one solve a step;
  - so it compares methods, not the solver's absolute accuracy.
