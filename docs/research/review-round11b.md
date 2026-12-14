# Review: round 11, part b

**Scope:**
- the Ω port: `574ee94`, `d71c167`;
- review fixes: `4289ab4`, `ec57009`, `cb97fbf`, `43b3e7e`, `740ac68`, `6cb8cf4`, `937a682`;
- scene A: `aae5889`, `704aa6c`, `8281294`.

**Method:** reading only. I used `git show` against the commit snapshots. I built nothing, ran nothing and changed nothing in the repo.
- Line numbers are at `c22a0e8`.
- Every scenario below I derived by hand from the code. None was reproduced, and magnitudes are estimates.

**Verdict:** one likely bug in the core, one confirmed bug in the scene, and two risks.
- **The core bug (`43b3e7e`):** anchored friction measures a round contact's anchors by the centre of curvature, not the material point. So in the biased pass it brakes every rolling wheel at the friction limit.
- **The scene bug:** lead 2 is confirmed. All eight of scene A's tag weights start inside the left tyres.
- **Lead 1 is real in kind but narrow.** The Ω product's rounding error is linear in ε where the path walk's is quadratic, so it can turn on a row the old code left off. This needs a gram-scale link in a fully blocked direction at a generic orientation.
- **The Ω batching itself is exact.** Order is preserved, runs end correctly, and Ω cannot go stale within a substep.

## Findings, most severe first

### 1. BUG (likely): anchored friction pulls a round contact back to where its centre was, so it brakes rolling wheels in the biased pass

**Where:**
- `crates/kn-constraint/src/solve.rs:290-291` (the `anchored` term, `43b3e7e`);
- the friction row's `c = (xb − xa)·t` at `crates/kn-constraint/src/rows.rs:233` (in `contact_rows`, `c: (xb - xa).dot(t)`);
- `xa` and `xb` from `View::separation`, `crates/kn-constraint/src/view.rs:49-52`.

**The defect:**
- `43b3e7e` adds `c / h` to every friction row's velocity in the biased pass when the row touches an awake general tree. `holds` is true for every awake non-lone tree (`view.rs:80-83`), so this covers every articulated vehicle and machine. There is also no check that the row is sticking.
- On a round side (a cylinder's curved face, a sphere, a capsule), `separation` puts the anchor at the centre of curvature plus `n·R`. That point travels with the hub, not with the material.
- `J v` for the same row is the material contact point's slip velocity, which is about 0 when rolling. So `c` and `∫ J v` disagree. For a rolling wheel, `c` grows by the hub's travel, `−v h` a substep, from the moment its manifold was found.
- The biased pass then demands `J v + c/h = 0`, which means `−v` of slip. The friction row saturates at `μ λ_n`, braking the hub.
- The relaxing pass restores the velocity to about rolling. But `integrate_positions` has already moved the bodies with the braked, biased velocities. So positions lag velocity by about `μ g h²` a substep.

**Concrete failing scenario (estimated):**
- **Setup:** a vehicle on cylinder wheels rolling freely at 10 m/s, at 60 Hz with 4 substeps or 240 Hz with 1. The manifold is found again every step because the wheel moves more than `KEEP_SLACK`. From substep 1, `c ≈ −v h`.
- **Lag:** each wheel's friction is at its limit backwards in every biased pass. Positions lag by about `0.9 × 9.81 / 240² ≈ 1.5e-4 m` a substep, about 3.7 cm/s: the vehicle travels about 0.4 % less than its velocity integrates to.
- **Energy:** rolling downhill, gravity adds kinetic energy at the full `v` while height falls at `v − 3.7 cm/s`. That is a net energy gain of about `m g sinθ × 0.037 m/s`, roughly 0.5 kW for a 30 t machine on a 5 % grade. It is a loss uphill.
- **Slow rolling:** a slowly rolling wheel whose manifold is kept (it moves under 2 mm a step) carries `c` across steps until the manifold is found again, so it is pulled back toward the old anchor.
- **Other round contacts:** chain links (capsules) over a capsule bar are round on both sides, and the same mismatch applies.

**Why the tests miss it:** the slope test is a welded box, which has flat faces, so its anchors are material and `c` is consistent with `J v`. No rolling test runs on an articulated tree.

**Test:**
1. A cylinder hinged to a free axle body (a two-link general tree) on flat static ground, given 10 m/s and the matching spin. Step 1 s at 60 Hz with 4 substeps. Assert that the distance the axle travels matches `∫ v dt` (trapezoid over step-end speeds) within 1 mm. Expected now: about 3.7 cm short.
2. The same on a 10 % slope with no damping. Assert that kinetic plus potential energy never rises by more than 0.01 J.
3. Fix direction: read a round side's anchor materially for the friction position (or use `slip()`). Alternatively, apply the anchor term only to flat-on-flat sticking rows.

### 2. BUG (scene): scene A's tag weights start 0.12 m inside the left tyres (lead 2, confirmed)

**Where:**
- the tag winches and weights: `crates/kn-stress/src/scenes/machine/winches.rs:199-207`;
- the wheels: `crates/kn-stress/src/scenes/machine/axles.rs:63-64`.

**The defect, worked at scale 1:**
- The carrier length is `max(10, 8.2) = 10`.
- **Tags:** at `x = −3.8 + 0.95(n + ½)`, that is ±0.475, ±1.425, ±2.375 and ±3.325.
  - Each weight is a 0.15 m steel cube centred at `y = 0.625`, `z = −1.377`, so it spans `z ∈ [−1.452, −1.302]`.
- **Left wheels:** centres at `x = ±0.567, ±1.7, ±2.833`, `y = 0.6`, `z = −1.25`, radius 0.6 and width 0.35, so they span `z ∈ [−1.425, −1.075]`.
- **The overlap:** every weight overlaps a wheel by 0.123 m in z. Its nearest face is 0.09 to 0.42 m from the wheel's axis, inside the 0.6 m radius.
- **Collision:** the weights are `rig.loose` (no group) and the wheels `rig.part` (group 1), so they do collide (`rig.rs:51-57`; `World::set_group`: only bodies sharing a nonzero group never touch).
- **Consequence:**
  - All eight weights are expelled at up to `MAX_PUSH` (3 m/s) on the first steps.
  - They then hang against the tyre sidewalls, since their ropes leave the drums at the same z.
  - Their tag motors drive them up and down against the rubber.
  - This adds energy at start and adds standing contacts that a real machine does not have. Both feed the measured A budget.

**Test:** build scene A at scale 1 and, before the first step, query every dynamic body pair for overlap beyond the speculative margin (or step once and read the deepest contact). Assert none deeper than 1 mm. The tag weights fail at 0.12 m. Move the tags outboard of the wheels (|z| > 1.5 m plus clearance), or between axle lines with clearance.

### 3. RISK (lead 1, confirmed in kind): Ω's rounding is linear in ε where the path walk's is quadratic, so a blocked row can be turned on

**Where:**
- `crates/kn-constraint/src/solve.rs:159-165` (`row_mass`'s Ω path and its absolute `1e-12` cutoff);
- `crates/kn-articulation/src/omega.rs:38-42` and `:52-55` (Ω as six precomputed columns).

**Not the axis-aligned case.** For a hinge or slider whose axes are axis-aligned and a row along a world axis, both paths give exactly zero, because the structural zeros survive. I checked a world-hinge plus slider chain by hand. In that case the lead as worded does not fire.

**The defect, for a generic orientation:**
- The path walk forms `y = Sᵀ j` first, with error about `ε Σ|j_k s_k|`, then `k = yᵀ D⁻¹ y`. Its error is `O(ε²)`.
- The Ω path forms the columns `S D⁻¹ (Sᵀ e_i)` and sums `jᵀ(Σ col_i j_i)`. When the true `Sᵀ j` vanishes by cancellation of terms of size `Σ|j_k s_k|`, the rounding leaves `k ≈ ε · D⁻¹ · (Σ|j_k s_k|)²`, which is `O(ε)` and can be positive.
- So when `D⁻¹ Σ² ≳ 10³–10⁴`, the Ω path returns `k > 1e-12` and a mass up to 1e12 for a row the path walk scored 0 and skipped. For a link pinned near one end, `D⁻¹ Σ² ≈ 3/m`, so that means a link of a few grams or less.

**Concrete failing scenario:**
- **Setup:** a 5 g, 5 cm lever hinged to the world about `normalize(1, 1, 1)`, its face pressed 1 mm into a static plate whose normal is the hinge axis (a thrust face). The contact cannot turn the hinge.
- **Old code:** mass 0, so the row is skipped.
- **New code:** `k` of order 1e-13 to 1e-11, depending on the rounding. When it is positive and above 1e-12, the normal row pushes with `λ ≈ b/k`, and friction gets a cone of `μλ`.
- **Effect:** the push reaches the hinge through the same ε-sized response, giving a kick of about `b / Σ`, up to `3 m/s / 0.05 m ≈ 60 rad/s`, every substep the overlap lasts.
- **Scope:** very light links are what the fuzzer makes, such as the 1.3 g foam boxes and 1e-6 kg·m² rotors. Parts within one rig share a group and do not collide.

**Test:** in `kn-articulation`, for a world-hinged gram-scale link at a generic orientation, compare `jᵀ Ω j` with the path walk's `k` for `j` along a blocked direction. Assert both are below `1e-12 × (jᵀ M⁻¹ j)` (scale-relative), or that they fall on the same side of the solver's cutoff. A behavioural test: the thrust-face lever above, asserting `|q̇| < 1e-6 rad/s` after 10 steps.

**Fix direction:** make the cutoff relative to the row's scale, for example `k > 1e-12 × Σ_sides |j|² / m_min`. Or, for a world-rooted link, compute `Sᵀ j` first, as the path walk does.

### 4. RISK: a body split off a sleeping tree through `remove_body` keeps its wall impulses (a remaining hole in `4289ab4`)

**Where:**
- the `was` lookup at `crates/kn-physics/src/world/step.rs:363`;
- `crates/kn-physics/src/world/edit.rs:43-55` (`remove_body` → `break_joint`);
- `crates/kn-physics/src/world/topology.rs:300` (`split` pushes the cut subtree as a new tree index).

**The defect:**
- `forget_walls` compares against `slept`, which is indexed by tree and taken at the last step's end.
- `remove_body` on a link of a sleeping tree splits it. The cut subtree becomes a new, awake tree at an index past `slept.len()`, so `was(...)` is `None`. It counts as neither woken nor awake, and its contacts with awake neighbours keep the impulses solved against it as a wall.
- `break_members` runs before the snapshot, so it is not affected; the public path is.

**Concrete failing scenario:**
- **Setup:** the `4289ab4` rig, a 1.3 g foam box asleep under a 785 kg plank, with the foam box made the child of a sleeping two-link tree (a light hinge to a sleeping parent).
- **Trigger:** `remove_body(parent)` between steps. The box becomes a new awake tree.
- **Result:** the plank's weight and friction kept against it are its warm start, the same fling `4289ab4` fixed for the `apply_force` route.

**Test:** that rig. Assert that the box stays under 5 m/s after the removal, as the `4289ab4` test does for `apply_force`. A fix: map a split-off tree's sleep to its source tree's entry, for example by carrying `slept` through `split`.

### 5. NIT (scene): bodies of scene A that a real all-terrain crane does not have, and the slew sweeping through them

**Where:**
- `crates/kn-stress/src/scenes/machine/winches.rs:192-227` (tags);
- `arms.rs:78-101` (knuckle arms);
- `frame.rs:100-103` (the superstructure).

**The count, reconciled by hand to 247 moving parts at scale 1:** 1 chassis, 8 outrigger, 84 wheel station, 13 superstructure and boom, 4 hoist drums and rotors, hook and load 2, 76 chain-sling links, 1 overhaul ball, 16 tag, 39 knuckle arm and 2 pump rotors. The wheel stations, boom, hoists and slings are real machine content. Two groups are not:
- **Tag winches (16 bodies):** they hang 26.5 kg cubes (on a real crane, tag lines steady the load).
- **Three knuckle arms (39 bodies):** they carry no payload.
- **Bracketless mounts:** both are hinged at points 0.6 m outside the chassis box, with no bracket body.

**The slew sweep:** the superstructure's corners sweep a 2.28 m radius at `y ∈ [1.85, 2.45]`. The tag drums at `z = −1.25, y ∈ [1.98, 2.22]`, from 1.36 m out, lie inside that sweep, as do the arms' bases. They share the rig's group, so the slewing deck passes through them. This is invisible to the solver but not physical.

**Bearing on the gate:** decisions §26 asks scene A to grow "with real articulated content only". 55 of the 247 bodies would not pass that bar.

**Test (content):** a scene check that no two of the machine's bodies overlap over the slew's full turn. Replace the arms and tags with real content (a luffing jib's sections, hook-block sheaves), as §26 already lists for A-monster.

## Checked and found sound

- **`574ee94`, Ω's recursion:**
  - It matches the sparse response algebraically. The impulse at the child reaches the parent as `−(f − U D⁻¹ Sᵀ f)` in `sp`. `root_change` and the parent's `Sᵀ` negate it back, so `Ω_p` acts on `+X(f − U D⁻¹ Sᵀ f)`.
  - The child's change `(1 − S D⁻¹ Uᵀ) X Ω_p(...) + S D⁻¹ Sᵀ f` is exactly `respond`'s outward step.
  - Both read only `S`, `U`, `D⁻¹`, `at` and `root_ia_inv`, never `IA`, so a ball's projected inertia does not break the identity.
  - A weld (`n = 0`, zero subspace) gives no own term.
- **Ω staleness:**
  - Ω is computed every substep straight after `integrate_trees`.
  - `integrate_positions` and `displace` call only `forward_kinematics`, which writes poses, not `dyn_.at`, `s`, `u` or `dinv`. The masses found lazily in the relaxing pass therefore read the same quantities as the path walk.
  - Wakes, breaks and welds happen only between steps (`step_once` wakes before the substeps). An asleep tree's sides are `Side::Still` (`rows.rs:135`), so no row reads a stale Ω.
  - Every awake non-lone tree is general (`plan_lone`), and `single_link` excludes lone trees, so no row reads a tree that skipped `compute_omega`.
- **`d71c167`, the batching:**
  - A run ends as soon as a row is not single-link or is on another (tree, link), and before that row reads anything. So rows interleaved on other links, or on the same tree's other links, see the run's impulses already pushed, and the Gauss-Seidel order is unchanged.
  - Rows skipped for zero mass or as idle touch nothing.
  - `respond`'s scratch (`sp`, `su`, `dv`) is separate from the pending sums, so a lazy mass inside a run does not disturb them.
  - The run is ended before `solve_blocks`.
  - Ω is per tree on the pool, deterministic.
- **`4289ab4`:** the step-end `slept` snapshot closes the `apply_force`, drive and `set_mass` routes from round 11a. Trees added since read `None`, which is correct for a new body (finding 4 is the split case).
- **`6cb8cf4`:** `set_mass` wakes the tree and resets its sleep timer.
- **`ec57009`:** with no lift, `rope_arc` reduces to the old signed moves, sign for sign on both sides. Shrinking past zero arc moves no rope, and growth repays the lift first. A teleport keeps `wrap` and `lift`, consistent with `forget`'s contract.
- **`cb97fbf`:** the clamp's rebase re-reads `raw` without integrating the jump, keeping `past`.
- **`704aa6c` and `8281294`:**
  - The box girder's mass is `ρ(A_outer − A_inner)L`, 521 kg/m for 0.5 × 1.2 m at 20 mm.
  - Its moments are the solid outline's `m(a² + b²)/12` minus the hollow's, about the same centroid.
  - The hollow is open-ended along x, and only the four walls are counted, as the doc says.
- **`aae5889`:** `moving_parts` unions welds, drops sets held by a static body, counts only `Place::Link` roots once and skips broken joints. My hand count of scene A gives 247 moving parts, as reported.
