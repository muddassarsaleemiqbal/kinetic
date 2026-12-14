# Review: round 12 (core stress gate)

**Scope:** `f2d1463`, `5ea835e`, `ab93126`, `9bba001`, `d2828e9`, `f5182d9`, `a7d2b89`, `cb907e9`, `3ff666c`, `4194d0c`,
`d9cc274`, `f58d8ce`, `7460594`.

**Method:**
- Reading only, with `git show` and `git grep` against the commit snapshots. I built nothing, ran nothing and changed nothing in the repo.
- Line numbers are at `7460594`.
- I derived each scenario by hand from the code and reproduced none of them. Where I give a magnitude it is an estimate, and I say so.

**Verdict:** four bugs in the core, two risks in the core, and some scene, documentation and test nits.
- **Five of the six focus areas have a real hole.** The exception is the disk projection's energy safety, which holds.
- **The 240 Hz default did not loosen any accuracy tolerance**, with one recorded exception (finding 10).

---

## 1. BUG (likely): a wheel cambered more than 1 mrad is classed as flat, so anchored friction brakes it again and its spin splits the step again

**Where:**
- `crates/kn-contact/src/narrow.rs:171` (`SIDE = 1e-3`) and `:177-183` (`curvature`): a cylinder whose normal has `|n.x| ≥ 1e-3` in its own axes gets radius 0;
- `:190-193` (`centre`): radius 0 gives the material point;
- `crates/kn-constraint/src/solve.rs:322-325` (`flat`, `f2d1463`);
- `crates/kn-physics/src/world/step.rs:197-201` (`round_on_axis` is false for radius 0, `a7d2b89`).

**The defect:**
- A cylinder's rim edge is round in the rolling plane, with radius R. Only across the tread is its curvature zero. `curvature` reports the across value, so a cambered wheel is "flat".
- **Friction:** `f2d1463` then applies the anchor term with material anchors. The commit itself measured that material anchors brake a rolling wheel "as much" as the bug it fixed, because the material point turns `R(φ − sin φ)` off the contact.
- **Substeps:** the same contact marks the wheel as read (`step.rs:197-201`), so a wheel spinning above `MAX_TURN / step` = 12 rad/s splits the step again. At 240 Hz that is 4.2 m/s on a 0.35 m wheel.

**Scope:** 1 mrad is 0.057°. Any of these exceeds it:
- **a crowned road:** a rigid axle on a 2 % crown has 20 mrad at each wheel;
- **a heightfield triangle** not coplanar with the axle;
- **body roll on unequal wishbones.** Scene A's lower arms are 0.6 m and its uppers 0.5 m, with pivots at different z. Hand estimate: about 4 mrad of camber at 0.2 rad of arm travel.

**Concrete failing scenario (estimated):**
- **Setup:** the `axle()` rig of `tests/rolling.rs:80` at 10 m/s, with the ground replaced by two slabs each tilted 20 mrad about x (a 2 % crown).
- **Per substep:** `φ = v h / r = 0.119 rad`, so `R(φ − sin φ) ≈ 9.8e-5 m`. The biased pass demands `c/h ≈ 2.4 cm/s` of slip, just under `μ g h`.
- **Result:** the positions lag by about `h · c/h` a substep, about 2 cm in 1 s. The test's 1 mm tolerance fails.
- **Substeps:** the world steps at 2 substeps at 10 m/s, and at 7 at 100 km/h.

**Test:** the rolling axle on a 2 % crowned ground.
- Assert `|went − integral| < 1 mm`.
- Assert `substeps_now == 1` (through the profile count, or a `pub(crate)` read).
- Also a cylinder at 2 mrad camber on flat ground.

**Fix direction:**
- Classify by the curvature in the rolling plane: for a cylinder that is R on the side and also on its rim edge.
- For the rim, build the centre as the axis point level with the contact. `round_on_axis` then holds.

## 2. BUG: in a free-floating tree, a load's path runs through the root to a sibling branch, so "another branch breaks in the same step" breaks welds that the first cut unloads

**Where:** `crates/kn-physics/src/world/readout.rs:150-153` (`4194d0c`).

**The defect:**
- The rule says a cut changes loads only on its path to the root and inside the part it frees (`related`). That holds for a tree rooted to the world: every load goes down the root path to the world.
- A free tree has no such path. Its root is whichever body was added first. A load on branch A, reacted by contacts or inertia on sibling branch B, travels A → root → B.
- Cutting A's weld removes B's load, yet A and B are not `related`, so both break in the same step.
- So the outcome depends on which body is the root, which is a body-order dependence.

**Concrete failing scenario:**
- **Setup:** zero gravity, three bars welded end to end, the **middle bar added first** so it is the root and the two end welds are siblings.
- **Load:** push the left tip for one step with F such that the right weld, which carries the right bar's inertia (about F/3), is above ultimate. The left weld (about 2F/3) is then the worst.
- **Event-to-event result:** the left weld breaks, the force no longer reaches the right bar, and the right weld survives.
- **The code's result:** both welds break in the step.
- **Comparison:** add the bars left to right (left bar the root) and only one weld breaks. The same physics gives different outcomes by add order.
- **Who meets it:** every vehicle and every falling fragment (scene G's, scene I's) is a free tree on contacts.

**Test:** `one_real_break_breaks_one_weld` in free flight, built twice: once with the root at the chain's middle and once at its end.
- Assert one break in both builds, and the same break count.
- (The existing test is rooted at a wall, so it cannot see this.)

**Fix direction:** in a tree whose root is `Parent::Free`, treat every cut as related to every member of the tree, so one break per free tree per step. Or compute relatedness by the load path rather than by the root.

## 3. BUG: every loop weld to a static body is keyed to the same "tree" `usize::MAX`

**Where:**
- `readout.rs:126-133`: a loop joint's tree is its parent's, and `join` makes a static body the parent (`topology.rs:48-53`), so `None` becomes `usize::MAX`;
- `readout.rs:153`: `None => cut.iter().all(|&(ct, _)| ct != tree)`.

**The defect, both ways:**
1. **Serialised across unrelated structures:** all loop welds to the world, in every structure, share one key. Only the worst of them breaks per step, world-wide, so N buildings each losing a foundation weld take N steps.
2. **Not serialised against their own structure:**
   - A loop weld to the world on structure T is keyed `MAX`, not T, so a cut in T does not hold it back.
   - It breaks in the same step as a tree weld on its own load path.
   - Example: a beam welded to a wall at both ends (one end a tree joint, the other a loop to the static). Overload both and both break in one step, where event-to-event breaks the worse and re-solves.

**Test:**
- **(a)** Two separate beams, each welded to the static ground at both ends, both overloaded. Assert both loop welds can break in the same step.
- **(b)** One beam welded at both ends, both welds past ultimate. Assert exactly one breaks in the first step.

**Fix:**
- Key a loop member by the tree of its moving side: `child` when `parent` is static.
- A loop joining two trees should block on cuts in either tree.

## 4. BUG: disk friction pairs a row with a partner whose lazy mass is 0, and then neither row updates in the biased pass

**Where:** `crates/kn-constraint/src/solve.rs:330-345` (`cb907e9`), together with `:130` (a contact row with λ = 0 gets mass `NaN`).

**The defect:**
1. The filter at `:333-335` admits the next row when `n.mass != 0.0`, and `NaN` passes. `mass_of` then finds 0 for a tangent that joints block.
   - `disk(.., min(mass, 0) = 0, ..)` returns the old λs unchanged.
   - In the relaxing sweep the zero-mass row is skipped and its partner is solved alone. Each new substep rebuilds the rows, the blocked row's λ is 0 again (so `NaN`), and the pairing repeats.
   - **Net effect:** in every biased sweep the free friction row is frozen at its warm start, and on a new contact it is zero. Before `cb907e9` each row had its own mass, and only the blocked one was skipped.
2. **When it fires:** `tangents(n)` uses glam's `any_orthonormal_vector`, which for n = +Y gives t₁ = −Z and t₂ = −X.
   - Any link hinged to the world about z (or sliding along x on a world rail) touching static ground in an axis-aligned build has a fully blocked t₁.
   - Examples: a roller or drum on a world mount, a brake shoe against a world-hinged flywheel, a tower slew on rollers.
   - The biased pass is what the positions integrate (round 11b), so that friction acts a substep late and is missing on contact.

**The second half (risk), with nonzero masses:**
- `min(m₁, m₂)` under-relaxes the stiffer row by `m_min / m_max` a sweep.
  - On a hinged wheel, the longitudinal row (free to spin) is the light one; the lateral row is several times heavier.
  - Hand estimate for the test axle: about 200 kg against 1,040 kg, ratio 0.2. For a car wheel it is nearer 0.03.
  - With one biased and one relaxing sweep, lateral slip is removed by only 1 − (1 − ratio)² a substep until the warm start catches up.
- The doc's claim "inside the disk the change is −m v, so a point that sticks has no slip" holds only when the two masses are equal.

**Energy and determinism are fine** (checked):
- `α = m_min ≤ 2 / λ_max(K)`, since `λ_max ≤ K₁₁ + K₂₂ ≤ 2 / m_min`. The projected step onto the convex disk therefore never raises the kinetic energy.
- `kn_math::det::sqrt` is deterministic.

**Test:**
- A cylinder hinged to the world about z, spinning at 20 rad/s, its rim resting on a static box (normal +Y, μ = 0.9). After one step, assert the rate has dropped by at least the hand value `μ N R h / I` (today, about nothing in the biased pass).
- And a hinged wheel on a free axle given 1 m/s of lateral slip at rest: assert lateral slip under 1 mm/s after 2 substeps.

**Fix:**
- Pair only when both masses are positive.
- Otherwise solve the pair with its 2×2 block (`K⁻¹`, then project), or per-row masses with a rescale onto the disk.

## 5. BUG (same class as 11b finding 4): grafting a sleeping free body into an awake tree keeps its wall impulses

**Where:**
- `crates/kn-physics/src/world/topology.rs:121-178` (`graft`) moves the child tree's links into the parent's tree, whose `slept` entry says awake.
- `step.rs:388-399` (`forget_walls`): `was(tree) == Some(false)`, so the pair reads as awake and awake, and nothing is forgotten.
- `f5182d9` covered `split` only.

**Concrete failing scenario:** the rig of `a_light_box_woken_from_outside_under_a_plank_is_not_flung` (`tests/rest.rs:106`).
- After the plank's first sixtieth, `add_joint(any_awake_body, light, hinge)`. `light` is the root of a free lone tree, so `join` grafts it (`topology.rs:68-77`).
- The plank's 785 kg of weight and friction, solved against the box as a wall, are now its warm start against a 1.3 g link. This is the fling of rounds 11 and 11b.

**Test:** that rig with the graft in place of `apply_force`. Assert under 5 m/s and 5 cm over 30 sixtieths.

**Fix:** in `graft`, if the child tree slept at the last step, forget the moved links' contact impulses with awake partners (or mark them woken), as `split` does.

## 6. RISK: a round contact on a general tree now has no drift cancellation, so a parked vehicle creeps on a slope

**Where:**
- `solve.rs:322-326`: `bias_of` is 0 when not `flat`, so the friction row's `c` (which carries `drift.rs`'s `−h J v_free`) is ignored;
- `project.rs:131`: rows on trees that hold forces are never projected.

**The defect:**
- `43b3e7e` added the anchor term precisely because velocity-only friction on such trees "crept by its drift, 3.4 mm in 10 s" (`solve.rs:310-316`, `held.rs:20-23`).
- `f2d1463` removed the anchor for every round side, including the drift half, which is valid for rolling too.
- A vehicle with braked wheels on a slope is that case on round sides. No test covers it: the only slope-hold test is the flat welded box.

**Concrete failing scenario:**
- A cylinder lying on its curved side with its axis along the fall line of a 20° slope, welded to a small box that does not touch the ground (so it is a general tree, not a lone body). Released at rest.
- Expected: it creeps by its drift, as the welded box did before `43b3e7e`: the comment's 3.4 mm in 10 s.

**Test:** that rig. Assert it moves less than 1 mm in 10 s, as `tests.rs:664` asserts for the box.

**Fix direction:** on round sides, keep the drift term of `c` (`drift.rs`) and drop only the geometric anchor separation. Or anchor round sides by their slip since the free-motion start.

## 7. RISK: the electric "nanoamp" leak is up to milliamps; its doc is wrong and it is unbounded

**Where:**
- `crates/kn-net-core/src/network/component.rs:548-556`: `leak = (gmin + 1e-10 · |diag|) · x` for electric nodes;
- `crates/kn-net-core/src/element.rs:73-77`: "a leak of nanoamps".

**The defect:**
- The kept shunt is not GMIN (1e-12 S) alone. It also carries `SHUNT_PER_DIAGONAL × |diagonal|`.
- A node behind a closed breaker (2e4 S, the figure in `component.rs`'s own doc) gets 2e-6 S, which is 0.8 mA at 400 V and 22 mA at 11 kV, from every such node to the reference.
- That is within a 30 mA RCD's trip band once a few dozen nodes add up behind it, and it drains batteries.
- Whether the residual-current protection reads it depends on `kn-net-protection`. I did not check that.

**Nothing is newly singular:**
- The Jacobian still carries the shunt in every domain.
- A conserved sub-network with a net source and no storage (a deadheaded pump with no compliance or relief, or a heat source on a node without capacity) now never converges, where it used to converge onto `Q / shunt`. That value was meaningless anyway.

**Test:** 400 V source → closed breaker (2e4 S) → 1 kΩ load. Assert source current minus load current is under the documented bound, or document `gmin + 1e-10 · G` with the figure and the RCD interaction.

## 8. RISK (narrow): Ω's relative cutoff can drop a real contact row on a world-rooted tree

**Where:** `solve.rs:172` and `:202`; the justification is at `solve.rs:19-24`.

**The defect:**
- `free_response` is the link's own free response, dominated by `|r×n|² / I` on a small part.
- The doc says a real row is "never below the core's mass ratio limits" times that. But the ratio limit is per joint and on mass only, and a joint to a static body has no limit (`limits.rs`).
- **Scenario (hand numbers):**
  - A 1 g steel part (5 mm cube, free response about 2.5e3) is welded through a 10 kg bracket to a 50 t turntable hinged to the world. The turntable's inertia about its axis is about 6e5 kg·m².
  - The part touches a static stop 1 cm from the axis: `k = r²/I ≈ 1.6e-10`, under `1e-12 × 2.5e3`. The row is dropped, and the turntable sweeps the part through the stop.
- This is rare, but the comment's claim is false as stated.

**Test:** that rig. Assert the turntable stops on the stop.

**Fix direction:** use the opposite side's (static) scale, or the tree's own articulated scale, not the lightest link's free scale.

## 9. SCENE A (nit to risk): pivots inside the bracket, the overlap test blind inside the group, and one-way steering on its stops

**Where:**
- `crates/kn-stress/src/scenes/machine/axles.rs` (`bracket`, `station`);
- `machine/tests.rs` (`the_machine_starts_with_nothing_inside_anything`);
- `machine/steering.rs`.

**The bracket overlaps** (all `Shape::cuboid` are full extents):
- **The bracket** is `cuboid(0.3, 1.05, 1.0)`, so z ±0.5. Its doc says "0.8 m across".
- **The lower wishbones** span z 0.3 to 0.9 at y 0.35 to 0.45, so 0.2 m of each lies inside the solid bracket, and its pivot (z 0.3) is 0.2 m deep in it.
- **The upper wishbones** span z 0.4 to 0.9, so 0.1 m lies inside.
- **The strut's top pin** (z 0.45) and the start of its barrel are inside too.
- Same group, so nothing collides; but the mass is counted twice and the parts are physically impossible. Decisions §28 says "every body a part such a crane has".
- **The hub** is hinged 0.25 m outboard of the knuckle's box (knuckle z ≤ 1.0, wheel centre at z 1.25), with no spindle body. The wheel hangs from a pivot in the air, which is what §28 says was fixed for the wishbones.

**The overlap test** uses `deepest_overlap`, which sees only colliding pairs (`world/overlap.rs`). Overlaps inside the machine's group (wheel against wheel, arm against bracket) are unchecked. That is the class decisions §28 itself found when wheels overlapped at a 1.13 m spacing.

**The slew test** checks only the build pose. The boom's luff and telescope and the cab's tilt are not swept.

**One-way steering (#80, recorded):**
- Every steering cylinder is built at travel 0, which is its lower stop.
- Straight ahead is therefore always on the stop: a limit row is active whenever the wheels are straight, and scrub torque toward the other lock is carried by the stop, not the oil.
- The bench measures rows a real crane does not have, and the machine cannot steer the other way.

**Test:**
- A same-group overlap check over the machine's bodies, excluding pairs joined directly by a joint, with a 1 mm tolerance. It fails today at 0.2 m (lower arm in bracket).
- Then bracket clevises (two cheek plates) or pivots on the bracket's face.

## 10. RISK (recorded): the weld-check cadence test now pins a non-default configuration

**Where:** `crates/kn-stress/src/scenes/vehicle/tests.rs` (`a_sharp_impact_is_checked_on_the_step_it_comes`): `substeps: 4` (`3ff666c`).

**What it means:**
- Before, the test ran at 240 Hz with the old default of 4 substeps. It keeps that now, while the default is 1.
- The behaviour it guards is known to fail at the default: a weld passes ultimate up to three steps late. This is recorded in decisions §28 and waits on #59.
- Every other test change in `3ff666c` is a step-count conversion (`sixtieth`, `240` steps for a one-step force each step, `bar > 1` for `bar > 4`). I found **no loosened tolerance**.

**Test:** add the same test at `Settings::default()` as an expected failure under #59, or as a tracked issue. It should not stay pinned silently once #59 lands.

## 11. NIT: the rolling tests are one-sided

**Where:**
- `crates/kn-physics/src/tests/rolling.rs:148-151`: distance against the integral of its own speed;
- `rolling.rs:160-173`: energy rise below an upper bound;
- `rolling.rs:70`: rise below 1e-5.

**The gap:**
- None asserts that speed or energy is kept: a regression that brakes the general-tree axle's velocity, rather than its positions, passes all three.
- The commit's "holds its speed to 1e-9" is not asserted.

**Test:** assert `|v_end − 10| < 1e-6` m/s for the level axle. Assert a lower bound on the downhill energy, at least 0.

## 12. NIT: history

- **`5ea835e`:** `machine.rs` declares `mod arms;` with no `arms.rs`, as §28 records. It does not build alone.
- **Every other round 12 commit** declares only modules whose files exist in its own tree. I checked `kn-stress` `machine.rs`, `kn-physics` `tests.rs`, `world.rs` and `kn-net-heat` `lib.rs` at each commit.
- **No commit uses a symbol before it exists:** `sixtieth`, `deepest_overlap`, `free_response` and `above` each appear only from the commit that adds them on.
- I did not compile anything, so a type error in a single commit would not show up here.

---

## Checked and found sound

- **Disk friction:**
  - energy non-increasing for the chosen step, as shown in finding 4;
  - deterministic: `det::sqrt`, fixed row order, and the pair's velocities read before either impulse;
  - the `run` bookkeeping is consistent for the pair, since both rows have the same sides, so the same `single_link`;
  - the `idle` / `limit == 0` path gives (0, 0) safely.
- **The wheelspin exemption:**
  - A sensor, valve stem or brake disc welded to the wheel makes it a non-leaf, so the exemption is lost (conservative).
  - A loop joint or rope on it marks it read.
  - Couplings read `q` but are linear in it and never wrapped (there is no angle wrapping in `kn-articulation`), so a coupled exempt shaft is safe.
  - Joint friction and drives are by rate.
  - Stops and angular springs exclude it (`tree.rs:275`).
  - `wobble` is conservative: it uses the carrier's least moment, shared among all its children, and sums correctly for n co-spinning rotors.
  - `round_on_axis` compares body-frame centres with the body-frame hinge anchor.
- **Polygonal wheels and track shoes:** a flat face or corner pivoting about its leading edge keeps a material anchor that does not slip, and lifting corners lose their limit with `λ_n`. So no braking from the anchor while rolling over edges.
  - **Pre-existing, not round 12:** the anchor applies to sliding rows too (no sticking check). With a manifold kept for several steps, the biased force points toward the old anchor, not against the current slip.
- **`f5182d9`:** `resize(new, false)` is safe because trees are never removed or reindexed (no `trees.remove`, `swap_remove` or `retain`), and new trees read as awake, which forgets nothing of theirs. The graft route is the remaining hole (finding 5).
- **Weld breaking:**
  - the sort is `(tree, utilisation desc, joint)`, with no NaN (a NaN fails `>= 1.0`), so it is deterministic at any thread count;
  - `break_joint` re-reads each joint's place after earlier splits.
  - There is **no cap** on breaks per step in `break_members`; I found none in this code.
- **Shunts:**
  - the conserved domains are exact by construction;
  - `Element::start` seeds only a node still at zero, so it is idempotent on re-add.
- **`deepest_overlap`:** it refreshes the broad phase outside a step, but `pairs` is sorted and kept contacts are untouched, so a later step sees the same pairs.
