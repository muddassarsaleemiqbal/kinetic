# Round 18 physics review

This is a static review of `a7c5249..6292f01`, and every location refers to `6292f01`. No builds or tests were run. The scenarios below come from reading the source, with hand calculations where given. None is a measured failure.

The findings run from most to least severe. Answers to the brief's direct questions come after them.

## 1. Bug: an "up" step's cluster reads the previous cursor's velocity without its deferred impulses

**Where:**
- `crates/kn-constraint/src/solve/cluster.rs:50` (`fits`) and `:59-65` (`member`);
- `crates/kn-constraint/src/solve/chain.rs:86-100` (the up move);
- commit 14aba19.

**The defect.** In the chain's up move, the cursor goes from handle `h` to its parent `p`, and `h` is marked: every deferred impulse is in `h`'s subtree. The new cluster at `p` takes as members `p` and any child of `p`, and `h` is a child of `p`. Nothing stops `h` from joining: `fits` checks only the tree, nearness and room, never `is_marked`.

`member` then gives `h` the velocity `link_velocity(h) + child_change(h, dv_p, pending_u_of(h))`. But `pending_u_of(h)` holds only the impulses already pushed. The chain's whole point is that the deferred ones are not in the tree's pending sums (`chain.rs:5`). So `h`'s velocity misses `S_h D_h⁻¹ u_deferred`: the joint-space share, at `h`'s own joint, of the impulses deferred below it.

`dv_p` is right (`pending + Ω_p X P_h F`). Only a marked child's own joint term is lost. The down move guards against this case with `!chain.is_marked(handle)`, but the members of an up-step cluster have no such guard.

**Scenario.** A machine tree:
- root chassis `R`;
- arm `A`, hinged on `R`;
- bucket `B`, hinged on `A`;
- wheel `W`, hinged on `R`.

`B`, `W` and `A` each touch the static ground, and their contact rows come in that order. That order is natural when the bodies were made in that order and pairs are sorted by body.
- `B`'s rows open a cluster at handle `A`. The chain starts fresh, going up, and `B`'s impulse is deferred.
- `W`'s rows open a cluster at `R = parent(A)`: an up move, and `A` is marked.
- `A`'s rows fit that cluster, since `parent(A) = R`.
- `member(A)` reads `A`'s velocity without the bucket's impulse passing through `A`'s hinge.

`A`'s normal and friction rows are solved against a stale velocity. This is not "the same Gauss-Seidel, to rounding". In the relaxing pass a stale read can apply an impulse that adds energy. Scene I cannot show it: no single-link row lands on a chassis link after a sibling's cluster, so the trace's 3.9e-15 does not cover it.

**Severity:** bug. It is deterministic, so the hashes stay equal on 1 and N threads, but the answer is wrong.

**Tests.**
- **In `kn-articulation`:** build `branched()`. Take one cluster's impulse on a child of `h`, not pushed, and the up move's `dv_p`. Assert that `link_velocity(h) + child_change(h, dv_p, pending_u_of(h))` equals `velocity_at(h)` after pushing that impulse. It fails by `S D⁻¹ u`.
- **In `kn-constraint` or `kn-physics`:** use the R/A/B/W rig above, contacts in the order B, W, A. Require one sweep's impulses to match a sweep where every row is read and pushed the general way (`row_velocity` and `apply_row`), to 1e-12.
- **The fix:** `fits` refuses a link that `chain.is_marked`. That link's row then ends the cluster and commits. Alternatively, commit before an up-step cluster takes a marked member.

## 2. Bug (test): the risk-4 test cannot fail, so the reach risk is still open

**Where:**
- `crates/kn-physics/src/tests/stops.rs:98-128` (`two_coupled`) and `:148`;
- `crates/kn-constraint/src/reach.rs:43-80`;
- commit 8a9811a.

**Why the rig is not faithful.** Both couplings push on the same light carriage, so their effects on it do not add. All sliders run along x, so C slides freely on A and A's articulated mass along x is its own 1 kg. Take coupling `B–D` alone with `λ` its impulse:
- the coupling's equation is `2λ + λ/4 = −v`, so `λ = −v/2.25`;
- `v_A = 0.444 v`.

Now take both couplings:
- the equations are `2.25 λ₁ + λ₂ = −v` and `λ₁ + 2.25 λ₂ = −v`;
- `λ = −v/3.25`;
- `v_A = 0.615 v`.

That is 1.385 times one coupling's effect, not 2. Calibrated so one coupling carries A 0.6 of the gap, the two together carry it 0.83 of the gap. That is 0.125 m, short of the stop at 0.15 m.

On the second step the gap is 0.025 m, inside the 0.1 m margin, so the ordinary stop row catches A. The assertion `x ≤ stop` holds whether or not `coupled_stops` adds anything. The finding was "not reproduced" because the rig cannot reproduce it.

**A faithful rig.** The effects add when A is heavy against its riders and the far carriages act as velocity sources.
- Take A = 4 kg, B = C = 1 kg, and D = E = 1000 kg.
- With one coupling, `v_A ≈ v/5`. With two, `v_A = 2v/6`, which is 1.67 times as much.
- Calibrate one coupling to 0.7 of a 0.15 m gap: 0.105 m a substep, so `v_A` is about 25 m/s and `v` about 126 m/s.
- Two couplings then carry A 1.17 of the gap, 0.025 m past the stop.

**What the estimate does there.** `reach.rs` takes each coupling alone. It gives `Λ = |J v| / k` with `k = 1 + 1/4 + 1/1000`, and A's response `1/4` per unit. That reach is the one-coupling travel, 0.7 of the gap, so no row is added.

**Severity:** the test is ineffective, and review 17's risk 4 is still open. The "held coupling struck by a contact" variant is untested too, by the commit's own words.

**Test.** Use the rig above, with A's travel after the first step at most `stop + 1e-9`. Add the strike variant: `Λ = 0` and a 1000 kg body hitting D at speed. The fix review 17 proposed still applies: sum `|r| Λ` per joint over every coupling of the tree, and bound `Λ` by what the rows can carry, not only by the coupling's own error.

## 3. Bug: a wheel straddling a box's edge falls back to the degenerate normal that #59 fixed

**Where:**
- `crates/kn-contact/src/narrow.rs:350-367` (`box_face`, which returns `None` at `:363`);
- the fallback at `:328-331` (`flat(a, found)` on any face feature id);
- commit 92a675a.

**The defect.** `box_face` takes a face only if every point lies on exactly one face. A line contact that crosses a box's edge is clipped there. The clipped end lies on two faces, the top and the side, so `box_face` returns `None`. The old path then runs: any point with a face feature id gives `flat(a, found)`, the face nearest parry's search direction. At exactly zero distance that is the same degenerate direction, about (−0.995, 0.098, 0), that gave #59's 14 MN push. A side face is chosen, and the train-start failure returns.

**Scenarios.**
- A wheel at rest across the edge of a platform, a kerb or a loading dock, its tread line crossing the edge. One point is inside the top face, and the end point is on the edge.
- Two planks crossed and resting on each other, or a beam on a pier narrower than it: every point of each box is at the other's edge.

Both are ordinary building scenes.

**Severity:** bug. The fix covers only a contact patch that lies wholly inside one face.

**Test.** Take the commit's `a_wheel_on_the_ground_takes_the_grounds_top_face_normal` and put the wheel with its axle across the ground's z edge: its tread spans `z ∈ [h_z − 0.1, h_z + 0.2]`, at the same seven lifts. Require every normal within 1e-9 of `+y`. Add the crossed planks at zero distance.

**The fix.** Take the face common to every point: the intersection of each point's set of faces. Points on the top face's interior and on its edges share `+y`. A single edge point, with two faces, stays ambiguous. Consider also refusing a face whose normal makes an obtuse angle with `found`, as a check.

**Otherwise sound.**
- A witness inside a box face implies that face's normal is the contact normal: a face-vertex or face-edge facet of the Minkowski difference. Edge and corner witnesses are excluded.
- The fix rotates nothing that `separation` recomputes, because separations are found again from the poses along the new normal. So it creates no energy.
- Thin boxes are safe, because `tol` scales with the largest half extent. A point on a thin side face whose coordinate comes within `tol` of a top face reads as an edge, which is conservative.

## 4. Pre-existing bug: `Frame::spread` loses the moment along collinear nodes when the nearest node has the highest index

**Where:** `crates/kn-structure/src/frame.rs:281-292`, which predates round 18. The port change routes every port's load through this function.

**The defect.** When the nodes picked are collinear (`J` singular), the moment the forces cannot carry is the part along their line. The axis is found as `node(near.last()) − node(nearest)`. When the nearest node is also the last of `near` in index order, that is zero, so `axis = 0` and `across = about`. Then:
- `stiffness = âᵀ J â = s (1 − cos²θ)`, where `θ` is the angle between `about` and the line;
- `rate = about / stiffness`;
- the forces carry `J rate = about⊥ / sin²θ`;
- `carried = about` is recorded, so nothing is left at the nearest node.

The result:
- the moment along the line is dropped;
- the moment across it is multiplied by `1 / sin²θ`;
- the frame is loaded out of balance.

At 45° the across part is doubled, and the moment along the line, `|M|/√2`, vanishes.

**Scenario.** A load near a line of parts whose nearest node is the last one picked: the end of a one-part-wide boom, a hitch on a single bar, a node-numbered ladder whose last rung is nearest. Scene I's chassis is two-dimensional around every port, so `J` is invertible there, and its numbers are unaffected.

**Severity:** a real bug in a function the weld tables now depend on, dormant in today's scenes.

**Test.** Three collinear nodes on x, numbered so the nearest to the load is the last. Spread a moment (1, 1, 0) N·m at a point beside them. Assert that the spread loads' resultant moment about the point equals the applied one, to 1e-12. The fix is to take the axis from any two distinct picked nodes, not from `last − nearest`.

## 5. Risk: the screen's `GUARD` is absolute in utilisation, but the table's error scales with the largest load

**Where:** `crates/kn-structure/src/influence/screen.rs:11` and `:75`.

**The defect.** `GUARD` is 1e-8 of utilisation, decided against `|u − 1|`. Its own doc measures the table's agreement with the direct solve as 5e-10 "of the largest load" before breaks and 5e-9 after. A weld near ultimate, in a frame whose largest weld is far past it, carries an error of that size relative to the peak. With equal sections that is `5e-9 × U_peak` in utilisation:
- `U_peak = 3` gives 1.5e-8, already past `GUARD`;
- before #59 was fixed the peaks reached 43.8.

The rounding of `combine` also scales with `Σ |cⱼ| U(Rⱼ)`, the beam's bound, not with `U`. The `Common` groups exist because those terms nearly cancel.

So a weld within about `5e-9 × U_peak` of 1 can be decided differently by the table and by the direct solve. That is a different break set from a different code path for the same load.

**Severity:** risk. The direct solve is not more correct, but the module claims the two agree on every decision outside `GUARD`.

**Test.** On the test plate, scale a case so the peak is 10 and one other weld is at `1 ± 3e-8` of ultimate. Require `check` to return `Ambiguous`, or the same overloads as the direct solve. **The fix:** pad the band by the beam's bound, `|u − 1| ≤ GUARD × max(1, bound_b)`.

## 6. Pre-existing risk: a re-split body's welds go unchecked for 480 steps

**Where:**
- `crates/kn-stress/src/scenes/vehicle/train.rs:319` (`let (_, table) = frames.frame(f)?;`);
- `groups.rs` `FRAME_DELAY` (#57).

After a break, `resplit` points the body at a new frame slot that stays `None` until `take_up`, 480 steps later. Until then `weld_loads` skips the body entirely. That is 2 s without a weld check, right after a break, when a cascade is likeliest.

The tables did not cause this, but it is the "stale after topology change" case: not a stale table, a missing check.

**Test.** Break a weld at step `n` in a chassis loaded past ultimate elsewhere. Require a check of that body within its watch's period, for example by keeping the old frame and its Woodbury `cut` until the new frame is taken up.

## 7. Nits

1. **`ports.rs:47`:** "no two ports share a load" holds only while each port's reach is below half the distance between ports. After a re-split removes the nodes near two close ports, both reaches grow and can overlap. The first port listed takes the load. Statics are unchanged, so this is only the doc.
2. **`Influence::cut`** (`cut.rs:90`) takes "the intact frame it was built on" but cannot check it. A table with no fingerprint of its frame (its node count and a hash of the beams) would refuse a wrong frame instead of returning wrong loads silently. It is unused in production today.
3. **The new pivot search** (`dense.rs`, 13a9f10) starts at `high = −∞` and includes row `j` in the loop. If row `j`'s share is NaN, the new search picks the next finite share, where the old one kept `j`. The two agree on finite input, so scene A's hash is unaffected. With NaN, the "bit for bit" claim does not hold.
4. **`set_thread_start`** (`pool.rs:42`) checks that no pool exists, then sets the handler. A pool built on another thread between the two misses it. Only a first-step race, harmless in the harness.

## Answers to the brief

**The weld-table port: is it exact, and is the screen conservative?** Yes, apart from finding 5.
- Utilisation is absolutely homogeneous and subadditive in the load. Checked in `member.rs:164-201`:
  - `|axial| + bending` is a sum of absolute values;
  - the fibre term is the Euclidean norm of two non-negative subadditive terms;
  - the web term is a sum;
  - the maximum of these is subadditive.
- So `Σ|cⱼ| U(Rⱼ)` bounds every beam, in any basis, including the `Common` one.
- The tile and beam skips use `min(peak, 1)`, so a skipped beam can be neither the peak nor an overload.
- The decision between the second and largest overload is guarded only when two beams are past ultimate.
- Polarisation (`Q(eᵢ+eⱼ) − Q(eᵢ) − Q(eⱼ) = 2Qᵢⱼ`, weighted by `ωᵢωⱼ`) is right.
- The Woodbury update uses the element's own `from_rotation_arc` frame, so the release basis and the load components match.

**"A load near a port is spread at the port": a model change?** Statically it is not: same resultant, same moment about every point.
- It changes only which nodes the equal-weight RBE3 spread uses.
- A captured load is at least half the port's nearest-node distance from every node. It could never have been a single-node concentration in the old spread either.
- It cannot hide a concentration that the old spread showed, beyond the RBE3 idealisation the spread already made.
- Contact loads within a port's reach are moved too. In scene I none can be: the axle ports are about 0.5 m below the chassis and the eyes 0.25 m beyond its ends, against reaches of about 0.25 m and 0.15 m.
- The real hazard on this path is finding 4.

**Stale tables after topology changes?** Tables are keyed by parts, welds and ports, so a re-split builds a fresh one. Nothing reads a stale table. What is missing is the 480-step check gap (finding 6) and the lack of a frame check on `cut` (nit 2).

**92a675a: can it pick the wrong face?**
- At edges and near-corners it does not: they are excluded.
- Rotated boxes are handled: the check is in the box's own axes.
- Thin boxes are conservative.
- It creates no energy, because separations are recomputed along the chosen normal.
- Its gap is the opposite one, finding 3: it gives up too easily, and the giving up is the old degenerate path.

**Clusters and the chain cursor: is the deferred push always flushed before a read that needs it?**
- Yes for general rows (`join_cluster` commits on `general`).
- Yes for a friction pair split across links (`solve.rs:377-378`).
- Yes for the blocks and the flush (`solve.rs:412-414`), for a change of tree, and for the same handle twice.
- No for a marked child inside an up-step cluster (finding 1).
- Determinism holds. The chain is per `Part`, its order follows the rows, and the warm start's stable sort keeps each tree's sources in row order.

**Review 17, finding 1 (weld moment against speed of travel).** The reproduction is faithful.
- `add_joint(top, foot)` grafts the foot under the top (`topology.rs:133-171`), so the foot is the second rider.
- The weld's load is the foot's balance (`composite.rs:69-93`), and that includes the foot's floor impulse.
- The frictionless glide at 12 m/s, detection at 1 and 4, composites on and off, would show the predicted 0.98 N·m about z.
- The 1e-9 agreement therefore refutes it.
- The plate variant's 1e-3 bound is loose but still a thousandth of the defect.

**Review 17, risk 4 (reach).** The reproduction is not faithful (finding 2), and the risk is open.
