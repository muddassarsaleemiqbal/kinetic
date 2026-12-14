# Round 20 core review

Static review of `22a9861..d4597ca`. Locations are under `crates/` at `d4597ca` unless stated. No builds or tests were run. The numbers are hand calculations unless attributed to §36.

Summary: exact latency has two real holes. A store's contents change outside the stamp tracking. A skipped part's steady elements skip their commit even after the commit moved that part's potentials. The debug check cannot see either: it compares one scalar, and it cannot detect a false `steady` at all. The three-solve refinement contracts, but for slender ball subtrees it is far from converged. The stop's end-rate rule cannot carry a joint past a stop at a step's end. #94's fallback does not hide non-convergence. Three more tests were switched off this round.

---

## 1. Bug: a store's contents bypass exact latency

`kn-net-core/src/network.rs:417–437` (`move_stores`), `kn-net-fluid/src/tank.rs:78–102,117–119`, `kn-net-core/src/network/latency.rs:11–24,153–171,237–303`.

**The defect.** `Tank::eval` reads `self.contents` through `head()` and `flow()`. `move_stores` writes `contents` with `set_store` after `commit_elements`. That is outside all three paths latency watches:
- `get_mut` and `set_motion` call `touch`, but `set_store` does not;
- the commit compares stamps before and after `commit` only, and runs before `move_stores`;
- `latent_ctx` only covers the step and the frequency.

The module documentation's list of "what a part's solve reads" leaves stores out.

**What goes wrong.** A tank fitting in a latent part is skipped while its head moves. Its commit is not steady, so it still runs every step: `moved += OUTLET·(p_old − head_new)·dt`. That puts oil into the store, or takes it out, through a node whose balance nothing solved. Volume is not conserved.

The stale state is also hidden:
- `choose_skipped` sets `residual_here = Some(c.residual)`, the residual of the last real solve;
- so the commit's `newton_where` treats the part as idle and never checks it;
- and `imbalance` reports the stale number.

**Concrete scenario.** Scene E or scene A's `machine/oil.rs`: one tank store with a fitting per line, each pump group its own part (the files say so).
- Group 1 is quiet: valves centred, hose companions settled bit for bit, so it is latent.
- Group 2 extends a cylinder and draws oil, so the shared contents fall every step.
- At 5 L/s on the 2 m² tank the head falls about 0.085 Pa a step. After 10 s that is about 200 Pa.
- Group 1's suction and return nodes still hold the old head. Each of its fittings creates about 2e-5 m³/s of oil that never existed.
- When group 1 is next solved, its pressures jump by that amount.
- With latency off, every step is solved against the new head.

**Severity:** bug. It breaks volume conservation, and the result differs from latency off. No gate covers stores: D is AC, C is a DC harness and the fuzz circuits are DC.

**Test.**
- Two parts on one store. Part A is a fitting, a linear orifice and a closed volume, left quiet until latent. Part B is a fitting and a constant 1 L/s draw.
- Run 2,400 steps with latency on and off.
- Require store contents and A's node pressure to agree with latency off (the C or D gate's tolerance), and `latency_misses() == 0` in debug.
- Also require A's fitting `moved` to equal its network flow times dt every step.

**Fix direction.** `touch` each store element before `set_store` (or compare its stamp across `set_store` and unready on change). Or treat an element with `store()` as never latent.

## 2. Bug: a skipped part whose commit moved it keeps its steady elements' old readouts

`kn-net-core/src/network/latency.rs:240–260`, `network/ports.rs` `correct_for_motion` (about lines 168–200), `network.rs:369–400`.

**The defect.** `commit_elements` skips a steady, untouched element's commit whenever `c.skipped` is true. But `c.skipped` was decided at the solve and is never cleared. Two things in the commit can move a skipped part's potentials before its elements commit:
1. **`correct_for_motion`.** When a port's mean rate differs from its line's rate, it shifts `x` along the kept line. It calls `c.unready()` but leaves `c.skipped` set.
2. **The commit's Newton finish.** `set_motion` cleared `residual_here`, so the part is not idle and can be finished. `picked && last_iterations > 0` unreadies it, again leaving `skipped` set.

In both cases every steady element still skips its commit at the new potentials:
- `Line::currents`, `Load` voltages and currents, `Transformer::currents`, `Fault::currents`;
- DC `Resistor`, `Switch` and `Diode` readouts, and a heat `Conductance`'s flow.

These keep the previous step's values. Only the dirty generator commits at the moved `x`.

**Concrete scenario.**
- A generator, line and load part runs at constant shaft speed until it is skipped.
- Then a load torque on the shaft starts. In the coupled stepping this step's present rate is still last step's (bit for bit), so the part is skipped at the solve.
- The mean rate handed over before the commit differs, so `correct_for_motion` moves `x`.
- With latency on, `Line::currents()` for that step is the old current. With latency off it is the corrected one.
- This happens at the onset of every mechanical transient.

**Why the gates miss it.** Protection is unaffected: breakers and fuses are not steady and always commit at the corrected `x`. But the gates compare `element_flows`, which is `eval` at `x`, not the committed readouts. The D gate and the C gate cannot see this. The design says "exact".

**Severity:** bug. Any game logic, meter or relay that reads a line's or load's committed current gets a stale reading for one step.

**Test.**
- Scene D at ×1. Inject a change in one generator's commit-time rate only (present rate unchanged).
- Compare every `Line::currents()`, `Load` and `Transformer` readout with latency on and off at that step, within the gate's tolerance.
- Add the readouts, not just `element_flows`, to the D and C gates.

**Fix direction.** Skip a steady commit only if the part is still latent at commit time. For example, clear `skipped` (or set a `moved` flag) in `correct_for_motion` and wherever the commit's finish picks the part.

## 3. Risk: the debug check is weaker than documented

`kn-net-core/src/network/latency.rs:159–167,201–203`, `network/component.rs:329–345`, `network.rs:28–32`.

**(a) It compares a single scalar.** `scaled_residual` is the maximum over nodes of `|Σ flows| / tolerance`. Comparing that bit for bit only detects changes that move the largest node. Suppose a part's largest residual is at node 1 (1e-3 of tolerance) and an unseen change raises node 2's from 1e-6 to 1e-4. The maximum is unchanged, the part is skipped, and no miss is counted. Finding 1's tank head lands on whichever node it lands on, so whether the check fires there is luck.

**Test.** Build a two-node linear part with a deliberately wrong `stamp_key` (key constant, conductance changed) at the node whose residual is not the largest. Require `latency_misses() > 0`. This fails today.

**Fix direction.** Compare the full residual vector bit for bit (or a hash of its bits), not its maximum.

**(b) It cannot catch a false `steady`.** The docs (`Settings::check`, `latency_misses`) say it catches an element whose `steady` is untrue. It cannot. A falsely steady element's commit is skipped exactly when the part is skipped, so its state does not change and its residual does not change.

All current `steady` claims are true: I checked the AC line, load, transformer, fault and generator; the DC resistor, switch and diode; and the heat conductance and convection. But nothing would catch the first false one, for example an energy meter or a line with conductor heating marked steady.

**Test.** Run with latency on and off, committing every element in both, and compare every element's committed state, not just `eval`.

**(c) Release runs have no check, and no gate exercises hydraulics, heat or stores with the check on.**

## 4. Risk: three refinement solves are far from enough for slender ball subtrees

`kn-articulation/src/momentum.rs:100–127`, `dynamics.rs:161–171,278–281`.

**Convergence.** The update is `q̇ += (M+A)⁻¹ (Jᵀp − M q̇)`. Its error matrix is `G = (M+A)⁻¹A`. `G` is self-adjoint in the `M` inner product (`M G = (M⁻¹ + A⁻¹)⁻¹`), with eigenvalues `μ/(1+μ)` in [0, 1), where `μ` solves `A x = μ M x`.
- So it always converges in exact arithmetic and never diverges.
- But three solves leave `(μ/(1+μ))³` of the starting error.
- The code assumes `μ ≈ 1e-5`.

**The armature is large for slender subtrees.** The armature is `1e-8 · tr(I_A)/3`, where `I_A` is the articulated inertia about the ball. A heavy subtree hung through balls makes the transverse inertia huge while the axial inertia stays the link's own `½ m r²`.

| Case | Inputs | `μ` | Left after three solves |
| --- | --- | --- | --- |
| Rope segment under a hook load | 1 m steel segment, 20 mm diameter, 2.5 kg; 10 t hook ball-jointed below (mass ratio 4,000, within limits) | ≈ 0.53 | ≈ 4 % |
| At the engine's own limits | 5 mm rod (`SMALLEST_PART`), 1 m, 0.154 kg; 1,000 kg below | ≈ 14 | ≈ 81 % |

**What the leftover does.** It is finding 2's drag, back for slender links. The ball's relative rate is held through the substep, so each substep's change in the parent's spin about the link's axis leaks into the link's axial spin. That leak is `ρ³` of the change (≈ 4 % for the rope, ≈ 81 % at the limits).

Example: a crane slewing its jib from rest to 0.2 rad/s with a vertical rope of such segments. The top segment gains on the order of 1e-2 rad/s of axial spin that no torque applied, since a ball carries no axial moment.

**Momentum totals are kept.** By my reading the armature's reaction is an internal joint torque pair, so each solve applies exactly `Σ lack`. The error is in how the motion is distributed, not in the totals. This is unverified.

**Energy.** `take_momenta`'s documentation says the kinetic energy is "no more than the links' own" (`momentum.rs:88–90`). That holds only at convergence. `KE(q̇_k) − KE(q̇*) = pᵀ J e_k + ½|e_k|²_M` has no definite sign. The join test passes only because two equal spheres have `μ ≈ 0`.

**Severity:** risk (a bug for rope and hook rigs). There is no convergence check: the loop always runs three times.

**Tests.**
- Rerun `a_rotor_on_a_ball_at_its_centre_keeps_its_own_spin` with the rotor replaced by the 5 mm × 1 m rod carrying a 1,000 kg sphere on a ball at its far end. Spin the carrier up about the rod's axis. Require the rod's axial angular momentum to stay within 1e-9.
- Run `joining_two_moving_bodies_keeps_their_momentum` with a slender ball-jointed subtree, and check energy.

**Fix direction.** Iterate until `|Jᵀp − M q̇|` stops falling (Moler's stopping rule, which the latency code already uses). Or scale the armature by the smallest, not the mean, principal inertia.

## 5. Bug (rules): three more tests switched off, and one regression guard emptied

`kn-physics/src/tests/momentum.rs:72,98`, `tests/split.rs:113`, `tests/branches.rs:157–163`.

**Switched off.** `CLAUDE.md`: "A failing test is fixed or deliberately deleted, saying why. It is never switched off." Round 19's review flagged #92's `#[ignore]` (finding 8). This round kept it and added three more `#[ignore = "#91 …"]`:
- `a_free_jointed_triangle_keeps_its_angular_momentum`;
- `a_hinge_striking_its_stop_keeps_the_angular_momentum`;
- `a_spinning_pair_keeps_its_angular_momentum_on_its_first_substep_on_the_stop`.

Each should either be deleted with its reason recorded, or rewritten as an active test of what holds now: for example, the loss bounded by `C h²` with the measured constant, which also proves the `h²` claim.

**Emptied guard.** `a_block_across_trees_leaves_the_later_branch_blocks_solved_again` guarded the stale-block propagation across trees: split against exact within 0.1 %. It now requires only that both rates are under 1e-9. The new `Kind::Limit && (lambda > 0 || p < 0)` clause in `block.rs:178–182` re-solves this block whatever the `touched` logic says, because its stop pushes. So the test would pass with the cross-tree propagation broken. The old assertion did need changing, because it encoded the energy-making rate. But the regression it was written for is now unguarded.

**Test.** The same beam-and-arms rig with the later branch's block holding a non-stop row (a contact, or a stop that does not push) whose answer depends on the beam's motion. Compare split against exact.

## 6. Risk: the coupled-stop screen reads only the coupled trees' open-chain response

`kn-constraint/src/reach.rs:121–158`.

**The defect.** The responses `M⁻¹Jᵀ` come from each coupled tree alone, through `propagate`. Other rows in the same island redirect a coupling's push:
- a loop joint to another tree;
- a loop inside the tree;
- contacts.

**Concrete scenario.** Two world-rooted slider trees, P and A, joined by a loop ball. A has a stop 0.12 m ahead, outside the 0.1 m margin. Coupling `P − 10 D`, with D 1,000 kg at −8 m/s.
- The block solve moves A with P, at about 80 m/s × h ≈ 0.33 m in a 240 Hz substep.
- A is in neither of the coupling's trees and its own rate is zero, so the screen forms no stop row for it.
- A passes its stop.

This is the round 16 review's finding 4 again, one hop further.

**Severity:** risk. **Test:** that rig. Require A ≤ 0.12 m + 1e-9 after each step.

**Fix direction.** Include every tree in the island that is joined to a coupled tree by a loop row, or form stop rows for every limited joint in an island that holds a coupling.

## 7. Nit or risk: the stop's end-rate rule cannot carry a joint past a stop at a step's end, but can end a substep moving into a nearer stop than its row allows

`kn-constraint/src/block.rs:121–139,170–182`.

**Why it cannot pass at a step's end.** For a stop that did not push and stands clear (`λ = 0`, `p ≥ 0`), relaxing keeps `r = v + c/h` with `c` as built.
- Positions are not moved after relaxing.
- The next substep builds its row from the new positions. A joint past its stop then has `c < 0`, so a row always forms and the projection takes the overlap out.
- `lambda` includes the held impulse (`stop_row` sets `lambda = held = kept`), so a stop loaded through the free motion counts as pushing and reads `p`.

**What can happen.** When another row in a stale block pushes the joint toward the stop during relaxing, the substep can end at approach rate `c/h` while only `p < c` is left.
- The next free motion overshoots by `c − p`.
- The stop acts a substep late, as an inelastic impact plus a projection.
- That is a small energy loss, never a gain or a pass.

**Test.** The finding-6 rig plus a second row in A's block that changes in relaxing (a contact on A's tree that an earlier block touched). At every substep's end, assert the rate toward the stop ≤ `gap/h + 1e-9`.

## 8. Nit: a join with frames up to 1 mm apart moves the child after its momentum is read

`kn-physics/src/world/topology.rs:114–131,141–216`.

`frames_meet` admits 1 mm and 1 mrad. The graft puts the child where the joint says, so its centre moves by up to `d` after `momenta` were read. Angular momentum about a fixed point then changes by `d × p_child`. With 1 kg at 1 m/s that is up to 1e-3 kg·m²/s against the test's `L0 = 0.5`.

Linear momentum and the energy bound are unaffected. The documentation says the join keeps momentum "about any point"; that is exact only when the frames meet exactly.

**Test.** The join test with the child offset 0.9 mm. Either assert `|ΔL| ≤ |d × p_child|`, or carry the snap into the target.

## 9. Nit: #94's fallback does not hide non-convergence, but waits for 80 % of the budget

`kn-net-core/src/network/component.rs:459–472`.

**Why it cannot hide non-convergence.** The fallback only makes the linear flows be evaluated afresh. That is the exact residual, not an approximation. The convergence test (`small && r ≤ 1`) is unchanged. A genuinely unconverged circuit still fails and still reports as unconverged.

**The cost.** It switches on only at `it ≥ max − max/5`, which is iteration 80 of 100. So a circuit that alternates pays at least 80 Newton iterations each step it alternates. `circuit_200082_converges` asserts only `is_ok()`, so a return to 99 iterations would pass unnoticed.

**Suggestions.**
- Switch on at the second cached, in-tolerance, not-small iteration (the alternation itself), not on the budget.
- Assert an iteration ceiling in the test.

---

## Answers to the brief's questions

- **Paths latency does not see:**
  - stores (finding 1);
  - motion correction and the commit's finish after a skip (finding 2).

  Time has no place in `Ctx`. So a time-dependent source, a thermostat or a timer has to change in its commit, and it is not steady, so its stamp is compared at each commit: safe. The ports' `set_motion` path is covered by `touch` and the keyed `rate`. The keyed elements' keys (breaker, switch, fault, generator) cover everything their `eval` reads; none has a setter for the unkeyed fields.
- **Is the debug check strong enough?** No (finding 3).
- **Protection timing:** unchanged beyond rounding. Breakers and fuses are not steady, so they commit every step at the part's potentials. A latent linear part's potentials differ from a re-solve only by one refinement step's rounding, so a trip right at its threshold could in principle move by a step (the D gate saw none).
- **Determinism:**
  - The racy `changed` read in `commit_elements` decides only which elements are tracked, not the outcome.
  - `schedule` sorts by `(hot, cost, index)`.
  - Each part's solve is independent.

  I found no thread-count dependence.
- **Iterative-refinement remap:** it always converges, but three solves are not enough when `μ` is near or above 1 (finding 4). It is not shown to bound energy short of convergence.
- **The stop's end-rate fix:** it cannot carry a joint past a stop at a step's end (finding 7).
- **The inelastic join:** linear momentum and the energy bound hold for well-conditioned trees. Exact angular momentum needs the frames to meet exactly (finding 8). The energy bound needs the refinement converged (finding 4).
- **#94's fallback:** it cannot hide non-convergence (finding 9).
