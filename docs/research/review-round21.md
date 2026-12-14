# Round 21 core review

Static review of `d4597ca..0d744a9` (13 commits) in `kinetic-rebuild`. Locations are under `crates/` at `0d744a9` unless stated. No builds, tests or benches were run. Numbers are hand calculations unless attributed to §37 or a commit message, and every "before/after" figure from the round is taken on trust.

Summary:
- The detection port holds up. Every edit or move that can change a pair with no awake side bumps `edits` or `moves`, or changes the sleep mask. The schedule's invariants are checked once, when it is made, and nothing they depend on changes until the epoch or the mask does.
- The pile port's sleep window has one real defect: its `rest_age` clause ignores how far the tree went.
- The pour rule is the weakest part of the round:
  - its static check does not depend on where the extra weight sits, so it cannot see tipping or friction moving between supports;
  - it never checks a decrease;
  - its weld bound assumes one load direction.
- The review-20 fixes are real and each comes with a test. The #91 bounds are honest. The revert of finding 9 is correct.
- §37's performance claims are thinner than they read. Scene I is said to be "unchanged" because its networks "were not touched", but they were: it carries scene E's tank hydraulics ×16.

---

## 1. Bug (important): the pour rule's static check does not depend on where the extra load acts, so it cannot see tipping, and the total change is unbounded

`kn-physics/src/world/reload.rs:137–222` (`extra_loads`), `:225–259` (`holds`), `:65–67` (the rate rule).

**The defect.** The extra weight `E` is shared among the supports below in proportion to the normal loads they carried at sleep (`e * w / whole`). Each tree that carries extra is then checked in two ways. Neither depends on where on the tree `E` acts:
- **Contacts.** The friction ratio is read from the impulses at sleep, and `e` never enters the comparison (`:236`). The module's argument, "a load scaled on the same contacts keeps that ratio", holds only when the new load has the same distribution as the old one.
- **Moments.** Nothing checks the tree's moment balance on its contacts. A contact cannot pull, so a free tree whose supports would have to pull to carry the new load tips over in reality. The check sees only positive normal shares.

The rate rule is relative to the mass *now* and measured since the last quiet change. A pour can therefore go on for as long as the caller likes: at 0.99 %/s the mass doubles in about 70 s and grows a hundredfold in about 465 s. Nothing caps the change since the tree fell asleep, so the static model has to stay valid however far the load has moved from the sleep state.

**Concrete scenarios.**
- **A cantilever tips.** A 20 kg, 1 m plank (its own free tree, no welds) lies on a block with 0.6 m on the block and 0.4 m overhanging, so its centre is 0.1 m inside the edge. A 2.5 kg bucket (a lone body, not a rider) sits on the overhanging end, and everything sleeps. The plank tips about the edge once `m_b · 0.4 > 20 · 0.1`, at `m_b = 5 kg`: double the bucket's mass, which a 0.9 %/s pour reaches in about 77 s. In the check:
  - the bucket passes all of `E` to the plank, because the plank is its only support;
  - the plank has no member joints and its friction ratio is about 0, so it "holds";
  - the plank sleeps with an arbitrary load on its overhang and stays level until something touches it.
- **A ladder slips.** A plank leans against a wall as a ladder (friction at the foot, at sleep about 0.5 of its cone with its weight at mid-length). A bucket resting near its top is filled to ten times the plank's mass. The friction the foot needs rises toward `(W/2 + P)/(W + P) · cot θ`, close to twice what it needed at sleep. The ratio the check reads is the one from sleep (0.5), so the ladder stays asleep past its slip point.

**Test.** The cantilever above, the bucket filled at 0.9 %/s. The group must wake before the bucket reaches 5 kg.

**Fix direction.**
- Cap the quiet change since sleep, for example at 10 % of the mass at sleep (`Reload::slept`), and wake past it. Small changes are what the statics can bound.
- For a free tree that carries extra, check that the new resultant (the sleep-time contact loads plus `E` at the changed body's centre) lies inside its supports' polygon and that no support's share goes negative.
- Scale the friction margin by `E` against the load at sleep instead of reading the ratio alone.

## 2. Bug (important): a mass that falls is never checked

`kn-physics/src/world/reload.rs:118`, `extra_loads` `:150–156`.

**The defect.** `set_mass_quietly` accepts a slow change of either sign, and the module documentation says "a change". But `check_reloads` checks only trees with `e > 0.0`. A negative `e` does pass down to the supports in `extra_loads`, but then it is never compared with anything. A body that empties slowly never wakes anything.

**Concrete scenario.** A plank balanced on a pivot block carries a 50 kg box on one end and a 50 kg bucket on the other, and everything sleeps. Drain the bucket at 0.9 %/s. In reality the plank tips once the bucket has lost enough that the box's moment wins. That is after the first few kilograms, since the plank sat balanced. Here the bucket and the plank stay asleep until the bucket is empty, with the box levitating on a level plank.

The same happens to a counterweight being emptied, and to a hopper discharging on one side of a frame that rests on contacts.

**Test.** That see-saw, the bucket drained at 0.9 %/s: the plank wakes within the first 2 kg. A decrease check sits naturally beside `a_slow_pour_leaves_a_sleeping_box_asleep` in `tests/pour.rs`, which has no case where the mass falls.

**Fix direction.** Check every tree with `e != 0.0`. The moment check of finding 1 covers a drained counterweight. The weld bound already handles a sign change once `bound` takes `|e|` (finding 3).

## 3. Bug (medium): the weld bound's force term assumes the change is `−e·up` into the child, which is false when the tree rests on the child's side

`kn-physics/src/world/reload.rs:262–296` (`bound`), module documentation `:16–18`.

**The defect.** `bound` grows each force component to the larger of `load` and `load − e·up` (via `wider`). This assumes the joint's load into its child changes by exactly `−e·up`. That is true when the extra weight is on the child's side and the support is on the parent's side, or for a world-fixed root.

For a *free* tree resting on contacts it is reversed when the support is under the child and the extra weight is on the parent's side. The joint then carries the extra the other way: the change into the child is `+e·up`.

The moment term uses `away`, which grows the magnitude whatever the sign, so it is sound. The force term is not.

**Concrete scenario.**
- A free welded tree: the root is a beam resting on two trestles, and the child is a hanger welded under it carrying a bucket that the pour fills.
- The weld's load into the hanger at sleep is about `+W_h·up` (it holds the hanger up).
- After the pour the true load is `+(W_h + e)·up`, but `bound` gives `wider(W_h, W_h − e)`. That is `W_h` until `e > 2W_h`, and `e − W_h` after: an underestimate by `2W_h` in exactly the component a hanger's weld is sized for (tension).
- The moment bound uses the farthest reach of *all* the tree's bodies, including the beam, so it probably wakes the tree anyway. But the documentation calls the force "exactly −Δm g" and the result a bound, and neither holds.

**Fix direction.** Grow each force component's magnitude by `|df|` with `away`, as the moment's are. Correct the module documentation at `:16`.

## 4. Bug (important): the sleep window's `rest_age` clause reads any tree as still at the update where it leaves its range, however far it went

`kn-articulation/src/rest.rs:74–75` (`in_range`), used by `speed` (`:35–38`) and the sleep update (`kn-physics/src/world/sleep.rs:61–79`).

**The defect.** `in_range` is
`excursion(t) <= SLEEP_RANGE || (t.rest_age >= WINDOW && t.rest.len() == t.links.len())`.

`renew` restarts the window whenever the excursion passes 2 mm. So at every update but one, the second clause adds nothing. At that one update (the first after a tree whose window has run 0.5 s or more moves away) it says "still" *whatever the excursion is*, and `speed` then reports the tree as not fast. The documentation says the clause means "an average under 4 mm/s". The code never divides the excursion by the window's age, so a tree that sat for 0.6 s and then jumped 50 mm counts as still.

**What goes wrong.** For that update:
- The tree is not *blocking*, so its neighbours are not held, and `blocking_last` misses it, so `wake_quiet` does not wake the sleepers it moves beside.
- If its own `still_time` had reached `SLEEP_TIME` while it was awake but not held, and no heavier awake tree is in a pair with it, it falls asleep mid-motion with its velocity zeroed. Two conditions give it that `still_time`:
  - the mass rule kept it awake beside a heavier awake tree;
  - it sat beside a still, driven tree.

**Concrete scenario.**
- A 1 kg box rests against a parked machine whose arm holds a constant drive. The arm is never ready, never fast and not poked, since its drive is not set again. The box cannot sleep beside it (mass rule), so the box's `still_time` and `rest_age` keep growing.
- A thrown block knocks the box away at 3 m/s. With scene H's `detect_steps = 4`, the next sleep update comes up to 4 steps later, after the box has gone about 50 mm and left the pair list of both the block and the arm.
- At that update:
  - `fast = false`, from the clause;
  - `held = false`, since it is in no pair;
  - its group is ready, since `still_time` is already past 0.5 s;
  - the mass rule has no pair to apply.
- The box falls asleep in the air, frozen, until something touches it.
- Even without the freeze, a tree a third body knocks reads "not fast" for one update. With the toucher rule's `still_time == 0` guard (finding 10), it cannot wake the sleepers it then strikes for up to `detect_steps` steps.

**The same function also aliases rotation.** `excursion` bounds a turn by `π sin(θ/2)` (`:61`), which holds only for `θ ≤ π`. A link spinning about a fixed centre by close to a whole turn per sleep update reads close to zero.

At `detect_steps = 4` the updates run at 60 Hz, so a rotor at 3,600 rpm (a two-pole 60 Hz machine coasting) makes one turn per update. The window clause then lets it count as still although `fastest_point` reads metres a second. An undriven coasting flywheel or rotor at a commensurate speed can be put to sleep and stopped dead.

**Test.** A tree held awake 1 s by the mass rule beside a heavier, driven, still tree, then given 3 m/s away from everything: it must read fast at the next update and must not sleep. A free hinge rotor on a fixed frame coasting at 60 rev/s with `detect_steps = 4` must not sleep.

**Fix direction.** Make the clause what its documentation says: `excursion(t) <= SLEEP_RANGE * max(1, rest_age / WINDOW)`, an average speed under 4 mm/s since the window started. Keep a cap on `fastest_point`, for example 0.5 m/s, above the 41 mm/s phantom velocities, beyond which the window cannot overrule the velocity. For rotation, accumulate `|ω| dt` per link over the window instead of comparing orientations.

## 5. Claims (medium): "I unchanged: its networks were not touched" is wrong, and the A/I/G comparisons are weaker than stated

`docs/decisions.md` §37, Results. The fix that matters is `kn-net-core/src/network.rs:433–460` (`move_stores`, d645662). Scene I builds scene E's rig at 16 times: `kn-stress/src/scenes/vehicle.rs:37`, `hydraulics::build(..., 16 * k, ...)`.

**Scene I's networks were changed.**
- Scene I carries scene E's hydraulics, all on one tank store.
- Since d645662, every part with a fitting on a store whose contents changed is unreadied at every commit.
- The new E gate states that the tank moves every step, so *no part of E is skipped* (`gate/tests.rs:36–41`). Before the fix, some were (wrongly).
- So I's 16× hydraulics lost all of their latency skips this round. Finding 2's fix (57bae7d) also changes every coupled network's commit, I's included.

**What the measurement can and cannot show.**
- The alternated pairs for I (19.8/23.8 against 19.5/24.4 ms) spread by about 20 % within each binary. A change smaller than that cannot be seen, so "unchanged" means "no change above about 20 % was resolved".
- The same holds for A (6.08/4.96 against 5.66/5.04): its `machine/oil.rs` is also on a store, and finding 6 added stop rows to every coupled island.
- The round reports no skipped-part counts for A, E or I before and after. Those counts would have shown the change directly, without timing noise.

**Scene G's speedup is quoted narrowly.**
- "2.3–2.4×" pairs run 1 with run 1 and run 2 with run 2. The cross pairs give 6.12/3.03 = 2.0× and 6.87/2.51 = 2.7×, so with n = 2 a side under two concurrent builds, the honest range is 2.0–2.7×.
- The two binaries also simulate different trajectories (every scene with contacts at rest changed its hash), so the speedup includes the physics now putting more of the pile to sleep. That is the intent, but it is not a like-for-like timing.
- G at rest, 1.31–1.61 ms a step against the `detect` spike's 0.643, is put down to load and not checked.

**Fix direction.**
- Report `skipped_parts` summed over a fixed run of A, E and I at d4597ca and 0d744a9: one deterministic number each.
- Correct §37's "its networks were not touched".
- Quote G as a range over all pairs.
- Re-run the A/I pairs when the machine is quiet before calling them unchanged.
- Note in §37 the design consequence of finding 1: latency now gives nothing to any hydraulic circuit on a shared tank while oil moves, which is the normal state of a working machine. That bears on the plan's next lever for scene I.

## 6. Risk (pre-existing): finding 6's fix covers islands with a coupling only; a loop joint or a contact still carries an unread joint past its stop elsewhere

`kn-constraint/src/rows.rs:195` (`let coupled = !m.couplings.is_empty()`), `joint_rows`.

**The defect.** The comment at `:189–194` gives the mechanism: a push passes through a loop joint or a contact to joints whose own free motion does not show it. The rule now gives stop rows to every joint in an island *with a coupling*. An island with no coupling still gives a stop its row only when the joint's own free motion ends within `LIMIT_MARGIN` (0.1 m) of the stop.

**Concrete scenario.** Take the round's own `looped_rig`, but with no coupling. Carriage P (1 kg) is joined by the loop ball to A (1 kg, stop 0.12 m ahead), both at rest. A 1,000 kg block strikes P at 30 m/s (a contact, so P's free motion shows nothing). In the substep's solve:
- the contact gives P about 30 m/s;
- the ball drags A with it;
- A moves about 0.125 m in a 240 Hz substep, through a stop that had no row, because A's own free motion was zero.

This was true before round 21 as well, but finding 6's reasoning applies to it directly.

**Fix direction.** Give stop rows to every joint in an island that holds a loop joint or a contact with a body faster than `LIMIT_MARGIN / h`. Or simply to every joint in any island with rows: they are speculative and push nothing until reached, and §37 measured no cost for the coupled case on A.

## 7. Risk (low): the revert of finding 9 is right, but what it uncovered about #94's fallback is not followed up

`kn-net-core/src/network/component.rs:489–495`, `kn-stress/src/fuzz/tests.rs:6–20`.

**The revert is correct.** It is the exact inverse of e62cb98, the round-20 test added for 12 iterations is removed with it, and seeds 300034 and 300058 are kept. `run(seed, false)` runs the full `STEPS` twice and compares the hashes, so both are real tests: by the commit message they fail with e62cb98's rule. That claim was not re-run here.

**What remains.**
1. With fresh stamps from the second wobble, those two circuits stall at a residual of about 1.1e-4, past the limit. So "fresh at every stamp" is *not* a convergence guarantee. The 80 % rule holds them only because they converge on the cached/fresh alternation before iteration 80. A circuit that alternates past iteration 80 *and* stalls the way these do under fresh stamps would fail, and #94's fallback would not save it.
2. Nothing pins circuit 200082's cost: it is back to up to 83 iterations a step, and a regression to 100 would pass `circuit_200082_converges`.
3. e62cb98 was committed without the circuit fuzzer, which found the regression only at the remeasure. A change to Newton's stopping rule should run the fuzzer before it is committed.

**Fix direction.** Add a test that forces fresh stamps from iteration 1 on seeds 300034 and 300058, and find why they stall at 1.1e-4: is the tolerance below the fresh evaluation's own rounding floor? Add `most <= 90` iterations a step to `circuit_200082_converges` as a ratchet.

## 8. Test (low): the join test no longer covers the moving parent, and does not assert "by nothing after"

`kn-physics/src/tests/split.rs:144–197` (0700db6).

**The defect.**
- **The moving parent is no longer covered.** Before 0700db6 the moving sphere was `a`, the joint's parent, and `b` was at rest. To test finding 8 the roles were swapped, so the moving body is now the child for both `off = 0` and `off = 0.9e-3`. The parent-moving join, the case round 19's finding 3 was about ("the graft gave both the first's velocity"), is no longer exercised.
- **"By nothing after" is not asserted.** The documentation says the angular momentum moves by at most `d × p` at the join "and by nothing after". But the same `snap` allowance (`:192`) is applied at "step 0" and "step 1", so a drift of up to `off·m` per step after the join would pass.

**Fix direction.** Run both orientations at `off = 0`. For `off > 0`, assert the join's change against `d × p` and each later step's change against 1e-12.

## 9. Test (low): the new scene E gate checks no skip

`kn-stress/src/gate/tests.rs:36–41`, `gate.rs` `hydraulics`.

**The defect.** As its documentation says, after finding 1's fix no part of E is ever skipped. Its assertion `(0.0, 0.0, 0)` therefore compares two runs that do the same work. It guards against a regression in the store path's unready, but it says nothing about latency on a store-bearing network. The only test with a skipped part on a store is `kn-net-fluid/src/tests/latency.rs`, which has two parts at rest for 2 s.

**Fix direction.** Add `assert!(g.skipped > 0)` to a variant with a phase in which the pumps idle and the tank's contents stop changing bit for bit. Otherwise state in the gate's name that it checks the non-skip path.

## 10. Risk (low, pre-existing): a toucher must have `still_time == 0`, which lags by up to `detect_steps`

`kn-physics/src/world/sleep.rs:236`.

**The defect.** `wake_touched` skips a toucher whose `still_time != 0`. `still_time` is reset only at the sleep update, every `detect_steps` steps. A tree that was counting toward sleep and is then set moving (knocked by a third body, finding 4's case) strikes sleepers as walls, without waking them, until the next update.

At `detect_steps = 1` this costs at most a step. At 4 (scene H) it costs up to 4 steps, about 12 mm of motion at 1 m/s, absorbed by an immovable wall. The same guard existed before round 21 (`d4597ca:…/step.rs:371`), but the tree-by-tree rule makes a nonzero `still_time` on an awake tree common: every awake tree that is not held counts.

**Fix direction.** Gate the toucher on its speed at the contact alone, or on `fast` / `poked`, not on `still_time`.

## 11. Nits

- **The pour rule's first change is far below 1 % in one go.**
  - Where: `reload.rs:65`.
  - The defect: the first quiet change after sleep gets `since = 1` step, so it may be at most 1 % × h, about 4e-5 of the mass at 240 Hz. Only later changes are measured over the time since the last one. A single 0.5 % change after an hour of sleep wakes the tree, though the decision text says no more than 1 % "in one go" is quiet.
  - The fix: measure the first change from the step the tree fell asleep, or record it at sleep, or correct the documentation.
- **The friction margin is thinner than 0.9.** §37 records that the solver's impulses read 0.86 where the statics give 0.91 (28.6°). The impulses at sleep carry part of the biased pass's normal push, so `FRICTION_NEAR = 0.9` behaves like about 0.95 of the true cone.
- **The momenta's last refinement is never checked.** `momentum.rs:115`: the loop's eighth solve is applied without the "made it worse, undo" test, because the check runs before each solve.
- **`f64::max` in the simulation.** `momentum.rs:164,168` (`generalized`) uses `f64::max`, where the rest of the simulation uses `kn_math::det::max`. `gate.rs` `state_worst` does too, which matters less.
- **Units in public APIs (rule 6).** New public items take or return bare `f64` physical values:
  - `Broad::refresh_active(dt)`, `sleepers_keep(dt)` and `refresh_kept(dt)` in `kn-contact`;
  - `renew(t, dt)`, `excursion() -> f64` (m), `fastest_point() -> f64` (m/s), `SLEEP_RANGE` and `WINDOW` in `kn-articulation`.

  The crates' older items do the same, but this round adds more.
- **File size (rule 9).** `kn-physics/src/tests.rs` is 806 lines (802 at d4597ca, over the 800 limit before the round). The rebuild has no size ratchet in `kn-guard`, so nothing catches it.
- **The detection gate's reference shares more than it should.** `set_full_detection` turns off the schedule and `refresh_kept`, but not the link-group cache (`Active::groups`) or the narrowed `forget_walls` condition (`step.rs`). So the lockstep gate does not cover those two changes. Both read correct (every edit that changes a link group bumps `edits`, and the walls' filter is unchanged in result), but the gate's reference is not a full-old-path reference.

---

## Answers to the brief's questions

**1a. The pile port and the detection port.**
- **Edits and moves.** I traced every `&mut self` public API and internal mutator:
  - `edits` is bumped by `add_body`, `add_joint`, `add_coupling`, `add_rope`, `ignore_contacts`, `set_group`, `remove_body`, `teleport`, `break_joint`, `explode`/`merge`, and the pour rule's wake;
  - `teleport` also bumps `moves`;
  - `set_mass` bumps `edits` and `mass_edits` together, so `structure()` excludes it, which is safe because a mass moves no bounds or manifold, and on a rider `explode` bumps `edits` on its own;
  - `apply_force` and `set_joint_drive` change the sleep mask.

  No path changes a sleeping or static body's pose, shape, group, ignore list or welds without one of these, so `sleepers_keep`, checked once when the schedule is made, stays valid until the epoch or the mask changes.
- **Stale contacts.** Wakes happen after detection in `step_once`, and the next step's mask differs, which forces a full search. `forget_walls`' new guard (any tree that was asleep and is now awake) gives the same set of pairs as before. `patch` keeps the sleeper runs' points and `found` bit for bit, and fresh pairs cannot collide with sleeper runs because the awake set is unchanged. I found no stale-contact path.
- **The pile port's own defects** are finding 4 (window) and finding 10 (toucher guard).

**1b. The pour rule.** The 1 %/s threshold and the "1 % in one go" are a parent decision, and as a *rate* they are reasonable. They are not sound as a bound on what the static check must cover, because nothing caps the total change since sleep (finding 1). The welds are checked statically, but with a force term that can under-read (finding 3). The contacts are checked only by their sleep-time ratio, which does not depend on the extra weight. There is no moment or tipping check (finding 1) and no check of a decrease (finding 2).

**2. The review-20 fixes.** Each comes with a test whose message records the before figure. I could not re-run any of them to confirm they failed first.
- **Tank store latency** (d645662): real. Every part on a changed store is unreadied after `move_stores`.
- **Stale readouts** (57bae7d): real. `skipped` is cleared in `correct_for_motion` and wherever the commit's finish or short steps pick the part.
- **Full-residual check**: real. An FNV fingerprint of every node's sum, taken the same way at `mark_ready` and `choose_skipped`. The committed-state gates are a good addition.
- **Ball floor and remap** (17754ce): real and well argued. The floor is now rotational inertia on the link, invariant to the point it is taken about, so it couples no spin. The remap solves without it, with a Moler stopping rule and an undo (nit in 11).
- **Stop rows in coupled islands** (7ef003d): real for couplings, and #92 passes. The same mechanism without a coupling remains (finding 6).
- **#91's bounds**: honest, not loosened beyond measurement:

  | Case | Bound | Measured | Four-substep ratio asserted | Measured |
  | --- | --- | --- | --- | --- |
  | Triangle | 3.7e-5 | 3.34e-5 | ≤ 1/16 | 1/13,900 |
  | Hinge stop | 3.4e-4 | 3.08e-4 | ≤ 1/8 | 1/11.4 |
  | Pair | 9.5e-4 | 8.64e-4 | ≤ 1/15 | 1/16.0 |

  The pair's ratio has little margin. The hinge's `h^1.75` is stated openly. The cross-tree guard's new friction-only rig fails without the propagation (1.19e-4 against 6.3e-9 rad/s), so it guards something again.

**3. The revert of finding 9.** Correct: an exact inverse, and the test for 12 iterations was removed with it. Seeds 300034 and 300058 run the full fuzz trial twice, so they are real tests. What they reveal about the fallback is open (finding 7).

**4. Tests.**
- No `#[ignore]` was added. Three #91 tests and #92's test came back as active tests.
- Nothing was emptied.
- The join test lost its parent-moving case and does not assert after the join (finding 8).
- The E gate checks no skip (finding 9).
- No hard-coded hash constant (`0x…`) changed in the diff. §37 says scene hashes changed, but no test file in the range pins one, so the change is reported but nothing was re-pinned.

**5. Rules.**
- No `unwrap`, `expect`, `panic!`, indexing or `as` casts in the added library code. Only tests use them.
- No `HashMap`, no transcendental functions outside `libm`, and every parallel collect keeps its order. The mass rule and wakes sort and dedup, so the order holds.
- Sources are cited: Cundall & Strack, Baumgarte, Moler, Hibbeler, Catto and Coumans.
- Rule exceptions are in finding 11: bare `f64` in new public APIs, `f64::max`, and `tests.rs` at 806 lines.

**6. Performance.**
- Scene G's improvement is real in direction, but 2.0–2.7× over all pairs, not 2.3–2.4×, and it is partly a different simulation.
- The A and I "unchanged" claims cannot resolve a change under about 20 %.
- The reason given for I is wrong: its 16× tank hydraulics lost their latency skips (finding 5).
- Report skipped-part counts, a deterministic measure, alongside the times.
