# Review: round 10, part a

This was a read-only review. I built nothing, ran nothing and changed nothing in the repo. Line numbers are at origin's head, `1f2b01a`.

## What I covered

**The 11 named commits.** All are on origin, and `origin/main` ends at `1f2b01a`:

- `8973f81`
- `10d5e1f`
- `e78920b`
- `7ed5597`
- `79f1994`
- `e23489c`
- `201b5ac`
- `f9bd2c2`
- `7324691`
- `06aafb0`
- `1f2b01a`

**Later round-10 commits on origin: none.** The local `main` has 4 more commits that are not pushed (`b6f3788`, `2015a60`, `b1d8d91`, `4554eec`). I left them out of scope. The one exception is `b1d8d91`, which I use only as evidence for finding 1.

## Findings, most severe first

### 1. BUG: origin still finds contacts a second time on wake, and that blows up fuzzed piles (`e78920b`)

- **Where:** `crates/kn-physics/src/world/step.rs:38` (the `if woke { broad_phase(); narrow_phase() }` block).
- **Defect:** When a wake wakes any tree, the step runs contact detection a second time. The author's own later fuzz found this blows up piles:
  - from seed 300000, 14 of 686 piles failed;
  - with the sleep-test change as well, 34 of 628 failed;
  - bodies reached 600 to 5,000 m/s a few steps after a wake.

  The local commit `b1d8d91` takes the second detection out ("reverts part of e78920b, #69"), but it is **not on origin**. Origin's `main` therefore carries a known bug whose cause has not been found.
- **Scenario:** The pile fuzzer from seed 300000 for 3 minutes. On origin `1f2b01a`, about 2 % of piles diverge.
- **Test:** The pile fuzz that `b1d8d91` describes, made a fixed-seed regression with:
  - the seeds that failed;
  - an assert that no body passes, say, 100 m/s.

  Run it on origin's head. Until `b1d8d91` is pushed, origin should be treated as broken here.
- **Stale impulses or missed contacts on wake: not found.**
  - Pairs where both bodies sleep keep no points, so they carry no impulses.
  - `lone.resident` cannot hide a woken tree that is still frozen, because `lone_finish` requires every packed body to be unfrozen.
  - I could not find the cause of the blow-up (uncertain). One lead to check: a second `broad.refresh` and `narrow_phase` in the same step, given that `spare_contacts` and parry's persistent manifolds are reused between the two calls.

### 2. RISK (high): the round-contact fix does not cover a wheel with real camber (`7324691`)

- **Where:** `crates/kn-contact/src/narrow.rs:171` (`SIDE = 1e-3`) and `:180`.
- **Defect:** A cylinder's contact is treated as round only when its normal is within 1 mrad (0.057°) of square to the axis. Otherwise it is an "edge" and takes the old path with material anchors. That old path is review r8's risk 1: a rolling body sinks.

  Real wheels are rarely that square to the ground:
  - static camber is typically −0.5° to −2°;
  - body roll adds more;
  - a wheel crossing a slope sits at the slope's cross angle.

  At the 1 mrad threshold, a wheel also switches between the two separation models from one step to the next. That makes a jump in separation of up to R(1 − cos φ) per substep. The commit message admits the rim is "taken as an edge". The new test uses only an upright wheel.
- **Scenario:** A 0.35 m wheel cambered 1° (17 mrad) rolling at 10 m/s on flat ground. Its round side is ignored, so it sinks as before the fix (several mm). A wheel near 1 mrad chatters between the two models.
- **Test:** Extend `tests/rolling.rs`:
  - a wheel at camber 0, 0.9 mrad, 1.1 mrad and 1° (17 mrad), at 3 and 10 m/s;
  - assert each keeps its ride height within 0.2 mm;
  - assert the height is continuous across the threshold.
- **Possible fix:** Give the rim its own curvature. Take the rim circle's centre plus R along the part of −n that lies square to the axis, instead of an edge.

### 3. RISK: a non-finite joint drive is silently dropped, and the previous drive stays in force (`e23489c`)

- **Where:** `crates/kn-physics/src/world/api.rs:231`.
- **Defect:** `set_joint_drive` returns early when the effort or damping is not finite. It does not clear `j.drive` or `j.drive_damping`. The network sets the drive again every step (`kn-couple/src/port.rs:60`). So if a network's line turns NaN (a solver fault, or a failed factorisation upstream), the joint keeps the last finite force indefinitely. Nothing counts this as a fault. That is a hidden, made-up force ("magic"). `apply_force` drops silently in the same way, and the new test even asserts `faults() == 0`.
- **Scenario:** A cylinder pushing 50 kN, after which its network produces a NaN effort. The boom keeps being pushed with 50 kN every step and nothing reports it.
- **Test:**
  1. Set a finite drive, step, then set `Drive::Force { force: NaN, .. }` and step 60 times.
  2. Assert either that the drive is zero (or the joint is free), or that a fault is counted.
  3. Assert the joint does not keep accelerating under the old force.

### 4. RISK (magnitude uncertain): the loop design force still depends on rate (`e23489c`, R7)

- **Where:** `crates/kn-physics/src/world/loops.rs:66`, which takes the drive's `effort`. That effort is the coupler's `PortDrive` force, `at_zero = line.effort + line.damping * line.rate` (`crates/kn-net-core/src/network/ports.rs:68`).
- **Defect:** The commit says the design force now comes from "the drive's force at rest", "not … the joints' rates". But "at rest" is the network's line extrapolated to zero rate. It contains `damping × rate`, taken at the network's port rate, and a cylinder's damping `A²/(G + C/Δt)` is around 1e5 to 1e6 N·s/m. So:
  - a moving cylinder's design force is off by `c·|v|` (high when extending, low or with its sign reversed when lowering);
  - it is still a function of the rate that the armature itself slows.

  The history is now hashed, so bit-identity is safe. The claim of independence from rate is not.
- **Scenario:** A luffing cylinder of 0.01 m² extending at 0.05 m/s with `c ≈ 6e5 N·s/m`. The design force is about 30 kN above the real force, and the loop armature is raised to match.
- **Test:** Two runs reach the same pose and load, one with the cylinder at rest and one with it moving at constant speed. Compare `loop_design_forces` for the same static load. Today they differ by `c·v`.

### 5. RISK: a singular factorisation at the fold aborts the whole network instead of sub-stepping (`8973f81`)

- **Where:**
  - `crates/kn-net-core/src/network.rs:236` (`self.newton()?`);
  - `crates/kn-net-core/src/network/newton.rs:110` (`let r = r?`);
  - in the commit, `network.rs:269` (`if let Ok(mut r) = finished`).
- **Defect:** Sub-stepping rescues only a whole-step Newton that *did not converge*. If one component's factorisation returns `Err(Singular)`:
  - `solve` returns the error for the **whole** network, before `substep_unconverged` runs;
  - the other components' converged results and lines are dropped.

  The commit message describes this kind of fold as converging to "a point where the Jacobian is singular", and `79f1994` widens what counts as singular (a pivot whose inverse overflows). Inside `short_steps` an `Err` is handled correctly (the step is halved), but not at the top level.

  In the commit, an `Err` skips both `substep_unconverged` and the update to `report.converged`. The report then keeps the solve's `converged = true`.
- **Scenario:** One component of two lands on an exactly singular pivot at the counterbalance knee. `solve` returns `Err`, and the stress harness counts a failure (`couple.rs` `failures`). No component gets drive lines this step, including the healthy one.
- **Test:** A network of two separate components, one with an element whose Jacobian is exactly singular on the first iteration (pivot of 0). Assert that:
  - the other component still converges and has its lines;
  - the singular one is sub-stepped, or reported unconverged, and is not an `Err` for all of them.

### 6. RISK: sub-stepping has no cost cap and runs twice a step (`8973f81`)

- **Where:** `crates/kn-net-core/src/network/substep.rs:24`, `:26` and `:160-174`.
- **Defect:**
  - **It ends:** each success advances `t` by at least `dt/4096`, and each failure halves `h` down to that floor. Step lengths are dyadic fractions of `dt`, so the tail is never smaller than the floor.
  - **It is deterministic:** components run one after another, and the step count is a pure function of the state.
  - **Worst case:** an alternating fail/succeed pattern at the floor is about 2 × 4,096 Newton solves × 30 iterations ≈ 245k iterations for one component.
  - **It runs twice:** once in the solve, then again in the commit, because the commit's re-solve fails the same way.

  No budget bounds it, so one chattering valve (a relief valve singing at about the step's rate) could stall a frame for a long time.
- **Scenario:** A relief valve whose poppet chatters at about 1/4096 of the step, kept up for the whole step.
- **Test:** A component made to fail Newton for any `h > dt/2048`. Assert total iterations for one `solve` plus `commit` stay under a stated budget, and that the result is reported unconverged rather than taking seconds.
- **Possible fix:** Cap short steps per step, and per frame across components.

### 7. NIT: reporting after sub-stepping (`8973f81`)

- **The residual goes stale:** `substep.rs:97` sets `report.converged = true` but leaves `report.residual` at the failed Newton's value (around 1e7 tolerances). `network.rs:241` stores that. The report then reads "converged" with a residual of 1e7.
- **Two counts are mixed in one field:** `newton.rs:111` takes the *maximum* of the components' iterations, while `substep_unconverged` *adds* to it.
- **The gate metric changed meaning:** a step whose whole-step equations never converged is reported converged once its short steps did. The stress harness counts unconverged solves only from `solve` (`kn-stress/src/couple.rs:80`), so the gate's "no unconverged solve" now passes on such steps. The gate should also report `Report::substeps`.
- **Failed short steps are not counted:** `Counts::substeps` counts only short steps that succeeded. A `None` (gave up) is not counted.
- **Test:** After a step that was sub-stepped:
  - assert `report.residual <= 1.0` whenever `report.converged`;
  - assert the stress summary prints the count of short steps.

### 8. NIT: a component without ports repeats every short step in the commit (`8973f81`)

- **Where:** `substep.rs:84` (refactor in the solve, after the polish fails) and `network.rs:258` (pick).
- **Defect:** The refactor leaves `residual_here > 1` at the whole step. A component with no ports (nothing calls `set_motion`, which clears it) is re-picked in the commit, fails again and runs every short step again. The result is the same and deterministic, but the cost doubles.
- **Test:** Count short steps, with the profile counts, for a closed circuit without ports in a step that folds. Today the count is 2× the steps.

### 9. NIT: the full-state hash misses some carried state (`e23489c`, `79f1994`)

- **Where:**
  - `crates/kn-net-core/src/network.rs:187`;
  - `crates/kn-net-core/src/network/component.rs:73`;
  - `crates/kn-physics/src/world/state.rs:102`.
- **Defect:**
  - `Network::write_state` omits `Component::linearised`. That holds the junction limit points, which carry from one step to the next: the first stamp of a new step limits from them. If the commit's Newton is skipped, they stay at the solve's point, not the committed one, so they are not a function of the hashed `x`.
  - It also omits `moved` and `refused`.
  - `World::write_state` omits the `broad` still grid and the packed `lone` state while it is resident. I checked that `lone_finish` leaves it bit-equal to a regather, so this is likely harmless.

  So "two worlds that write the same go on the same" holds only for networks reached by the same path. Comparing 1 thread with N threads is unaffected, because these fields are computed deterministically.
- **Test:** Two networks with equal elements and potentials but different `linearised` (one stepped with a commit that skipped its re-solve). Equal `write_state`, then compare after 1 step.

### 10. RISK (no magic): scene G's "bucket on a rope" is a force cut off by height (`7ed5597`)

- **Where:** `crates/kn-stress/src/scenes/collapse.rs:102`.
- **Defect:** The commit and the module docs describe a bucket hanging on a 1 m rope that fills with water and rests on the ground. The code places no rope and no bucket. It applies `rate × (t − 1)` downward whenever the tip's centre is above y = 1 m, and nothing below. As a result:
  1. A tip resting on debris higher than 1 m still gets an unbounded, growing pull (5.8 kN at 24 s). That is the exact problem the commit says it fixed.
  2. A tip near 1 m sees a bang-bang force of kilonewtons switching on and off, and can chatter about the threshold.
  3. A real bucket's load would pass to the ground gradually through a slack rope.
- **Scenario:** An arm whose tip falls onto the pile at 1.5 m height. It is pressed into the pile with a growing force until the scene ends.
- **Test:** Log the largest tip force applied while the tip's speed is under 0.05 m/s. Assert it stays at most the bucket's weight at that time, ruling out a pull from a tip that is resting.
- **Fix:** Use a real rope (`kn-rope`) and a bucket body, or at least cap the force at the bucket's weight and taper it with rope slack.

### 11. NIT (uncertain): position projection reads a rolling contact as slipping (`7324691`)

- **Where:** `crates/kn-constraint/src/view.rs:58` (`slip`, still on material anchors).
- **Defect, possibly:**
  - Normal and friction rows now use the round contact point. I checked this: `rows.rs` builds the friction sides from `separation`'s `xa` and `xb`.
  - The friction slip used in projection still compares material anchors.
  - A sphere rolling without slip moves its material point R(φ − sin φ) along the tangent per step. That is about 0.19 mm a step for R = 0.25 m at 10 m/s, 240 Hz.
  - If projection corrects sticking friction toward zero slip, that would act as rolling drag.
  - The new test checks only that energy is not *gained* (< 1e-5), not that it is not lost.

  I did not confirm whether `project.rs` applies this to rolling contacts.
- **Test:** A 0.25 m sphere rolling at 10 m/s for 2 s on flat steel. Assert speed loss under 0.1 %.

## Checked and found sound

- **`f9bd2c2`, the recorded elimination:**
  - The pattern (`row_start`, `cols`, `diag`) is set only in `Lu::ordered`. No method changes it, and `recorded` starts `Unknown` for each new `Lu`.
  - There is no numeric pivoting, so switches, fuses and relays change values only, never the pattern.
  - A topology change rebuilds the components, which builds a new `Lu`.
  - The replay does the same multiplies and subtractions in the same order as `eliminate_row`. Rows with no lower part check only their pivot, as before. The factors match bit for bit.
  - Out-of-range slots read zero (no panic). They are unreachable while the pattern is fixed.
  - A failed replay clears the factors and zeroes `inverse` (R2).
  - The test covers `f64` only, not complex. The operations are the same.
- **`1f2b01a`, the union-find:**
  - A root is always the lowest member, by induction on `join`, and path halving does not change roots.
  - Networks number their components by their lowest node, whatever the root's name, so the sets, the names and the order of islands, parts, blocks and components are unchanged.
  - Indices out of range behave as before.
- **`201b5ac`, pool choice by awake links:**
  - Each new parallel pass writes only its own tree (`transmitted_forces`, `sync_velocities`), or reads `&World` and collects in order (joint loads; `loop_load` is `&self` with no interior mutability).
  - The pool's only reductions are integer sums, `||` and `det::max`.
  - The thread count cannot change bits, provided `det::max` handles NaN commutatively. I did not check that.
- **`10d5e1f`, the profile:** It is compiled out without the feature, and nothing in it feeds back into the simulation. Its wall-clock timing is used only for measurement.
- **`8973f81`, conservation:**
  - The cylinder's eval uses its own `start + rate·h`, so every short step's commit is consistent and the oil is integrated exactly.
  - In the commit path, the start of travel is `at − rate·dt`, and the final `set_motion(rate, at)` is part of `after`.
  - Restoring from clones undoes every change from the solve. No element holds shared mutable state (I found no `Arc`, `Cell` or `Mutex` in the `kn-net-*` crates).
  - Each element commits only in its own component.
- **`79f1994`:**
  - `Lu` solves give zeros after a failed factorisation.
  - A step that is not a positive, finite length is refused, and its commit is skipped.
- **`e23489c`, the input checks:** They reject only non-finite values and a coupling ratio of 0. No valid real-world value is rejected.
- **`e78920b`, the sleep test's reach:** `√(1.5 (I₁ + I₂ + I₃)/m)` is right: exact for a cuboid, L/2 for a thin rod and 1.34r for a sphere. It is a function of the trace, so it does not depend on the frame.
- **`06aafb0`:** The tests now assert what they claim.
