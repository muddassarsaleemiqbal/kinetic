# Round 17 physics review

This is a static review of `b599a07..a7c5249`, and every location refers to `a7c5249`. No builds or tests were run. The scenarios below come from reading the source, with hand calculations where given. None is a measured failure.

The findings run from most to least severe.

## 1. Bug: a packed composite's weld moment still depends on its speed of travel whenever anything touches it

**Where:**
- `crates/kn-constraint/src/lone/state.rs:227` (`link_motion`), `:348` (`finish` sets `dyn_.at` to the end centre) and `:332` (`hand_out_start` sets it to the start centre);
- `crates/kn-constraint/src/lone/substep.rs:287` and `:329`;
- `crates/kn-constraint/src/rows.rs:139`;
- `crates/kn-articulation/src/composite.rs:68`.

The commit is 4d404ce.

**The defect.** 4d404ce stopped resetting `dyn_.at` to the substep's start centre. The weld readout now places the riders, and takes moments, about the **end** centre. The impulses it subtracts are still taken about the **start** centre:
- `rider_impulses` says so in its own doc (`substep.rs:329`): "a spatial impulse about its link's centre of mass at the substep's start".
- A general row on a shared packed body is built with `body_side`'s `at`, which `hand_out_start` set to `m.start().position`.

Every `r.impulse / h` therefore carries a moment that is off by `(C_end − C_start) × F ≈ h v × F`. Finding 3 of round 16 has moved from the riders' places to the impulses. The new test cannot see it, because it runs in zero gravity with no contacts, so `r.impulse = 0`.

**Scenario.** Take round 17's own `glider` (`kn-physics/src/tests/composite.rs`): a 1 kg cube welded on a 1 kg foot, frictionless floor, default settings. Set it gliding at 12 m/s instead of 0.1 m/s.
- The foot's floor contact carries about `2 m g = 19.6 N`.
- The centre moves `12 h` in the substep. At one 240 Hz substep that is 0.05 m.
- The foot's balance therefore reads a spurious `0.05 × 19.6 ≈ 0.98 N·m` about z, and the weld moment reads it too. The true moment is 0 for this symmetric, centred, frictionless glide.
- The error scales with speed (0.245 N·m at four substeps). It reaches `joint_load` and the break test.

**Test.** Run `glider` at 0 and at 12 m/s, with `detect` 1 and 4 and with composites on and off. Require `load.moment` and `load.force` to agree between the speeds to 1e-9 of `m g × 0.05`. Add a frictional variant with a tangential impulse. The fix is to take every rider impulse about the same reference the readout uses: shift them by `(C_end − C_start)` in `lone_finish`, or record them about the end centre.

## 2. Bug: the #86 gyroscopic term is a world-frame torque, so an isolated tree no longer keeps its angular momentum

**Where:** `crates/kn-articulation/src/momentum.rs:48` (`gyro`) and `:50` (`turn`). The commit is b232667.

**The defect.** In world axes, a rigid link's angular momentum about its own centre changes only by the moments applied to it (`dL/dt = τ`). The gyroscopic `L × ω` exists only in body axes, and the turn of the axes produces it. Holding `L` in world axes is therefore exact for momentum.

The fix adds `h ΔL × ω_free` to each link's **world** `L`. Over an isolated tree the total change is `h Σᵢ ΔLᵢ × ω_free,ᵢ`, and that is not zero for internal rows. Take a tree turning rigidly at `ω`: the sum is `h (Σ ΔLᵢ) × ω`, and `Σ ΔLᵢ = −Σ cᵢ × Δpᵢ`, which is non-zero whenever the row moves momentum between links with lever arms. Separately, turning `L` with the link through the projection (`:50`) adds `Σ θᵢ × Lᵢ` every substep that a loop or stop is projected.

The axial-spin result is real. I checked that the first-order axial terms cancel. But the error has been moved from the orientation update into the momentum, and the fix is first order, not exact:
- `L + h ΔL × ω_free` is `ΔL` rotated back by `h ω_free`, linearised.
- For a wheel in a vehicle tree at 100 rad/s with one 240 Hz substep, `h ω = 0.42 rad`, so the transverse part of a row's correction impulse is turned by about 24° before it reaches the chassis.
- The residual axial error is `O(h² Δω² ω)`.

**Scenarios.**
- **(a)** Three rods ball-jointed into a triangle (two tree joints and a loop ball), free in zero gravity. Spin it about an off-axis direction and start it with a velocity that violates the loop, so the rows act. The total angular momentum about the centre of mass, `Σ (Iᵢ ωᵢ + mᵢ (cᵢ − C) × (vᵢ − V))`, should hold to round-off. The term predicts a drift of `h Σ ΔLᵢ × ω_free,ᵢ` per substep.
- **(b)** The same with two links on a limited hinge whose relative rate drives it into its stop. The impact must conserve momentum exactly.

**Test.** Run (a) and (b) and assert that the momentum holds to 1e-12 relative over each impact substep, at 1 and 4 substeps. If that test fails without the fix as well, it gives a baseline. In either case, the momentum test should sit beside the spin test, not be traded against it.

A sounder place for the correction is the orientation update: turn by the response to `ΔL` at the inertia along the free turn. The world-held `L` then stays exact.

The momentum test also bears on the module doc, which still claims "the kinetic energy never rises (`½ pᵀ M⁻¹ p ≤ ½ vᵀ M v`)" (`momentum.rs:10`). With `p` changed by `gyro` and `turn`, and `M` taken at the new configuration, that is not a theorem. Assert it in the same test or drop the claim.

## 3. Bug (measurement): the harness's QoS-classed pool is not the pool most steps run on

**Where:** `crates/kn-loadbench/src/harness.rs:105` (`plan_pool`) and `crates/kn-physics/src/world/pool.rs:49` and `:52`. The commit is c567d72.

**The defect.** `plan_pool(3, 5)` builds the **global** pool with 3 user-interactive threads and 5 utility ones, and reports those threads' classes. But `pool::run` sends a step elsewhere in two cases:
- **Fewer than 128 trees:** the step runs on the calling thread (`here`). That covers scene A and the small scenes.
- **Fewer than 4,000 awake links:** the step runs on `HALF`. That covers H, G at 1,940 links and B pickups. `HALF` is a separate `ThreadPoolBuilder::new().num_threads(threads / 2)` with no `start_handler`, so it has 4 threads at whatever class macOS gives new threads, not the plan's mix. `FULL` is unclassed in the same way.

Only network steps (`wide`, through `rayon::join` from outside a pool) and worlds of 4,000 or more links use the classed pool. decisions.md §33's "under the background-load harness … the thread plan's pool of eight" is therefore not what A, G, H or B pickups ran on. The under-load against idle comparison for those scenes does not test the plan.

**Test.** Inside `World::step`, record `rayon::current_num_threads()` and `kn_platform_mac::current_thread()` from a `rayon::broadcast` in the pool actually chosen. In `stress-load`, assert for each scene that these match the plan: classes and count. Either give `HALF`, `FULL` and `OWN` the plan's start handler, or have the harness build them.

## 4. Risk: the stop-reach estimate is per coupling and counts only the coupling's own error

**Where:** `crates/kn-constraint/src/reach.rs:44` and `:68`. The commit is cabda95.

**The defect.** Each coupling's reach `h (|q̇| + |r| Λ)`, with `Λ = (|J v| + |C|/h) / k`, is tested **alone**. That leaves two gaps:
- **Two couplings on one tree.** If each carries a joint 60 % of the way to an unrowed stop, neither adds the row, and together they carry it 20 % past.
- **External loads.** A coupling with no error of its own (`Λ = 0`) still transmits impulses from other rows: a contact on the coupled carriage, or another coupling. Those can drive an unnamed joint through its stop.

The margin is `LIMIT_MARGIN = 0.1` (m or rad), so this needs more than 24 m/s or 24 rad/s of joint travel per 240 Hz substep. That is rare for sliders but ordinary for shafts.

**Scenario.** Use round 16's rig with carriage A carrying two 1 kg riders, B and C. Couple B 1:1 to a 4 kg carriage D and C 1:1 to a 4 kg carriage E, with D and E at speeds chosen so that each coupling alone moves A by 0.6 × the stop gap in a substep. Use a gap above 0.1 m so no margin row exists. A passes the stop. In a second variant, keep the ratio held (`Λ = 0`) and strike D with a heavy contact at speed.

**Test.** Run both variants and assert that A stays inside its stop on the first substep. A fix: sum `r Λ` over every coupling per joint, and bound `Λ` by the row's possible impulse, not just its own error.

## 5. Risk: "settled only when every row is" covers the normal rows only

**Where:** `crates/kn-constraint/src/lone/solve.rs:319`. The commit is e8919d5.

The natural residual (`projected`) is real. It is evaluated after the sweep from the current velocities and impulses. The truncated active-set coarse step and the warp are monotone:
- The warp slope is `−|r − Cx|²`, because `r − Cx` is orthogonal to C's columns.
- `Σ dᵢ = 0`, so a nonzero `d` always has a pulling row, and the step is bounded by a load reaching zero.

So normal rows converge as claimed. But the friction rows still stop on `e.moved`, the net-velocity test that finding 6 showed can cancel. Two nearly dependent points sliding with disk friction can be reported settled while one still slips past its cone answer.

**Test.** Transpose finding 6's fixture to the tangent rows: two points 2 cm apart, μ = 1, fixed normal loads, tangent speeds (−0.1, 0) m/s, kept tangent impulses (0, 0.2). Require that either the lane is counted open or every friction row's projected residual (onto its disk) is at most `SETTLED`.

## 6. Risk: the warp step reads its curvature from `K`'s entries, the form dd88e04 removed from the coarse step

**Where:** `crates/kn-constraint/src/lone/solve/coarse.rs:211`.

`dᵀ K d` is computed from entries of about 1 along a direction chosen to be nearly in `K`'s null space, which is exactly where finding 10's cancellation lives. For one shared normal and coplanar points, the true curvature is 0 and the step is bounded by a load reaching zero, which is harmless.

The risky case is a non-coplanar **B-side** tangent layout, for example a kept manifold after a relative twist. There the true curvature is small but nonzero. A computed value below half of it overshoots the minimiser and raises the energy, in the same way as finding 10, again tiny in absolute terms.

**Test.** Use four points in two pairs 21 nm apart, with the B arms twisted by 1e-3 rad. After `warp`, assert that the actual work `½ ΔPᵀ M⁻¹ ΔP + Δλ · r` is at most 0. The fix is to compute the curvature as `|Jᵀ d|²` in the inverse-mass metric, as `step` now does.

## 7. Risk: the stand-ins budget wall time, not CPU time

**Where:** `crates/kn-loadbench/src/harness.rs:83`.

`while start.elapsed() < s.busy` counts time spent preempted as work. Under exactly the contention the harness exists to create, a "6 ms render" stand-in descheduled for 3 ms does 3 ms of work, so the load shrinks as the machine gets busier. This also undercuts the "under load ≈ idle" conclusion in §33.

**Test.** Measure each stand-in's thread CPU time (`clock_gettime(CLOCK_THREAD_CPUTIME_ID)`, or `getrusage(RUSAGE_THREAD)` through `kn-platform-mac`) over a run with the simulation loaded. Assert that it is within 5 % of `busy / period`. Budget on CPU time.

## 8. Nit: 03f8cd9 ("bit for bit") also changed the eager path's behaviour

**Where:** `crates/kn-articulation/src/rk4.rs:353`.

`displace` now reads the parent rotations **before** the free root moves, where it used to read them after. That is defensible, but it changes the result for any ball joint hung from a displaced free root. The only evidence of unchanged results is scene A's hash. Both the old and new forms also convert a ball's `dqd` with the parent's **current** rotation. `dqd` was found with motion subspaces built at the free motion's end, so the difference is second order.

**Test.** Use a free root with a ball child, closed by a loop. Compare one projection against an independent formula to 1e-12, and state the change in the commit log.

The lazy path itself is correct as far as I can trace it:
- Every reader inside a block reads only fresh data. `row_position` and `loop_error` go through `pose_of` on the bodies of the rows' own `Side::Body` sides, which `fresh_path` brought up. Limit and coupling rows read `q`. `row_velocity` and `propagate` read `dyn_`, not poses.
- `fresh_path` keeps the invariant "fresh implies ancestors fresh".
- `pose_from_parent` is the same expression as `forward_kinematics`.
- `refresh_poses` (`project.rs:129`) runs before the contacts' passes.

I found no stale-pose read.

## 9. Nit: the finding-6 test can pass with a solver that never settles

**Where:** `crates/kn-constraint/src/lone/solve/tests.rs:97`.

`open == 1 || worst ≤ 1e-4` holds if the lane runs to the cap every time. The commit claims that a member's lane "settles in 2 to 6 sweeps", but no test checks it.

**Test.** Require `open == 0` and every row within `SETTLED`, with a sweep count of 8 or fewer.

## 10. Nit: inconsistent figure

`crates/kn-physics/src/tests/spin.rs:433` says the cylinder "drifted to 2.4e-5 rad/s". The commit message and decisions.md §33 say 2.1e-6.

## 11. Nit: `kn-platform-mac` copies the workspace lint table

**Where:** `crates/kn-platform-mac/Cargo.toml`.

The crate copies the lint table by hand instead of inheriting it. Today it matches, apart from `unsafe_code = "deny"`. A lint added to the workspace later will silently skip the one crate that most needs it.

**Test.** `kn-guard` could compare every non-`workspace = true` lint table with the workspace's, allowing only that one difference.

## Checked and sound

- **`kn-platform-mac` unsafe.** The FFI signatures match the system headers:
  - `int pthread_set_qos_class_self_np(qos_class_t, int)` and `qos_class_t qos_class_self(void)`;
  - `qos_class_t` is an `unsigned int`;
  - the class values are 0x21, 0x19, 0x11 and 0x09;
  - the relative priority 0 is in its range of −15 to 0.

  Both calls take values only and touch only the calling thread. A failure returns `false`, so nothing is UB. The non-macOS stubs are no-ops. The `unsafe` is confined: the workspace forbids it, this is the only crate with `deny` plus a module-level `#[expect]`, no other `unsafe`, `extern` or `no_mangle` appears outside it, and `CLAUDE.md` already listed it by decision (3b395a5).
- **The weld velocity and acceleration (4d404ce), apart from finding 1.** The readout's acceleration `(v_end − v_start)/h − ω_end × v_end`, with the bias at `(ω_end, v_end)`, is exactly invariant to a uniform boost: the two `ω_end × u` terms cancel. The rider balance reduces to `m (c̈ + ω̇ × c + ω × (ω × c))`, and the published velocity is now about the published centre.
- **The coarse step's curvature (dd88e04).** It is now `ims (Σδ)² + Σ (Σδ a)ᵀ I⁻¹ (Σδ a)`, a square in the mass metric.
- **The eight-point constraint (101b352).** The `N`-generic plumbing is consistent: `first_chunk_mut::<N>`, `take(used)`, `has` masks for short lanes, `rider_impulses` taking `count`, and the slot encoding using `MAX_POINTS` throughout. `K` is 8 × 8 with rank at most 3, and the coarse step plus the warp handle the five-dimensional null space as designed.
- **The rider force lever (40d64da).** `levers = Σ rᵢ Fᵢᵀ` with the moment taken as the axial vector of `R P` matches `Σ (R rᵢ) × Fᵢ`, and its test checks the sign against the closed form.
