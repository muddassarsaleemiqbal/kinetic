# Round 14 physics review

Reviewed `2be681a..dc03256`. Locations refer to `dc03256` and are relative to the repository. I read the project guidance, decision 30, the round 13 review, every listed commit, the relevant source and the old and new assertions. These are static findings and hand calculations. I ran no builds or tests. The tests below are proposed regressions.

## 1. Bug — A new force can still carry a pair through each other before the first path check

`crates/kn-physics/src/world/api.rs:262–292`, `crates/kn-physics/src/world/step.rs:47–58`, `crates/kn-contact/src/path.rs:40–47`

The new path check uses the velocity at the step's start. `apply_force` changes the acceleration for that step but neither changes the velocity used by the check nor schedules a search. The first check that can see the resulting velocity is after the step has integrated, so it cannot prevent a crossing during that step. This leaves the reported four-step tunnelling hole open; the added regression brakes the leader only enough to make the crossing happen in the following step.

**Concrete failing scenario.** At 240 Hz with four-step detection and no gravity, use two 5 mm balls with centres 40 mm apart on X, both moving at +12 m/s. Their 30 mm surface gap is outside the initial zero-relative-speed search's 20 mm margin. After the first step, apply a central force to the leader giving it a −26 m/s velocity change for the next step. During that step the follower moves 50 mm; the leader moves `12h − 26h/2 = −4.167 mm`. The rear ball finishes 14.167 mm ahead of the other centre, already past it with a 4.167 mm surface gap. Both bodies remain inside their original 200 mm bounds. The next search sees them separating after the crossing.

**Test.** Add this force case beside `a_body_braked_between_detections_is_not_passed_by_its_follower`. Assert that the front centre remains ahead of the rear centre by at least the diameter and compare with detection every step. A drive that changes velocity within the step needs the same coverage.

## 2. Bug — The patch permits a force and twist that no Coulomb contact distribution can produce

`crates/kn-constraint/src/lone/solve/patch.rs:89–123,128–133`

The force is projected independently onto `|F| ≤ μ ΣN_i`, then the twist is independently clamped to `|τ| ≤ μ ΣN_i d_i`. Those are separate bounds, not the coupled limit surface of Coulomb friction. Simultaneous sliding and twisting can therefore receive too much resistance. The signs oppose the respective velocities, so this is not an energy-injection finding; it is an over-dissipative, physically infeasible wrench.

**Concrete failing scenario.** Take two points at `(+d,0)` and `(−d,0)`, each carrying normal impulse `N/2`. The code permits `F_y = μN` together with `τ_z = μNd`. Its redistribution then gives one point tangential impulse `μN` and the other zero, although each point's own Coulomb bound is `μN/2`. For an exact point-Coulomb model, full force `F_y = μN` requires both points to be at their limits in the same direction, whose moments cancel: the available twist at that force is zero, not `μNd`.

**Test.** Solve a two-point patch with equal normals and simultaneous translational and angular slip. Compare `F` and `τ` with the exact two-point Coulomb solution over a grid of force utilisations; in particular assert zero twist at full translational utilisation. A packed box sliding and spinning on a flat floor should show the same error as excessive angular deceleration. There is currently no patch twist regression in the physics or constraint tests.

## 3. Bug — Broken couplings still join load paths, so an independent one-step overload is forgotten

`crates/kn-physics/src/world/breaks.rs:72–107,132–167`, `crates/kn-constraint/src/view.rs:65–77`

`load_paths` unions every coupling's trees without checking whether its joints are broken. In contrast, `coupling_error` makes the coupling inactive as soon as any term is no longer a tree joint. Consequently two mechanically independent trees can remain one break-selection path. After the first member breaks, the second is classified as `touched` and not `free`, so it is neither broken nor deferred; if its overload lasted one step, it reads zero next step and survives. This reopens the cross-tree lost-overload failure through a stale coupling.

**Concrete failing scenario.** Couple two trees, then break one coupling term as in `a_broken_coupled_joint_drives_nothing`. On the following step, overload one breakable member in each formerly coupled tree for exactly one step. The first cut cannot unload the second tree, but only the first member breaks; the second is dropped from `over` and is not present in `deferred_breaks`.

**Test.** Extend the broken-coupling rig with one thin member on each tree. After the coupling term breaks, apply the two independent one-step overloads and assert both members break, including when the force is gone on the next step. Only an active coupling—all terms still capable of producing a coupling row—should join paths.

## 4. Bug — A known rolling instability is added as an ignored failing test

`crates/kn-physics/src/tests/spin.rs:250–289`

The new `a_free_wheel_rolling_straight_stays_upright` test is marked `#[ignore]` even though its comment records a failure: a straight-rolling wheel leans 0.019 rad and acquires 0.57 m/s sideways speed in one second. This is a real symmetry-breaking physics fault, and the default suite does not run its regression. The comment says it predates the spin-classification change, but the change adds the disabled regression rather than fixing or deliberately deleting it.

**Concrete failing scenario.** Roll the test's free steel wheel at 30 m/s for one second. By left/right symmetry it should remain upright with zero sideways velocity; the recorded result does not.

**Test.** Remove `#[ignore]` and keep the existing tilt and sideways-speed bounds. This must remain a failing regression until the integration/contact fault is fixed.

## 5. Risk — The relaxing pass silently stores an unconverged result after eight sweeps

`crates/kn-constraint/src/lone/solve.rs:117–134,193–221`

The sweep sequence is deterministic and bounded: fixed point order, fixed lane order and at most eight iterations. It does not establish convergence. If `settled` never passes, the loop simply ends and `e.store` writes the result, with no residual check, counter or fault. Also, `settled` measures relative impulse change, not velocity residual, so a small impulse update need not mean a small physical error.

**Concrete failing scenario.** For a force/twist block Gauss–Seidel iteration with contraction factor 0.9, eight sweeps leave about `0.9^8 = 43 %` of the initial residual. The code accepts and stores it. Nearly dependent force/twist modes can approach this behaviour; the slope regression covers only a case that settles quickly.

**Test.** Construct a patch with strongly coupled force/twist modes and a known residual after eight sweeps. Assert the final velocity residual against a tolerance and require an explicit non-convergence report when the cap is reached. Include a case where impulses change by less than `1e-3` while the velocity residual remains large.

## 6. Risk — The brake invariance assertion was loosened to admit the new result

`crates/kn-physics/src/tests/friction.rs:40–63`

The old assertion required turned and unturned hinge rates to agree within `1e-9 rad/s`. The new assertion allows 1 % of the remaining rate; at the documented `1.7e-6 rad/s`, that is about `1.7e-8 rad/s`, roughly seventeen times looser. The comment records that round 14 increased the difference from `1.4e-11` to `1.4e-9 rad/s`, so the old assertion would now fail. Unlike splitting displacement into tangential creep and compliant normal settling, this does not measure a different physical quantity; it relaxes the same isotropy check after its result worsened.

**Concrete failing scenario.** A yaw-dependent rate error of `1e-8 rad/s` fails the old assertion by ten times but passes the new one. Such an error indicates that Coulomb friction is not behaving isotropically under a rigid rotation of the whole rig.

**Test.** Restore a fixed absolute invariance tolerance and independently check each rig's angular impulse against the analytic brake calculation. If a new numerical error is justified, bound that error itself rather than scaling tolerance with the final rate.

## Checks without additional findings

The clone's first escape check now reads every body until packing has planned. Active loop joints join tree load paths deterministically, and the deferred independent-break case is retained. The held-loop rider lever, broken-coupling impulse reset, blocked-friction clearing, composite reach, independent sleep counter, support-removal wake and rider read-flag changes address their reported mechanisms in the inspected paths.

The nearly isotropic eigenvector change forms `half + d` or `d − half` directly and addresses the cancellation at its root in both branches; it is not a NaN-suppression guard. The slope restatements retain the 1 mm tangential bound and separately bound normal compliance, and the level-axle distance assertion was tightened. I found no new thread-count-dependent traversal in the patch or break selection. No builds or runtime comparisons were performed.
