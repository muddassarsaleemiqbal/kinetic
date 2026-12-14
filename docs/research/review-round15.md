# Round 15 physics review

Static review of `dc03256..fe13ffb`. Locations refer to `fe13ffb`. No builds or tests run. The small numerical examples below are hand calculations and proposed regression tests. The fuzz outcomes come from §31.

## 1. Bug — the relaxing pass can add energy with zero friction and report convergence

`crates/kn-constraint/src/lone/solve.rs:235–249,274–293`, `crates/kn-constraint/src/lone/solve/coarse.rs:169–177,209–214` (9dacd99, 268df15).

The unconditional `Some(Coarse::new(...))` runs the equality correction on **every relaxing sweep**, despite the comment and §31. Clipping negative impulses independently changes the other rows' velocities. One sequential sweep need not restore complementarity. Reapplying the coarse solve can reset that progress every time. The before/after velocity change then vanishes while a loaded point is separating.

Take a frictionless three-point lane against a fixed plane, zero gaps and initial impulses, inverse mass 1, tangent offsets (−1,0), (1,0), (0,1), and inverse inertias giving normal response `Kij = 1 + 2 yi yj + zi zj`. Let the free normal speeds be (0,0,6) m/s. All three points already satisfy unilateral contact.

- The matrix has rows (3,−1,1), (−1,3,1), (1,1,2). The three modes span the rows. The equality solution (3,3,−6) clips to (3,3,0).
- The point sweep leaves λ = (1,1/3,0) and normal speeds (8/3,0,22/3). The first point pushes while separating. Kinetic energy increases by ½ λᵀKλ = **4/3 J**.
- The next coarse solve returns the same absolute equality solution. After clipping and sweeping, the lane returns to the same incorrect state. The measured change is zero to rounding, so the guard accepts it and the unsettled count is zero.

**Test.** Exercise the relaxing pass directly on this lane. Require zero impulse and unchanged energy. Independently check each final projected normal update and require it to be below tolerance whenever the lane reports settled. Run alone and beside a slow lane with one and multiple workers. Restrict the coarse step to the intended pass or handle the active set before accepting its correction.

## 2. Bug — the sticking patch can accelerate two points that have zero slip

`crates/kn-constraint/src/lone/solve/patch.rs:135–162,170–201` (9dacd99, known issue #85).

The 3×3 solve treats twist as a pure moment about the normal. The spread applies forces at the actual anchors. Unequal normal offsets give those forces another moment. Checking the disk radii does not check the work of the applied wrench.

Use contact coordinates (normal, tangent 1, tangent 2), fixed A, unit mass and identity inertia on B. Set B's arms to (−1/4 ± 1/64, ±1/8, 0) with matching signs and the same tangential offsets on A. Use equal normal impulses 8, μ = 0.6, zero old friction, no drift, v = (0,0,−2), ω = (1,8,0). Both point velocities are zero. The centre also has zero slip, but the pure twist row reads 1. The accepted spread gives opposite tangent-2 impulses ∓4, each below 4.8. Their net angular impulse is (−1,1/8,0), so ω becomes (0,8.125,0) and kinetic energy **increases by 0.5078125 J**.

**Test.** Call the friction step with this fixture and require zero update at zero slip. Compare the actual work and velocity change against the response built from the same point rows and spread. Keep the tilted case alongside the existing level plate test. Recheck seeds 300925 and 301553 after the repair.

## 3. Bug — force reach goes stale if mass changes before stepping

`crates/kn-physics/src/world/api.rs:283–300`, `crates/kn-physics/src/world/edit.rs:27–39`, `crates/kn-physics/src/world/now.rs:33–38` (c21d41a).

The search caches Δv and Δω at force submission. A subsequent mass edit keeps the force but changes the mass used by integration. The edit triggers a fresh search that still reads the old speed bound.

At 240 Hz with zero gravity, start two stationary 5 mm radius balls 50 mm apart, one fixed. Apply 720 N through the moving ball's centre toward the other at 1 kg, then change it to 0.1 kg with matching inertia before stepping. The cached Δv is 3 m/s. Even the narrow search including slack reaches only 34.5 mm across a 40 mm surface gap. Actual Δv is 30 m/s and free travel is 62.5 mm, enough to pass completely through. This requires no drive or articulated estimate.

**Test.** Compare force-then-mass with mass-then-force at the default cadence. Require detection on the first step, preservation of centre order and equal motion. Derive reach from the current body and pending force at detection time.

## 4. Bug — the growth guard discards a converging sweep

`crates/kn-constraint/src/lone/solve.rs:109–130,270–293` (268df15).

The guard compares successive **update sizes**. They need not decrease even for a positive definite frictionless solve. Take two points with tangent lever arms 4 and −1, normal arm −0.1, unit inverse mass and inertia against a fixed plane. Give them small positive gaps to skip the coarse step, zero impulses and initial normal speeds including gap/h of (−3/2,−25/34). Then K has rows (17,−3), (−3,2).

- Sweep one adds (3/34,1/2). The normal velocity change is (0,25/34), leaving error (−3/2,0).
- Sweep two adds (3/34,9/68). Its change is (75/68,0), larger than 25/34. The remaining error falls to (−27/68,0). Tangential changes from the short normal arm are smaller in both sweeps.
- The guard undoes sweep two, stops and counts the lane, leaving 1.5 m/s of closing error. Continuing would reduce the error by a factor of 9/34 per sweep.

**Test.** With the default 32 sweeps, require this lane to reach the independent projected residual tolerance. Compare with a direct two-row solve. For a genuinely rejected sweep, check both bodies' momentum changes against the retained impulses. The rollback itself restores both angular velocities, relative linear velocity and all three impulses per point before write-back. I found no separate lost impulse or asymmetric rollback. The first sweep is always accepted, so the guard provides no energy bound.

## 5. Bug — a hard stop outside the row margin can be crossed by the coupling solve

`crates/kn-constraint/src/rows.rs:128–129,290–307`, `crates/kn-constraint/src/project.rs:166–183`, `crates/kn-articulation/src/rk4.rs:274–279` (pre-existing, relevant to f19e9fe).

Use two equal-inertia rotors coupled 1:1 in the same direction, no gravity, damping or friction. Start both angles at zero, the first at rest with upper stop 0.11 rad, the second at 57.6 rad/s. At 240 Hz its free turn is 0.24 rad, below the 0.25 rad subdivision threshold. The first rotor's free angle remains zero, so its stop misses the 0.1 rad row margin. The coupling makes both rates 28.8 rad/s and both angles 0.12 rad. Projection sees a satisfied equality and no stop. The first shaft is 0.01 rad past the stop for a step.

**Test.** Assert the first angle stays ≤ 0.11 rad on the very first step while the coupling holds. Repeat just inside the margin. The missing row predates the factor cache. Existing inequality rows are reconsidered on the Schur complement, blocks are rebuilt each substep (`substep.rs:86–102`) and breaks occur at step end (`crates/kn-physics/src/world/step.rs:228`). I found no stale equality factor caused by a break.

## 6. Bug — mixed dependent rows change the reported coupling torque

`crates/kn-constraint/src/block/reduce.rs:136–150,188–200`, `crates/kn-constraint/src/dense.rs:45–48,112–116`, `crates/kn-physics/src/world/readout.rs:88–90` (f19e9fe).

The least-norm solution of the reduced system can differ materially from the documented least-norm solution of the full block. Take two unit-inertia shafts with free velocities (1,0), interior dry-friction rows (1,0) and (0,1) bounded at ±2, and coupling (1,−1). In that order the right-hand side is (−1,0,−1). The global minimum-norm impulses are (−2/3,−1/3,−1/3). Eliminating the coupling first leaves two dependent friction rows. Minimising just those gives (−1/2,−1/2), then a coupling impulse of −1/2. Diagonal regularisation is below the rank cutoff. Both stop the shafts, but the reported mesh torque rises **50%**.

**Test.** Feed that block to both the full active set and the reduction. Compare every impulse and the resulting coupling effort, beyond checking final rates. Include a bound that becomes active. Preserve the full-space norm when a discarded direction spans both partitions, or fall back to the full solve in that case.

## 7. Risk — four points can lose a genuine support region

`crates/kn-contact/src/narrow.rs:153–160,184–190,209–224` (06fc210).

Three independent normal modes do not imply identical support with nonnegative loads. Clip a square face [−1,1]² by a rotated support edge x−y ≤ 1. The equal-depth pentagon has vertices (−1,−1), (1,1), (−1,1), (1,0), (0,−1). With (−1,−1) first, the opposite corner is farthest. Only one of the last two vertices survives the side test. A vertical resultant at (0.45,−0.45) is inside the physical face and outside **either** retained quadrilateral. The reduced contact cannot balance that load without tipping. Also, the filter discards every unknown-feature witness when any known point exists, without checking containment or depth.

**Test.** Pass those five candidates to pruning and check the load's convex-hull membership. Exercise a square plate on a rotated ledge with that combined gravity and applied load, swapping body and candidate order. Check for spurious tipping. Separately supply an unknown deepest witness outside the known hull and verify it is retained.

## 8. Risk — the remaining pile regressions are disabled

`crates/kn-stress/src/fuzz/tests.rs:37–46` (268df15).

The new regression is explicitly ignored despite the repository's rule against switching off a failing test. §31 reports failures for 300497, 300925 and 301553. The enabled test above it runs different seeds. The first failure would also prevent the loop from exercising the other two. This is a newly ignored test, not a previously passing assertion removed in this range.

**Test.** Run each seed as its own enabled invariant case after fixing the failures, on one and multiple workers. Keep 300497 separate from the two sticking failures. Compare hashes and energy bounds independently.

## 9. Risk — the brake endpoint is tight, but the turned rig's deceleration is discarded

`crates/kn-physics/src/tests/friction.rs:67–87` (c299a1d).

The final angle and rate differences both use absolute 1e−9 checks. The test computes both decelerations, then discards the turned one at line 79 despite the claim about each rig. A turned-only transient can change the rate at step 11, compensate in subsequent steps, and leave the final angle and rate identical.

**Test.** Apply the existing 0.5% statics check to each returned deceleration, retaining the absolute endpoint checks. A compensating rate perturbation at samples 11 and 12 should fail the turned check even with zero net angle change.

## 10. Nit — new fixed-array indexing conflicts with the literal library rule

`crates/kn-constraint/src/lone/solve/coarse.rs:207,213–214`, `crates/kn-constraint/src/lone/solve/patch.rs:188` (9dacd99).

The new code indexes fixed arrays directly, for example `row[0]` and `kk[2]`. These literal offsets are in bounds for the declared lengths. This is a source-rule violation under the stated blanket ban, with no runtime panic demonstrated.

**Test.** A source check for index expressions in changed non-test code catches these cases. Array destructuring removes them without changing arithmetic order.
