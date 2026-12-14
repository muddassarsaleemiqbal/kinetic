# Round 16 physics review

Static review of `fe13ffb..b599a07`. Locations refer to `b599a07`. No builds or Rust tests run. The examples are source-derived regression cases. Finding 10 includes an independent binary64 calculation. None of these cases is a measured scene failure.

## 1. Bug — breaking a moving weld adds momentum to both fragments

`crates/kn-constraint/src/lone/substep.rs:281–287`, `crates/kn-constraint/src/lone/state.rs:211–215,322–333`, `crates/kn-articulation/src/tree.rs:455–466`, `crates/kn-physics/src/world/composite.rs:93–98`, `crates/kn-physics/src/world/topology.rs:297–322` (466d8ac).

`finish` writes the end centre velocity and end pose. The weld path then overwrites the spatial reference point with the **start** centre, leaving the velocity unchanged. Every point velocity gains the same `ω_end × (C_end − C_start)`. This affects velocity queries, contact detection and kinetic energy before any break. When a weld breaks, `explode` and `split` commit that error to both free roots.

Take two equal 1 kg bodies welded symmetrically, zero gravity, no contacts, centre velocity 12 m/s along x, spin 24 rad/s about principal z, one 240 Hz step. The centre travels 0.05 m. The reported mean velocity gains 1.2 m/s along y. A cut creates 2.4 kg·m/s of transverse momentum and 1.44 J of extra kinetic energy.

**Test.** Compare the mass-weighted rider velocities and energy with the analytic rigid motion. Force a cut at step end and check both fragment velocities and total momentum immediately and one step later. Keep the load calculation's temporary reference separate from the published motion.

## 2. Bug — a reused contact plan accumulates old weld impulses

`crates/kn-physics/src/world/step.rs:78–87`, `crates/kn-constraint/src/lone/constraint.rs:137–145`, `crates/kn-constraint/src/substep.rs:46–56,124–125,198–204`, `crates/kn-constraint/src/lone/substep.rs:285–292`, `crates/kn-articulation/src/composite.rs:77–79` (466d8ac).

Packed rider impulses are cleared only in `plan_lone`. Steps that reuse the plan skip it. The general reset skips packed trees too. Both paths add their current impulses with `+=`, and the readout divides the accumulated total by one substep's duration.

With `detect_steps = 4`, weld a 1 kg foot as the child of a 1 kg block. Let only the foot support the pair on a level plane. For steady support of 2mg, the child balance on consecutive steps sharing a plan is `mg − 2mg`, then `mg − 4mg`. The weld magnitude triples and can trigger a false break. A clone rebuilds its plan and clears the history, so identical worlds can diverge.

**Test.** Use a gentle horizontal glide on a frictionless plane to provide swept bounds. Verify plan reuse, clone after the first step, and compare each step's weld load and break decision with the clone and with detection every step. Reset per-step impulses independently of packing.

## 3. Bug — weld stress depends on uniform translational velocity

`crates/kn-constraint/src/lone/state.rs:211–215`, `crates/kn-constraint/src/lone/substep.rs:281–287`, `crates/kn-articulation/src/composite.rs:68–79`, `crates/kn-physics/src/world/welded.rs:56–59` (466d8ac).

The weld balance combines start velocity and acceleration about the start centre with rider inertia at the **end** pose. For uniform principal-axis spin without external loads the linear force becomes `m ω × (ω × (r_end + ΔC))`, where `r_end` is the end offset from the moving centre. The translation term survives even if the public velocity is repaired after readout.

In finding 1's rig the translating copy gains a spurious −28.8 N along world x per kilogram relative to the stationary copy. The sum of the two riders' required forces should vanish. Changing which rider is the child can change the measured tension.

**Test.** Compare the same spinning pair with and without the 12 m/s boost, reversing the weld direction as well. Compare world forces at the same orientation and require the free root's summed wrench to vanish.

## 4. Bug — a coupling can still drive an ancestor through its stop

`crates/kn-constraint/src/rows.rs:190–201,305–313`, `crates/kn-articulation/src/rk4.rs:273–281`, `crates/kn-constraint/src/project.rs:166–177` (80a0a2c).

The exception covers joints named in the ratio only. An impulse on a relative coordinate also moves its supporting link.

Use parallel frictionless sliders in zero gravity. A 1 kg carriage A slides on the world with an upper stop at 0.105 m. A 1 kg carriage B slides on A. Both start at rest. A separate 4 kg carriage C slides on the world at −57.6 m/s. Couple B's relative travel 1:1 to C's travel. Start all coordinates at zero and disable collisions. A's free travel is zero, so it gets no upper row. The A–B pair has zero total momentum, hence `v_A = −q̇_B/2`. B's relative inertia is 0.5 kg. The common solved rate is `4 × (−57.6) / 4.5 = −51.2` m/s. A advances 25.6/240 = **0.10667 m**. The ratio holds, so projection has nothing to correct.

**Test.** Check both the stop and ratio on the first step at 0.105 m and 0.099 m. The new two-rotor test checks only the stopped coordinate. Include the response of joints outside the coupling's term list.

## 5. Bug — an eight-point manifold can reopen its own settled contacts

`crates/kn-contact/src/narrow.rs:218–240`, `crates/kn-constraint/src/lone/constraint.rs:71–83,284–298`, `crates/kn-constraint/src/lone/substep.rs:211–215,239–245` (1cf0223).

Pruning keeps the pentagon, but the solver splits it in candidate order at four points. Each group settles against the current velocity once. The second group's impulse invalidates the first group's answer even with no neighbouring body. The order is deterministic for a given input.

For a direct relaxing pass use a fixed plane, zero gaps and impulses, no friction, all speeds −1 m/s, and `Kij = 1 + yi yj + 2 zi zj`. Give the five convex vertices in order `(1,1), (1,−1), (2,0.5), (2,−0.5), (−2,0)` in the tangent plane.

- The first group's equality answer needs negative loads at y = 2, blocking the coarse step. The first two rows have diagonal 4 and mutual response zero. Each takes 0.25 N·s. The other two separate at 0.5 m/s.
- The fifth now closes at 1.5 m/s. Its diagonal is 5, so it takes 0.3 N·s. Its response on each of the first two points is −1. Both finish **closing at 0.3 m/s**. Each group has locally settled.

**Test.** Feed this manifold through packing and relaxation. Check every projected normal residual after the last colour. Permute candidates and swap sides. An exact feasible answer puts 1/3 N·s on each of points 1, 2 and 5. The hull test alone never exercises the split.

## 6. Bug — the normal sweep can report convergence with 0.1 m/s of closing error

`crates/kn-constraint/src/lone/solve.rs:109–129,247–258,267–281`, `crates/kn-constraint/src/lone/solve/coarse.rs:169–175` (4763353, 62187d7).

The guard is gone, but the stopping criterion still measures the net velocity change of a sweep. Opposite row updates can cancel almost completely while the projected residual remains large.

Use a fixed plane, unit mass and inertia, no friction, arms `(−0.01, ±0.01, 0)` in normal-first coordinates, 1 µm positive gaps to skip the coarse correction, and current impulses `(0, 0.2)` N·s. At 240 Hz take current normal translation −0.05024 m/s and spin 5 rad/s about z. The two speeds including gap/h are (−0.1, 0). The diagonal is 1.0001 and cross term 0.9999. Updates of +0.099990 and −0.099970 N·s move any row by at most 0.000040 m/s, below `SETTLED = 0.0001`. The first row still closes at **0.099960 m/s**.

**Test.** Adapt the two-point lane test with these starting impulses. Require a final projected update below tolerance on every row whenever the lane reports settled. Otherwise require it to be counted at the cap.

## 7. Bug — warm friction can still accelerate a patch at zero slip

`crates/kn-constraint/src/lone/solve/patch.rs:150–160,177–196,230–235` (a352e3d).

The new twist axis describes the new spread correctly. The old point impulses are compressed to two force components and normal twist before replacement. On a tilted patch those three numbers omit moments about tangent axes. A previous pointwise sliding solution need not belong to the new spread.

Use the new test's unit mass and inertia, fixed A, B arms `(−1/4 ± 1/64, ±1/8, 0)`, normal loads 8 N·s each and μ = 0.6. Start the friction call at rest, no drift, with old tangent-1 impulses +4 and −4 N·s respectively, both inside their disks. Their sum and normal twist are zero. Their z moment is **1/8 N·m·s**. The sticking solve returns zero and retracts both old impulses, leaving ωz = −1/8 rad/s and adding **1/128 J** from rest.

**Test.** Extend the no-slip fixture with these old impulses. Check the applied wrench and energy, including a transition from pointwise friction to sticking. The existing zero-history fixture misses this term.

## 8. Bug — the packed path freezes a rider's force lever for the entire step

`crates/kn-constraint/src/lone/state.rs:113–128,220–234`, `crates/kn-articulation/src/rigid.rs:56–82`, `crates/kn-constraint/src/held.rs:74–92`, `crates/kn-articulation/src/composite.rs:34–41` (466d8ac).

The packed gather forms the world torque once. The general path keeps the rider's centre fixed in the link and turns its lever through integration. The two paths implement different force laws.

Spin a symmetric welded pair about z at 24 rad/s, with one centre at +0.5 m along x. Apply 100 N along world +x through that rider's centre. The initial torque is zero, so the packed path retains constant spin. As the rider swings, the specified load has torque `−50 sin θ` N·m, about −5 N·m after a 0.1 rad turn. More substeps still reuse the initial torque.

**Test.** Compare composites on and off over one step at several subdivisions. Check angular momentum against the integrated rotating lever. A centre-applied control should have zero torque.

## 9. Bug — refreshed anchors can make a frictionless sweep oscillate

`crates/kn-constraint/src/lone/bundle.rs:235–251,279–286,303–308`, `crates/kn-constraint/src/lone/stages.rs:155–159`, `crates/kn-constraint/src/lone/solve.rs:247–258` (pre-existing, relevant to 4763353 and newly packed composites).

The point update retains the first substep's inverse diagonal while the pushed row uses the refreshed arm. If the new diagonal exceeds twice the old one, even a scalar projected iteration can cycle.

Against a fixed plane use unit mass, inverse z inertia 200, and a normal-first arm initially (−0.5, 0, 0). Rotate it about z by about 0.20136 rad so its tangential lever has magnitude 0.1 m. The cached inverse diagonal is 1 but the current response is 3. Use a small positive gap to skip the coarse step, zero friction, zero impulse and a current speed including gap/h of −1 m/s. The first sweep adds 1 N·s, taking the residual to +2. The next removes it all. After 32 sweeps the contact is back at −1 m/s. The correct impulse is 1/3 N·s.

**Test.** Prepare, rotate and refresh the same bundle, then run relaxation with odd and even caps. Require both to reach the same direct solution. Recompute the diagonal from the row actually applied.

## 10. Risk — the coarse line search reuses a cancellation-damaged curvature

`crates/kn-constraint/src/lone/solve/coarse.rs:94–116,135–143,226–244` (4763353).

In exact arithmetic the feasibility limit repairs round 15's clipping failure. In relaxation without gaps the descent proof applies to kinetic energy. In the biased pass the objective includes drift, penetration bias and diagonal softness. Even in relaxation the curvature check uses the same rounded matrix as the inverse.

An independent binary64 evaluation of the two-mode formulas gives a counterexample. Use unit mass and inertia against a fixed plane, normal x, both sides' y arms 1 and 1.000000021 m, z arms zero, λ = (10,10) N·s, no gaps, current vx = ωz = 1e−8 in SI units. The computed slope is −4.66092449e−16 and curvature 4.66092473e−16. The accepted α ≈ 0.999999948 changes the impulses by (−2.219487759, +2.219487735) N·s. Applying them gives vx and ωz both about −1.3304621e−8. Energy goes from 1e−16 to 1.77e−16 J. This is tiny in absolute terms and does not establish a macroscopic instability.

**Test.** Add that lane to the direct coarse energy test. Compare the actual velocity increment's work with the predicted line decrease. Check curvature from the summed linear and angular impulse before accepting a near-singular direction.

## 11. Risk — the six pile tests can compare one worker with one worker

`crates/kn-stress/src/fuzz/tests.rs:33–35`, `crates/kn-stress/src/fuzz.rs:110–124`, `crates/kn-stress/src/fuzz/physics.rs:350–377`, `crates/kn-physics/src/world/pool.rs:41–50,84–95` (4763353).

The six seeds are enabled individually. A pile has 5–125 dynamic boxes and a static ground, below the 128-tree cutoff. From an ordinary test thread the initial runs therefore use the calling thread's single-worker pool. The explicit one-worker comparison also runs serially. A worker-count regression can pass all six.

**Test.** Install the first run in an explicit multi-worker pool and the reference in a single-worker pool. Verify the actual pool sizes inside the physics step, compare hashes and check the invariants independently. Use a larger pile too to exercise the packed parallel threshold.

## 12. Nit — new library code still indexes fixed arrays

`crates/kn-constraint/src/lone/solve/patch.rs:106,173`, `crates/kn-constraint/src/lone/substep.rs:360` (a352e3d, 466d8ac).

The added expressions index `q.lambda[0]`, `inv_inertia[0/1]` and `lam[0/1/2]`. These literal offsets are in bounds, but violate the stated source rule.

**Test.** Check added non-test expressions for indexing. Destructuring preserves the arithmetic order.

## Other checks

- **Round 15.** The force reach now reads the current link mass and inertia at detection. The Schur check catches the reported two-shaft mixed null direction and falls back to the whole block. The brake test keeps the endpoint tolerances, checks every sample and tests both decelerations. I found no existing assertion loosened. The remaining issues with the other fixes are above.
- **Cylinder eyes (94198dd).** At the modeled planar poses the two hinge axes are perpendicular to the cylinder axis. For eye separation L > 0, the two swing columns and the axial slider column have determinant magnitude L². The ball adds just three position rows (`crates/kn-stress/src/scenes/machine/frame.rs:263–288`, `crates/kn-constraint/src/rows.rs:357–392`). This establishes local rank. Projection takes one linearized correction per block (`crates/kn-constraint/src/project.rs:120–125,165–184`), so exact finite-step closure is unverified.
- **Stamps (0ea28dd).** The fixed paths for 1, 2, 3, 4 and 6 terminals preserve evaluation, limiter handling, residual evaluation and row-major accumulation order. Five uses the general loop (`crates/kn-net-core/src/network/component/fixed.rs:40–113`, `crates/kn-net-core/src/network/component.rs:490–549`). I found no arithmetic-order discrepancy. I did not reproduce the scene hashes.
- **Ordering.** The hull returns candidate order, colouring is stable and the weld impulse reduction traverses bundles serially with a stable sort. I found no worker-dependent ordering in those paths. The contact-order sensitivity in finding 5 and the clone discrepancy in finding 2 have different causes.
