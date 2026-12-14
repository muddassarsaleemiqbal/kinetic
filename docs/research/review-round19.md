# Round 19 physics review

Static review of `6292f01..22a9861`. Locations refer to `22a9861` under `crates/` unless stated. No builds or tests run. Numbers below are hand calculations except where explicitly attributed to §35.

**#91 is a valid minimum-change projection for one global invariant. It leaves the split integrator inconsistent.** The most direct counterexample is a passive slider already at its stop.

## 1. Bug — a loaded stop creates kinetic energy while total angular momentum passes

`kn-constraint/src/drift.rs:49–51`, `block.rs:131–133,155–163`, `project.rs:66–68`, `kn-articulation/src/momentum.rs:93–104`.

Put two 2 kg spherical bodies 1 m apart on a free radial slider. Start at its upper limit, zero slide rate, both spinning at 10 rad/s about z with centre velocities given by that rotation about the midpoint. No gravity, friction, drive, previous impulse or other contact. In the exact motion the stop supplies centripetal force without work.

Let Δr be the free extension, u the free end rate. Initially r″ = rω², so Δr ≈ ½rω²h² and u ≈ rω²h. The upper row gets c = −Δr + hu. It allows outward speed c/h ≈ ½rω²h. The move lands at the stop, the projection targets zero gap, and the untouched block skips relaxation. Even repeating that same inequality allows the same speed. Here the slider axis does not change during the radial impulse move. Remapping preserves the radial speed, and the rigid turn leaves it alone.

At the original radius and restored angular momentum the rotational energy is back at its initial value. The radial kinetic energy is extra. At h = 1/240 s, expect about **0.208 m/s outward and 0.0217 J gained** (reduced mass 1 kg). The end-rate defect is in the split. Restoring the rotational energy exposes it.

**Test.** Check the very first substep for zero gap, no outward rate, no energy increase and constant central angular momentum. Repeat at half h. The predicted speed halves and energy error quarters.

## 2. Bug — an unpowered ball-jointed link receives spin through its centre

`kn-articulation/src/momentum.rs:141–149`, `kinematics.rs:124–129`, `rk4.rs:259–265`.

Split the root mass in test 1 into a 1 kg carrier and a 1 kg spherical rotor with coincident centres, contacts disabled. Attach the rotor by an ideal ball at its centre with zero initial world spin. Give it the carrier's linear velocity. No force through this joint can change the rotor's own angular momentum.

During the radial correction the relative tangential speed stays fixed before remapping. Shortening the separation by Δr removes orbital momentum μ Δr v_t. The bare remap can keep the rotor's zero spin, since its three spin directions are independent. The subsequent rigid turn adds μ Δr v_t / I_locked,z to **every** body's z spin, including the rotor's. Preserving relative joint rates here violates an independent conserved momentum.

**Test.** In test 1 with the rotor, compare its intrinsic angular momentum immediately before and after the final turn. Require zero throughout, alongside the existing total check. Also check a freely spinning rotor retains its initial spin.

## 3. Bug — the first momentum target can come from discarded velocities

`kn-physics/src/world/topology.rs:158–175,198–201`, `kn-articulation/src/rk4.rs:218–228,259–262`, `dynamics.rs:67–69,101–102`, `kn-physics/src/tests/momentum.rs:52–60`.

Grafting sets joint rates and recomputes poses only. The first target reads cached link velocities before the dynamics pass reconstructs them. Take two 1 kg spheres at x = ±0.5 m, inertia 0.025 kg m² each, joined by a z hinge at the midpoint. The left root travels at +1 m/s along y, the other is stationary, both spins zero. The hinge rate is zero. The cache gives Lz = −0.5, while the reconstructed motion translates both at +1 with Lz = 0. The new turn adds −0.5/0.55 rad/s to both. Linear momentum still doubles from 1 to 2 kg m/s, and kinetic energy goes from 0.5 to about 1.227 J. The pre-existing graft lost linear balance. #91 now mixes two different initial states.

**Test.** Join those bodies in zero gravity and check P, L and energy across attachment and step zero. Repeat with a tiny through-centre force, which disables the initial target. The resulting spin must vary continuously as the force tends to zero. The current drift helper skips step zero and samples whole steps only.

## 4. Bug — an idle external row or an internal rope admits an internal couple

`kn-constraint/src/substep.rs:216–241`, `rows.rs:345–357`, `ropes.rs:31–57`, `kn-articulation/src/momentum.rs:66–71`.

Any external row selects the entire post-solve total, even at zero impulse. Every rope is classified external, including a straight span between two links of the same tree. An internal loop with separated anchors then contributes (x_b − x_a) × Δλ to the target. For a 1 mm x gap and a 1 N s y impulse that is 0.001 kg m²/s along z with no external torque. A real external impulse also admits this extra couple. The analogous all-or-nothing free-motion switch is at `held.rs:53–66` and `momentum.rs:157–160`.

**Test.** Repeat the spinning triangle with a same-tree point-to-point rope and separately with a separating speculative floor contact. Check zero added impulse in the idle case, and unchanged L. For an active external row check ΔL against its actual moment alone, accounting for held impulses exactly once. Use a row-level fixture with the gap above to isolate the target selection.

## 5. Bug — two coupled rows still bypass a stop on the first substep

`kn-constraint/src/reach.rs:49–75,78–93`, `rows.rs:300–306`, `block.rs:129–133`.

Summing isolated estimates ignores negative off-diagonal response. Use parallel sliders, zero gravity and no contacts. A (1 kg) slides on the world with upper gap 0.12 m. B (1 kg) slides on A. X (1 kg) and D (1000 kg) slide on the world. Only D moves, at −8 m/s. Couple the joint coordinates as B + 10X − 10D and B − 10X − 10D. Use h = 1/240 s, one substep and one exact block.

Both residual speeds are 80, both drift-adjusted position errors zero. Diagonals are 102.1, cross response −97.9, and each impulse changes A's velocity by −1 per unit. The screen predicts 2 × 80 / 102.1 / 240 ≈ **0.00653 m**. A is unnamed and outside the 0.1 m margin. The coupled solve gives equal impulses −80 / 4.2, so A travels **0.15873 m**. No held impulse is needed.

**Test.** Assert A's upper row is present before block formation and travel ≤ 0.12 m after the first step. Compare against unconditionally forming the limit. This is separate from #92.

## 6. Bug — dynamically added stops miss the free-motion drift

`kn-constraint/src/rows.rs:214`, `substep.rs:85–96`, `reach.rs:67,91–94,103–113`, `drift.rs:49–51`.

The extra rows are inserted after drift adjustment, using the free-end gap directly. In test 5 remove X, keep B − 10D, start A and B at +10 m/s, D at −6 m/s and set the gap to 0.17 m. A's unconstrained coupled speed is 10 + 60/2.1 ≈ 38.57 m/s, travelling 0.16071 m, short of the stop. The free gap is 0.12833 m, so the reach pass adds a row. Its missing +h × 10 term caps A at 30.8 m/s instead of 40.8. It brakes early and the active projection targets the stop.

**Test.** Compare that first step with the limit removed and with the same limit formed before drift. Require equal travel and speed and zero stop impulse.

## 7. Bug — the first member of a full cluster's successor bypasses the new guard

`kn-constraint/src/solve/cluster.rs:13,52–59,68–69,101–110`, `solve/chain.rs:86–99`.

Give hinged arm A on root R eight children. Process one ground row per child, then A. The eight slots at handle A fill before A itself joins. Its row ends the full cluster, deferring the children's impulses. Starting A's new cluster at R moves up and marks A. Only an existing cluster checks `fits`. The new cluster calls `member(A)` directly, so A's own hinge share is missing from the pending sum again.

**Test.** Extend `solve/chain/tests.rs:69–104` with eight distinct children, a nonzero transverse impulse on the first, then A. Compare A's read with the immediately pushed reference at the existing 1e-12 tolerance. Include seven children as a control.

## 8. Bug — #92 removes the active two-coupling regression

`kn-physics/src/tests/stops.rs:148–179`, `kn-constraint/src/held.rs:118–131`, `docs/decisions.md:4002–4005` (repository root).

The 4/1/1000 kg rig now checks that the unrestricted pair passes the stop. The final tolerance remains 1e-9 m, but the formerly active test now has `#[ignore]`, disabling the calibration and the stop check together. §35 reports overshoots of 0.16 mm and 1.1 mm in the first two steps. This violates the explicit no-disabled-tests rule in `CLAUDE.md`.

**Test.** Run the strengthened four-step assertion as an ordinary test and retain an independent active check for the unrestricted rig and row insertion. Fix the held-force path without changing the tolerance.

## 9. Bug — the wrong frame can still pass the cut check

`kn-structure/src/frame.rs:334–341`, `member.rs:119–127`, `influence/cut.rs:92–96,121`.

Only area represents the section. Change a surviving beam of a redundant plate from 20 × 40 mm to 40 × 20 mm. The area bits are identical and one bending inertia changes by a factor of four. The check passes and release columns calculated with the other stiffness are combined with the original table. Material stiffness is omitted too. This is an API defect, with no demonstrated impact on scene I.

**Test.** Extend `influence/tests.rs:312–320` with the swapped rectangle, then a change of elastic modulus alone. Require `CutError::Frame` and an unchanged table.

## 10. Bug — nearly collinear nodes still lose moment balance

`kn-structure/src/frame.rs:281–303`.

For nodes (−1,0,0), (1,0,0), (0,ε,0) m with ε = 1e-7, apply only a unit y moment at (0,1,0). All three are selected. J is diagonal with entries 2ε²/3, 2, 2 + 2ε²/3. The determinant selects the line fallback. The nearest-to-farthest line tilts by about ε, so the residual placed on the nearest node has x component about ±ε. The force distribution produces only order ε³ in x. The net spurious moment is about 1e-7 N m. The exact line case from round 18 is fixed.

**Test.** Repeat `frame/tests.rs:180–190` with these nodes in both endpoint orders. Keep the existing 1e-12 balance tolerance. The actual moment carried by the forces is J times the chosen rate.

## 11. Risk — a newly split chassis still misses due weld checks (#93)

`kn-stress/src/scenes/vehicle/groups.rs:182,234–238`, `train.rs:317–323`.

A fresh frame slot is empty for 480 steps. The early return skips even the direct solve on a due body. A second overloaded weld can survive two seconds after the first break at 240 Hz. §35 explicitly leaves this open.

**Test.** Split into an uncached frame under sustained overload and require the next scheduled check to evaluate the remaining welds.

## 12. Risk — the final turn can undo an external velocity constraint

`kn-articulation/src/tree.rs:469–471`, `momentum.rs:69–70,143–149`, `kn-constraint/src/substep.rs:121–129`, `kn-physics/src/world/topology.rs:81–93,171–174`.

A world-rooted tree correctly skips both turns. A world pin on a non-root link can instead be a loop on a floating root. Such a pin and an external contact keep the post-solve momentum, including the reaction. The turn still runs after relaxation. A point at offset d from the centre gains δω × d, with no further constraint pass. A previously stationary pin 1 m along x gains 0.01 m/s along y for a 0.01 rad/s z correction. This is a sensitivity calculation, not a measured residual.

**Test.** Pin a non-root link of a moving articulated assembly to the world off-centre, then strike an internal stop. Measure point velocity at the final pose immediately before and after the turn. Repeat for a sticking ground contact and compare with the equivalent world-rooted model.

## 13. Risk — a cached load index can return another body's force

`kn-physics/src/world/edit.rs:147–155,175–185`.

The documented unchanged-world precondition is respected at `kn-stress/src/scenes/vehicle/train.rs:298–312`. The public index has no lifetime or generation check. If pair slot 0 changes from A–B to C–D on the next step, reading A through the old index returns C's side of C–D.

**Test.** Replace the only contact between reads. Require invalidation or agreement with a fresh scan, including zero loads for A.

## Interpretation and remaining checks

At fixed pose let L be the current central momentum and δ = I_locked⁻¹(L_target − L). A rigid velocity increment is the minimum mass-norm change that supplies the missing angular momentum at fixed total linear momentum. Its inner product with any alternative's difference is δ dotted with that difference's zero angular momentum. This justifies the projection for those constraints alone. Its kinetic work is **δ·L + ½ δ·I_locked δ**, of either sign. A loss at a dissipative impact is expected. Finding 1 uses a stationary limit without impact.

The two #91 assertions were re-enabled at 1e-12. They observe an enforced total, so an erroneous internal couple can disappear from that measurement. Check pre-correction residuals, external impulse balance, independent free spins, energy and constraint residuals as h decreases. The direct link update in `e35b17c` implements the same rigid field in exact arithmetic. Its summation order differs from `52299ce`.

[Discrete mechanics and variational integrators](https://www.cambridge.org/core/journals/acta-numerica/article/abs/discrete-mechanics-and-variational-integrators/C8F45478A9290DEC24E63BB7FBE3CEB5) relates discrete momentum conservation to symmetry of the discrete action. [Dynamics of Connected Rigid Bodies in a Perfect Fluid](https://arxiv.org/pdf/0809.1488) applies a Lie-group variational scheme to ball-connected bodies and separately evaluates energy and momentum in Fig. 2. [Conserving integration of multibody systems](https://link.springer.com/article/10.1007/s11044-024-10001-9) derives a separate discrete energy balance for constrained dynamics. None gives this split a symplectic or energy guarantee merely from using rotations and resetting L.

The shared-face intersection, exact-line spread, scaled ultimate band, port documentation, pivot initialization and pool registration race address their stated cases. The screen test permits either fallback or agreement, so §35 says it also passed before the change. The one-row shortcut calls the same matrix builder. I found no new unsafe code or worker-dependent reduction in the reviewed paths. Thread-count bit identity remains untested here.
