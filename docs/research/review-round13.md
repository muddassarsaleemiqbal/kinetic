# Round 13 physics review

Reviewed `7460594..2be681a`. Locations refer to `2be681a` and are relative to the repository. I read the commit log, project guidance, decision 29, the prior review and the relevant source snapshots. These are static findings and hand calculations. I ran no builds or tests. The tests below are proposed regressions.

## 1. Bug — Two bodies can pass through each other inside their four-step bounds

`crates/kn-contact/src/broad.rs:264–283`, `crates/kn-contact/src/narrow.rs:106–126`, `crates/kn-physics/src/world/step.rs:39–55`, `crates/kn-physics/src/world/api.rs:262–290`

The broad phase allows each body's absolute speed times the span in every direction. The narrow phase uses their relative speed at detection. Containment in the first bound cannot guarantee coverage by the second. Applying a force invalidates the packed state but leaves the search schedule unchanged.

**Test.** In zero gravity at 240 Hz with `detect_steps = 4`, start two spheres of radius 5 mm, centres 40 mm apart on X, both moving at +12 m/s. The 30 mm surface gap exceeds the narrow search's 22 mm reach. After step 1, brake only the leader with a central force of `−12 m / h` for step 2. It travels 25 mm while the other travels 50 mm (`crates/kn-articulation/src/rigid.rs:94–98`). The remaining surface gap is 5 mm. In step 3 the rear sphere advances another 50 mm and finishes 35 mm ahead of the other centre. Both displacements are within the original 200 mm allowance. Assert that ordering is preserved and compare with detection every step. This already fails by arithmetic at the default physics rate. Scene H uses this cadence, though its stock boxes are much larger.

## 2. Bug — A loop between trees lets two welds break on one load path

`crates/kn-physics/src/world/readout.rs:147–175,190–195`, `crates/kn-physics/src/world/topology.rs:81–93`

The loop flags only affect cuts that already have the same tree key. A tree weld claims its own tree alone. A loop joining two trees therefore leaves the two tree welds eligible together unless the loop itself was selected for breaking.

**Test.** Use four equal free bars A–B–C–D in zero gravity. Put 5 mm square steel members on AB and CD, with an unbreakable fixed BC. Build A→B and D→C first, then B→C. C is a non-root so BC becomes a loop. Pull A axially outward at 60 kN for one step. The loads on AB and CD are 45 and 15 kN by equal acceleration, both above 11.75 kN ultimate (`crates/kn-body/src/material.rs:27–32`). AB is worst. Its cut removes the only applied load from B–C–D. The selection nevertheless takes CD too. Build A→B→C→D as one tree and only AB qualifies for selection after the first cut. Assert only AB breaks in both builds, with composites on and off.

## 3. Bug — The cap discards independent one-step overloads

`crates/kn-physics/src/world/readout.rs:120–145,159–179`, `crates/kn-physics/src/tests/breaks.rs:174–206`

Selection is deterministic for identical inputs, sorted by descending utilisation and then ascending joint ID. Only the first eight eligible failures survive. There is no pending record for other independent failures. The next readout replaces their loads. The test applies the overload twice.

**Test.** Use nine spatially isolated copies of a bar fixed to a wall by a 5 mm square steel member in zero gravity. Pull each axially away from its wall with 20 kN for exactly one step, then apply nothing. Check all nine exceeded ultimate, eight broke immediately and the ninth breaks on the next step. The ninth instead reads zero and survives indefinitely. Compare the selected IDs on one and multiple threads. Separately, the preselection loop explodes every overloaded composite before enforcing the cap, so eight also fails to bound the amount of rebuilding.

## 4. Bug — A mid-span clone skips the first escape check for general trees

`crates/kn-constraint/src/lone/substep.rs:56–57,81–85`, `crates/kn-physics/src/world/detect.rs:60–75`, `crates/kn-physics/src/world/step.rs:40–48,74–82`, `crates/kn-physics/src/tests.rs:148–183`

Cloning resets the packed solver, including its general-tree list. When nothing sleeps, detection consults that empty list before replanning. The world retains the original detection counter and edit stamp. The packed escape flag covers only packed bodies. The clone test uses loose boxes and clones before each group of four steps.

**Test.** Put a 5 mm radius sphere on an X slider anchored to a separate static support, 60 mm clear of a 5 mm plate, at rest in zero gravity. Use four-step detection and no sleepers. After step 1 apply a central force for a 20 m/s velocity change in step 2. Clone immediately afterwards. The slider has left its original bounds by 41.67 mm. Step both worlds once. The original searches again while the clone travels another 83.33 mm without a plate contact. Assert identical detection counters, poses and velocities and no crossing.

## 5. Bug — A held loop force enters the composite and its rider at different lever arms

`crates/kn-constraint/src/rows.rs:337–358`, `crates/kn-constraint/src/substep.rs:112–125,189–199`, `crates/kn-articulation/src/momentum.rs:37–43`, `crates/kn-articulation/src/dynamics.rs:113–135`, `crates/kn-articulation/src/composite.rs:68–80`

A loop's linear row saves its lever at the end of free motion. After position correction, the momentum pass rebuilds the link bias with the held force at the corrected lever. The link then receives only the impulse change at the saved lever. The rider receives the entire impulse at the saved lever. The difference in their external moments is `(r_corrected − r_free) × F_held`. Ordinary unheld contact impulses do not have this particular mismatch.

**Test.** Hinge a horizontal two-piece welded beam to a wall at the left and close a ball loop from the right-hand rider to a second wall at the tip. Preload vertically for one step, then change the applied moment about Z so the free motion turns before the loop corrects it. Compare the first entry of `weld_forces` with the link's transmitted wrench `dyn_.dv` about the same point. They must agree. For a 0.5 m horizontal lever from the composite centre, a 0.1 rad free turn corrected back to horizontal and a 10 kN vertical held force, the missing moment is `5000 (1 − cos 0.1)`, about 25 N·m. This is a conditional hand value, not a measured run.

## 6. Bug — A broken coupled joint can keep driving the surviving shaft

`crates/kn-physics/src/world/topology.rs:248–268`, `crates/kn-constraint/src/held.rs:114–127`, `crates/kn-constraint/src/view.rs:66–77`, `crates/kn-constraint/src/rows.rs:387–409`, `crates/kn-physics/src/world/readout.rs:88–90`

This is a pre-existing split hazard for breakable hinges and sliders. A break clears the joint's impulses but leaves the coupling's impulse intact. The free-motion pass applies it to each surviving term. The constraint builder rejects the entire coupling when any term is broken, leaving no row to cancel or update that force. A fixed weld alone cannot be a coupling term.

**Test.** Couple two identical independently grounded rotors 1:1. Drive one and load its breakable bearing transversely above ultimate in the same step. Confirm nonzero coupling impulse at the break. Remove the drive and all loads. Assert the surviving frictionless rotor coasts at its release rate and coupling effort vanishes. The stale term supplies `ratio × lambda / h` each subsequent step.

## 7. Bug — A common translation creates slip at a round contact

`crates/kn-constraint/src/rows.rs:246–266`, `crates/kn-constraint/src/drift.rs:34–48`, `crates/kn-body/src/spatial.rs:51–60`, `crates/kn-constraint/src/solve.rs:330–346`

The start velocity is sampled at the free end's world point. Adding a common velocity U to both bodies adds `ω_start × (h U)` to that shifted start velocity. The end velocity and drift have no matching angular term. After the trapezoid average the biased friction speed changes by `½ h (ω_start × U)·t` for a spinning general link against a nonrotating platform.

**Test.** Press a sphere with a small coaxial body welded above it onto a free horizontal slab. Spin the assembly about vertical Y at 30 rad/s. With a central downward load and zero gravity, the bottom point has zero tangential slip. Repeat with both bodies translating at 3 m/s along X. Compare the biased Z friction target and relative lateral displacement. At 240 Hz the target differs by 0.1875 m/s in magnitude. The relaxing sweep comes after positions are advanced. A stationary slope test cannot expose this frame dependence.

## 8. Bug — Blocked warm-start friction survives after the normal unloads

`crates/kn-constraint/src/solve.rs:134–137,279–284,337–355,423–437`, `crates/kn-constraint/src/substep.rs:185–200`, `crates/kn-physics/src/world/topology.rs:106–111`

A tangent with a kept impulse gets its mass eagerly. If the direction has become blocked, the sweep skips that zero-mass row, and its partner excludes it from the disk solve. Its old impulse survives even at zero normal force. The readout still attributes it to the body and its joint.

**Test.** Slide a sphere on a horizontal floor to obtain a nonzero friction impulse. Graft it to a vertical slider on a separate static support at its current pose. The floor pair remains. Apply enough upward force to unload the floor while its manifold is present. Both tangents are now blocked. Assert every retained point satisfies `|λ_t| ≤ μ λ_n`, in particular zero tangential impulse at zero normal, and the slider reads no lateral floor force.

## 9. Bug — A composite can sleep while a rider is moving above the sleep limit

`crates/kn-articulation/src/rest.rs:7–31`, `crates/kn-physics/src/world/composite.rs:213–233`, `crates/kn-physics/src/world/step.rs:358–373,434–441`

The inertia-derived reach is a cuboid estimate. It cannot bound the distance of a light outlying rider from the composite centre. Merging removes that rider's individual speed check.

**Test.** Weld a 1 m long, 5 mm square steel rod end-on to the middle of a 100 mm steel cube's face. In zero gravity spin about Z through the combined centre at 0.2 rad/s, with the rod along X. The mass ratio is 40:1. The centre is 13.4 mm from the cube centre. The merged reach is about 0.187 m, giving 0.037 m/s, below the 0.05 m/s threshold. The rod centre alone moves at 0.107 m/s. Step for 0.6 s and assert that both the merged and unmerged versions remain awake and retain their spin.

## 10. Bug — Early searches can postpone sleep indefinitely and then credit old time to new bodies

`crates/kn-physics/src/world/step.rs:44–55,104–113,412–429`

Every early search resets the detection counter. Sleep updates require that counter to reach the end of a span. Elapsed sleep time keeps accumulating globally, and the next update credits the entire interval using only the last speed sample.

**Test.** With four-step detection and zero gravity, keep a stationary box in one area and add a distant static body each step for 130 steps. The box stays awake beyond 0.5 s. Add an isolated body moving at 0.04 m/s and take four steps with no further edits. The new body gets over half a second of still time in its first 1/60 s and is stopped. Assert the old box sleeps on schedule and the new one stays awake.

## 11. Bug — Removing a sleeping body's support leaves it suspended

`crates/kn-physics/src/world/edit.rs:46–80`, `crates/kn-physics/src/world/step.rs:26–35,56–64,320–347`, `crates/kn-physics/src/world/islands.rs:42–57`

Removing a floor deletes its contact pairs without waking the supported island. The edit does trigger one search. With no awake neighbour, nothing wakes the box. Subsequent steps take the all-asleep return. The missing wake predates the shortcut. Direct finite forces and valid drive setters do explicitly wake their targets.

**Test.** Settle a box on a lone static floor until asleep, remove the floor and advance 60 steps at 240 Hz. Assert immediate wake and about 0.306 m of free fall. Repeat at both detection cadences and with a sleeping welded bracket.

## 12. Risk — The spin exemption ignores contacts and attachments on non-head riders

`crates/kn-physics/src/world/step.rs:268–287,539–550`, `crates/kn-articulation/src/tree.rs:284–299`

The read flags are per body. A merged leaf consults only its head body's flag. An axisymmetric inertia tensor does not imply that its attached contact geometry is axisymmetric.

**Test.** On a moving carrier hinge a hub about Z at 120 rad/s. Weld four equal small cubes at equal radii 90° apart in the XY plane. Place a stop within contact range of one cube only. The merged inertia has equal transverse moments and the hub is unread. Assert the cube's flat contact requires at least two substeps as it does unmerged (`120 / 240 = 0.5` rad against the 0.25 rad limit in `crates/kn-articulation/src/stiff.rs:52`). The missed flag is definite. The impact error depends on the rig.

## 13. Risk — The cambered disc test starts with reversed spin and both camber tests run below the split threshold

`crates/kn-physics/src/tests/rolling.rs:143–146,193–227`, `crates/kn-physics/src/world/step.rs:213–227,308–317`, `crates/kn-articulation/src/stiff.rs:52`

The lone disc rotates local +X onto approximately world +Z and assigns positive spin. At the bottom this adds 10 m/s along +X to the centre's 10 m/s. The test integrates its own changing speed, so it can accept a sliding disc. Both tests use 28.57 rad/s, only 0.119 rad per step. The world returns one substep before consulting any contact flag. The crowned test also samples only the last of each four steps.

**Test.** Check initial tangential velocity at the lower rim, reverse the lone disc's spin and check final speed as well as distance. Exercise the hinged crowned axle above 60 rad/s, sampling every physics step, with a flat off-axis attachment as a positive control for splitting.

## 14. Nit — The disk energy guarantee omits a feasibility condition

`crates/kn-constraint/src/solve/disk.rs:5–10,101–145`, `crates/kn-constraint/src/solve/disk/tests.rs:21–33`

The unbiased minimisation gives a non-increasing energy comparison when the old impulse is feasible. The normal can shrink the disk between sweeps.

**Test.** With identity K, old impulse (2, 0), zero current slip and new radius 1, the required update to (1, 0) raises energy by 0.5 relative to the warm-started state. Compare against the feasible zero-impulse state as well. This example disproves the unconditional per-update claim, without establishing net energy gain over a step.

## Scope of the checks

The mass sum, centre, rotated central inertias and parallel-axis shifts in `crates/kn-physics/src/world/composite.rs:288–309` match the rigid-body formula. The ordinary contact path names each rider, accumulates its impulse, subtracts it in that rider's force balance and sums toward the parent (`crates/kn-constraint/src/rows.rs:211–228`, `crates/kn-constraint/src/substep.rs:189–199`, `crates/kn-articulation/src/composite.rs:68–96`). I found no sign or indexing error in that path.

I found no evidence of thread-count divergence or additional long-term stationary slope drift in this static review. Neither was tested at runtime.
