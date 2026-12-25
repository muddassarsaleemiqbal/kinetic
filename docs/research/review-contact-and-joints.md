# A fresh review of touching, bodies, joints, and what blows and wear do in the world (quality gate row W3)

Read whole by a session that wrote none of them (the main build), 2026-12-25, reading the code against the laws it cites: `kn-contact`, `kn-body`, `kn-articulation`, `kn-couple-impact` and `kn-couple-damage`. The laws were derived again by hand; the books themselves were not to hand, so constants were compared with memory and not with the printed page.

**`kn-body`, `kn-articulation` and `kn-couple-damage` have no fault found here. `kn-contact` could be made to search for ever, and `kn-couple-impact` held a post beside a car's rail up to a tenth too hard. Both are mended with this review.**

## 1. Faults, mended

- **A body flung out past 10¹⁶ m was looked for in the grid for ever** (`kn-contact/src/broad.rs`). The cells a box covers are walked by adding one, and past 2⁵³ one more no longer makes the next number, so the walk never came to its end. Past 2⁵² a cell now counts as the one at nought, as what is no number did already. `a_box_out_of_all_measure_covers_cells_that_end`.
- **A post just outside a car's rail was held as if it stood before the rail** (`kn-couple-impact/src/nose.rs`). The bumper is a lever on both rails and the post `s` off the middle meets `2 a P / (a + s)`, as the module says, but the code stopped `s` at the rail's own place `a`. Beyond it, until the bumper's end gives, the push was too high by `(s − a) / 2a`, 5 % at 5 cm with rails 1 m apart. `a_post_beside_the_rail_meets_the_lever`.

## 2. Notes

- **A bushing's springs lend their link inertia through the free motion** (`¼ h² k`, `dynamics.rs`), and the move that keeps the links' momenta (`momentum.rs`) holds that share for a sprung hinge, slider or ball but not for a bushing. Measured, it neither gains nor loses by it: a small steel pin thrown swinging at 280 rad/s from the corner of a tumbling plate, undamped, keeps 99.8 % of the pair's energy over ten seconds on a bushing of 1 to 10⁹ N·m/rad, and 99.9 % on a ball sprung as stiffly. Thrown at 1,300 rad/s, a turn of 5 rad a step, both read up to 6 % over for a moment and end at 99.8 %.
- **A cracked member** (`kn-couple-damage`, `cracked`) loses its section's share and its metal's share at once. That is the design's own rule (`damage-wear-structure.md` §5.3), not the crack counted twice; it takes a pull's section as it takes a bend's, which is the cautious side.
- **A wheel's nuts** slip by the load and the torque together once their sum passes what the face holds, all the way round, though the two pull the same way only once a turn.
- **A stiffness armature's lever** (`kn-articulation/src/stiff.rs`) is the distance between two joints, the full lever only where the pull stands across it: an upper bound.

## 3. What was checked by hand

- **`kn-body`:** the spatial products and their shift; the inertia of a box, a round box, a capsule, a wedge and a cylinder; the parallel axes; a body put together of parts; the film's friction.
- **`kn-contact`:** how far a turn moves a point, `θ ≤ π sin(θ/2)`; the conservative advance and its screw axis; the clipped face and which of its points are kept; the centres of round sides; the curvature of a cylinder cut askew; pairs met in more than one cell.
- **`kn-articulation`:**
  - *The free motion:* each joint's subspace and its velocity-product term, a ball's from its anchor; the three passes; the ball's articulated inertia in closed form with its armature; the bushing's slide with its own; dampers and drives solved within the step; Newmark's share of a spring; Runge and Kutta's stages with Munthe-Kaas's correction, a free root's acceleration with its `ω × v`; the inverse of a root's inertia by blocks and by one factor.
  - *Impulses:* the response, along a path and merged from two; the operational-space inverse; a cluster's; the force each joint passes and each weld inside a composite.
  - *What is kept:* the links' momenta through a move, the half of the gyroscopic term that is missing without it, a round link's spin; a free tree's centre, momentum and turn; the same through a change of its shape.
  - *Stops and mounts:* a stop as a condition on accelerations, by turns; the elastic centre of several mounts, `[(tr K − K) c]×`; when a snubber is met, and the step while it holds.
  - *Steps and rest:* a leaf's wobble on its carrier and a free top's; a lone body's levers; the farthest point by the inertia's trace, `√(1.5 Σ I / m)`; the window that says a tree is still.
- **`kn-couple-impact`:** the first fold's peak falling so that the fold takes the mean's work; a tube struck at an angle, folding or bent over at its root; the row's work by the mean of the speeds; two zones in series; the bumper's four hinges, `4 a M / (a² − s²)`; a frame's lean by its diagonals, `4 b h sin γ`; a leaf's gap; a door's latch, seal and pinch; the hole a torn sheet leaves; what stands behind a zone.
- **`kn-couple-damage`:** Holm's constriction under a lug; Clausius and Clapeyron's pressure over boiling brake fluid and the vapour's volume; a bearing's drag, heat and reference flow by ISO 15312; VDI 2230's threads, undone and twisted off, and a rolled thread's endurance; a stud bent between hub and nut; the leak round a centre joint's spool, `π d h³ Δp / 12 μ L`; Barlow's burst; a section rusted from its faces; a buckled rod's fold; a mode driven by its body's own acceleration, turning and turned; a drawn frame laid on what it stands by.

## 4. Not checked

- The tests' own hand calculations, beyond those the mends touch.
- What these crates call in others: the crush, wear, corrosion and weld laws are `kn-impact`'s, `kn-wear`'s, `kn-corrosion`'s and `kn-structure`'s, read in reviews of their own.
