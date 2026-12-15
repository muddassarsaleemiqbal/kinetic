# Crate patches: a face contact's points as one coupled solve in `kn-implicit` (2026-12-15)

Branch `spike/crate-patches` (worktree `/Volumes/External SSD/kn-patch`, base 210af7a).

## Baseline (210af7a), one rig, landing frames 13..36 (`pickupone 60 13 36`, profile)

Residual probe: after the step's 12 sweeps, one more point-by-point sweep on a copy; the largest body velocity change.
- 92 steps: mean of the per-step max dv 1.70 mm/s, dw 9.2 mrad/s; 29 steps > 1 mm/s, 3 > 10 mm/s.
- pairs.solve 0.380 ms a frame (load 12, includes the probe sweep).

## Attempt 1: face patches as coupled 6-mode blocks (measured, not taken)

`block.rs` (in `patch-blocks-trees-attempt.diff`): a 3–4 point face's impulses restricted to its six rigid modes (normal
plane: push + two tilts; tangent: two forces + twist, shared by warm-start load), Galerkin 6x6 LDLT once a step,
all-or-nothing (a point would pull or slide -> the patch swept point by point). Hand test (cube on ground: four equal
impulses m g h / 4, velocity zeroed in one step) passes.

Landing frames (one rig, profile build, 92 steps): 81 patches a step, almost all 4-point; blocks tried 82 a sweep, taken
43 % (lifts 36 %, slides 21 % of tries). Per-sweep change in late sweeps about -20 %; residual after 12 sweeps
unchanged (1.67 vs 1.70 mm/s); never stopped early (11.8 sweeps a step); pairs.solve slower (+20 %).
Splitting off the not-yet-touching points (speculative, 43 % of patches have 1–2 such corners) cut lifts 6x; no
convergence gain.

## Attempt 2: sticking faces as exact trees (articulated-body elimination; measured, not taken)

`tree.rs` (same diff): Kruskal forest of face patches (most loaded first), each tree solved exactly leaf-to-root
(Baraff 1996 / Featherstone ABA with 6-DOF welds-with-targets), factors once a step, all-or-nothing per tree, faulting
patches cut and the forest rebuilt. A clean 4-crate column on fixed ground converges in ~2 sweeps a step (vs 10.7 for
blocks alone). On the landing: the chassis-wide tree (40+ patches) is never taken (0 of 72 first sweeps): some face
always rocks or slides; after cuts only small trees remain; no gain. Hubs (bodies with >= 3 faces) as frozen parents,
columns as trees: trees taken 77–87 %, still no gain.

## Why: what the landing's error is

A reference solve (400 point sweeps from the step's end state) shows:
- the 12-sweep solution is on average **31 mm/s** (largest body velocity) from converged, 70 of 92 steps > 10 mm/s,
  while "one more sweep" changes only 1.7 mm/s: the sweeps converge with a ratio near 0.93–0.98 a sweep;
- 100 point sweeps still leave 8 mm/s;
- at the converged solution 62 % of face patches have a corner at zero load (rocking / tilted), 22 % slide, 15 %
  stick: sticking-face blocks and trees cannot represent most of the landing;
- the largest errors are the top crates' (16 mm/s, 33 mrad/s on average) and bottom crates' angular (20 mrad/s): the
  columns' rocking modes, not the chassis (1.9 mm/s) nor single faces;
- every contact keeps changing: at sweep 11, 70 % still change by > 0.1 mm/s (no locality to skip).

## Found on the way: warm start lost where loose bodies touch the ground

`warm_lookup` binary-searches the previous step's contacts by `(body_a, body_b)`, but the list is the loose bodies'
ground contacts (`body_a = usize::MAX`) first and the sorted pairs after: not sorted. Where both kinds exist the search
misses and every pair (and ground) contact starts from zero (a 2-crate column on the ground: all eight start at 0 every
step). B-pickups has no loose ground contacts (unaffected).

## Attempt 3 (other levers measured): NNCG, symmetric sweeps

- Nonsmooth nonlinear conjugate gradient over the point sweeps (Silcowitz, Niebe & Erleben, *Vis. Comput.* 26, 2010):
  10 sweeps reach 27.4 / 1.56 mm/s (converged / next) against 12 PGS sweeps' 31.5 / 1.69: about 17 % fewer sweeps,
  eaten by its per-sweep vector work (copies, two passes, ~20 % of a sweep). Not taken.
- Alternating sweep direction: worse (43.6 / 7.9 mm/s at 12). Not taken.

## Candidate: a face as a press and a grip (commit a4c46cb)

`grip.rs`: each face (consecutive points, same pair, normal, friction) is one sweep unit, its two carriers' velocities
held in registers through it:
- **press**: the touching points' normal impulses on the face's three rigid normal modes (push, two tilts), 3x3
  Galerkin solve factorised once a step, taken where no point would pull (89 % of tries; 65 % of the landing's faces
  have one), else the points one by one; points not yet touching always one by one;
- **grip**: the face's friction as one coupled 3x3 unit on its force and twist modes (the points' tangent rows
  restricted to the modes that move rigid bodies), bounded by the face's ellipsoidal limit surface
  `|f|²/(μN)² + τ²/(μM)² ≤ 1` (Goyal et al. 1991; Howe & Cutkosky 1996), `M = Σ λᵢ|dᵢ|`; a single point keeps its
  Coulomb disk. The warm start's tangents are projected onto the grip's modes (the rest taken back off the velocities).
- sweeps stop once one changes no contact's relative velocity by > 1e-5 m/s (never on the landing; most settled
  frames have no pair contacts left: the crates merge as cargo).

Hand tests (`pair/grip/tests.rs`): a 12 kg cube resting flat takes `m g h / 4` on each corner, no friction, velocity
zeroed; on a 20° slope with μ 0.5 it sticks (N = m g h cos θ, F = m g h sin θ); at 30° it slides with F = μ N and keeps
g h (sin θ − μ cos θ) down the slope. (Point-by-point normals leave the flat cube's corners at 0.153/0.092 N·s:
statically indeterminate, the press shares them equally.)

Landing frames, one rig (92 steps), profile build with the residual probe (largest body velocity change, mean a step):

| | next sweep | to converged (400 sweeps) | steps next > 1 mm/s |
|---|---|---|---|
| baseline, 12 point sweeps | 1.70 mm/s | 31.2 mm/s | 29 |
| press + grip, 12 sweeps | 1.46 mm/s | 31.4 mm/s | 24 |
| grip only, 12 sweeps | 1.43 mm/s | 30.8 mm/s | 28 |
| grip only, 10 sweeps | 2.00 mm/s | 34.5 mm/s | |

(each solver's own converged solution; the grip changes the friction model, so the two converged solutions differ.)

pairs.solve a landing frame, alternated, load 7–8: baseline 0.330/0.335/0.331 ms, press+grip 0.294/0.302/0.297 ms
(**−10 %**); whole landing frames (non-profile) 20.24/20.31/21.07 → 18.68/19.90/19.55 ms for 23 frames (−2…−8 %).
Far from the 0.15 ms target: the sweep count cannot fall (the error is the columns' rocking, not a face's own
coupling), and per sweep a face (4 normals + grip) costs about 50 ns.

### First stress pass (a4c46cb): A-monster fault found

A-monster went NaN at frame 534 (266 unconverged, 21 ms average, 489 ms worst): 39 press blocks a run had
det/diag ~1e-16 (singular) and were inverted. Fixed in 390b111: a block is inverted only if det > 1e-9 x the
diagonal's product (Hadamard bound); a press that is not falls back to the point sweep, a grip to a damped Jacobi
step (1/3 of the diagonal inverse). A-monster then 4.95 ms, 0 unconverged. Other scenes of that pass: all 0 faults,
same hash on 1 and 10 threads; B-fleet short-stepped 14 -> 19, F 16 -> 21, A 0 -> 2 (behaviour changed, still 0 faults).
