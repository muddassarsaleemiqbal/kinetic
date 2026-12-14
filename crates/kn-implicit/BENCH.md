# kn-implicit spike (physics plan P3): scene A results

Run with `cargo run --release -p kn-stress --example implicit -- [steps] [passes] [reference substeps]`. All paths run in
the same process on the same machine: today's physics (`kn-physics`, unchanged and still the default) and this spike, each
stepping scene A's crane at scale 1 with its real hydraulic network, controls and seed 1, at 1/240 s. Physics time is the
step alone; the networks and ports are timed apart. A third run, today's physics at 8 substeps a step (the network still
at 1/240 s), stands as the reference for accuracy. Ratios only: these are not M4 numbers, which need a run on the Mac.

Machine: cloud VM, Intel Xeon @ 2.10 GHz, 4 cores (1 thread each), 15 GB, Linux 6.18, rustc 1.97.1.

## Speed

| run (2,400 steps, 10 s) | physics a step | worst step | widest loop gap |
|---|---|---|---|
| today's physics, 1 thread | 2.409 ms | 9.57 ms | 4.41e-4 m |
| today's physics, 4 threads | 2.069 ms | 5.70 ms | 4.41e-4 m |
| spike, 1 thread, 4 passes | 1.446 ms | 9.70 ms | 2.86e-5 m |
| spike, 1 thread, 2 passes | 1.161 ms | 3.00 ms | 3.46e-5 m |
| spike, 1 thread, 1 pass | 0.814 ms | 2.58 ms | 2.90e-5 m |

Over 14,400 steps (60 s, drum layers in): today's 2.624 ms (1 thread), 2.380 ms (4 threads), spike 1.526 ms (4 passes),
reference 14.70 ms. Widest loop gap 6.09e-4 m today, 3.17e-5 m spike, 8.38e-6 m reference. No faults and no failed or
unconverged network solves on any. The spike's factor holds 2,759 unknowns in 1,552 blocks, factorised about twice a step.

### Against the plan's gate

P3's gate is 150 µs or less a tick on one thread on the M4. Today's physics takes 4.2 ms a frame there on one thread, 1.05 ms
a tick; it takes 2.41 ms a tick here, so this VM runs about 2.3 times slower, and 150 µs there is about 345 µs here. The
spike at 4 passes takes 1,446 µs, about four times the gate (60% of today's step where the gate asks for about 15%). The
one-pass spike (814 µs) is still twice over, and it is not usable: its hook ran to 3.30 m by 60 s where the reference
ends at 2.23 m. So P3 misses its gate, and P4 (porting every machine to this step and deleting today's core), which the
plan gates on P3, was not started.

## Accuracy against the reference (60 s)

| at 60 s | reference (8 substeps) | today's (1 substep) | spike |
|---|---|---|---|
| hook height | 2.2267 m | 2.1512 m (−7.6 cm) | 2.2399 m (+1.3 cm) |
| boom angle | 34.853° | 34.793° (−0.06°) | 34.895° (+0.04°) |
| main hoist drum turned | −8.404 rad | −8.627 rad (2.6% more) | −8.364 rad (0.5% less) |
| slew drift (not commanded) | 0.071 rad | 0.260 rad (+10.8°) | −0.047 rad (−6.7°) |

The drum and slew rows come from a one-off run with the joints printed; the rest is the example's output.

The first scene A run had the hook 33 cm off today's after 60 s: the spike wound rope on the hoist drums at the bare drum's
radius, where the drums hold two layers (`kn-rope`'s spool). The spike now follows the spool's layers (`Spool`), which took
most of that out; what remains sits closer to the reference than today's single-substep physics does.

## Not in the spike

No rope slip over rims (the crane's sheaves all turn with the rope, so scene A doesn't use it) or clamp at an empty drum,
no joint dry friction (the cylinders' seal friction is missing), no member stress or breaking, no sleeping, contacts only
against fixed boxes, one thread. It is deterministic run to run (same final-state hash); it is not bit-for-bit with today's
physics, whose own stress hash (a1ed42e8c80d0281) is unchanged by this branch.

# Physics plan P2: the linearly implicit network step

`kn_net_core::Settings::linear` (off by default) steps every network part with one linear solve from its last committed
potentials (a Rosenbrock-W step of order one, Steihaug and Wolfbrandt 1979) in place of Newton's loop, and moves each
store (volume, cylinder chamber, accumulator, tank) along its linearised flow (`Element::commit_linear`), so what one
node gives up another takes. A part whose solve leaves its laws out of balance by more than 1e6 times its tolerance (a
valve switching inside the step) is finished by Newton's method that step, the plan's guard for switching events. Run
with the example's fourth argument `linear`.

## Scene A (2,400 steps, 10 s; Newton beside linear, same machine)

| networks a step | Newton | linear, no fallback | linear with fallback |
|---|---|---|---|
| with today's physics | 0.703 ms | 0.21 ms, but the world faulted 2,697 times | 0.488 ms |
| with the implicit spike | 0.763 ms | 0.461 ms | 0.525 ms |
| network iterations a step (spike) | 111 | 34 | about 40 |

With no fallback, today's physics lost the luffing cylinder's hold within a second: the boom sagged, then threw up to 60°
at 4 to 5 s. With the fallback (about 1.5 of the 17 parts a step fall back with today's physics, 0.3 with the spike) it
held for 60 s:

| at 60 s | reference | today's, Newton | today's, linear | spike, Newton | spike, linear |
|---|---|---|---|---|---|
| hook height | 2.2267 m | 2.1512 m | 2.1178 m | 2.2399 m | 2.2373 m |
| boom angle | 34.853° | 34.793° | 34.785° | 34.895° | 34.894° |

The fallback's threshold was set by measurement: at 1e3 nine parts fell back every step and nothing was gained; at 1e7
one a step and the boom held (0.403 ms); at 1e9 today's physics lost the boom's hold at 4 s. 1e6 keeps a hundredfold
margin under that.

## Against the plan's gate

The gate is crane hydraulics in 45 µs or less a tick on the M4 (about 105 µs here) and conservation to 1e-12. The step
is 1.4 to 1.5 times faster than Newton's but about 4.6 times over the gate. Of the linear step's 0.43 ms (spike, no
fallback), stamping and factorising the 17 parts takes 0.145, moving them to the ports' motion 0.133, the ports'
finite-difference nudges 0.070 and the elements' commits 0.060: the plan's compiled typed stamps and analytic port
impedance, not built here, are what is left. Oil: the hydraulic test circuit (`kn-net-fluid`'s `linear` tests) holds its
oil to 1e-9 m³ (1 µL of 50 L) over a full cycle, not 1e-12 (Newton holds it to 2.3e-11). The rest is a product of two
small changes: a chamber's stiffness `V/β` is taken at its end-of-step volume where the solve took it at the volume the
rod was predicted to reach. Fixing it needs the network to hand each element the motion it was solved at.

Today's physics stays the default, and its stress hash (a1ed42e8c80d0281) is unchanged.

# Physics plan P1: whole-frame island tasks (spike)

`kn-stress`'s `islands` module and example (`cargo run --release -p kn-stress --example islands -- [frames] [machines]
[threads]`) step scene B's fleet two ways in one run: as today, one world and one stage, every step a barrier across the
world; and with each machine on a world and network of its own, all four steps of a frame in one task on the pool. The
fleet's machines stand 30 m apart and never touch, so no task needs rolling back: the plan's swept bounds, rollback on a
miss and stable-ID merges are not built, and neither is any change to `kn-physics`. This measures what the split is worth
and whether it changes the physics.

| scene B, 20 machines, 120 frames | a frame | worst frame |
|---|---|---|
| today, 1 thread | 317.4 ms | 412.6 ms |
| today, 4 threads | 138.7 ms | 182.6 ms |
| islands, 1 thread | 238.0 ms | 295.1 ms |
| islands, 4 threads | 67.6 ms | 90.9 ms |

Islands are 2.05 times faster than today on the same 4 threads, and scale 3.52 times from 1 thread to 4 (88%). On one
thread they also do a quarter less work (238 against 317 ms): the world-wide phases cost more over one big world than over
twenty small ones. Every machine's bodies and network ended bit for bit the same in all four runs, and again at 10 workers
(oversubscribed on 4 cores): splitting the fleet into islands changed no physics. No faults.

Against the gate (fleet at about 37 ms or less on the M4, bit for bit on 1 and 10 threads; A not slower): bit for bit
holds. The time needs the Mac: today's fleet is 148 to 153 ms a frame on one M4 thread by the plan and 317 ms here, so
this VM is about 2.1 times slower; the islands' 238 ms here is then roughly 113 ms of M4 work a frame, which would need
about 3.6 fully used performance cores to reach 37 ms. That is an estimate, not a measurement. Scene A is one island, so
the split neither helps nor slows it.

# Physics plan P1 in the engine: islands that join

The spike above is now built in properly, beside today's path and off unless used:

- `World::absorb` (`kn-physics`, `world/absorb.rs`) takes one world into another: the second's bodies, trees, joints,
  couplings, ropes, kept contacts and joint impulses, sleep, broad-phase boxes and paths, renumbered after the first's;
  its static bodies are the first's. `World::extent` and `World::moving_boxes` say where the moving bodies are and how
  fast they go. Test: two scenes stepped 1.5 s in worlds of their own, joined and stepped 1.5 s more, end bit for bit
  as one world that held both for 3 s.
- `Stage::absorb` (`kn-stress`) joins two stages, each network kept whole with its ports renumbered.
- `kn-stress::archipelago` steps a scene's machines as islands, each frame of each island one task on the pool. Before
  a frame every moving body's box is grown by how far its island could move in the frame (its fastest point's speed,
  plus 100 m/s² of surge, plus 0.25 m) and marked in a 2 m grid; islands that mark a cell in common are joined first.
  One box round each machine was tried first and was too coarse: a crane's jib reaches over its neighbour's carrier, so
  whole rows of the fleet joined. No rollback is built: the join comes before the frame, and a meeting the grown boxes
  did not foresee is counted as late (none happened).

| scene B, 20 machines, 120 frames, 4 threads, same run | a frame | worst frame | islands at the end |
|---|---|---|---|
| today, 30 m apart | 145.1 ms | 189.1 ms | |
| islands, 30 m apart | 72.3 ms | 92.9 ms | 20 (no joins) |
| today, 23 m apart | 143.9 ms | 182.6 ms | |
| islands, 23 m apart | 79.0 ms | 109.2 ms | 12 (8 joins, the last before frame 37) |

- 30 m (the fleet as built): 2.01 times today's speed, every machine bit for bit the same as today's, on 1 and 4
  threads. The grid's cost is inside the figure (72.3 against the spike's 67.6 ms is within run-to-run spread here).
- Two cranes 23 m apart, 240 frames: their jibs come within reach part way through, they join before frame 37, and the
  joined stage ends bit for bit the same as today's shared stage. That is the check that a mid-run join changes no
  physics.
- 23 m fleet: pairs join as their jibs swing near, and the fleet still runs 1.82 times today's speed.
- Today's default path is untouched: the stress hash for scene A (`stress -- a 1 600 300`) is still a1ed42e8c80d0281.

Where the islands differ from one shared world: a world-wide choice (more substeps while anything spins fast, when
contacts are searched again, the sleep cadence) is made per island, so an island no longer takes extra substeps
because another machine spins. Every machine in these runs matched today bit for bit, so none of these fired here. A
late join, if one happened, would be the one place a contact could start a frame late; the count says whether it did.

## Pickups as islands

`cargo run --release -p kn-stress --example islands -- pickups 60 1 4`: scene B's 100 pickups, each rig an island. For
this run each rig draws its harness and switching from a random source of its own, both ways, so a rig does the same
alone as shared (the scene as built shares one source among its rigs in order; its own hash, 204db099fce32a85 at 120
steps, is unchanged).

| pickups, 100 rigs, 60 frames, same run | a frame | worst frame |
|---|---|---|
| today, 1 thread | 821.9 ms | 1,626.6 ms |
| today, 4 threads | 272.4 ms | 509.8 ms |
| islands, 1 thread | 644.9 ms | 1,356.7 ms |
| islands, 4 threads | 170.6 ms | 327.2 ms |

Islands are 1.60 times faster on 4 threads and scale 3.78 times from 1 thread to 4; no rigs met and none joined.
Islands are bit for bit the same on 1 and 4 threads. Against today they match for the first 20 frames and then drift
(3 of 100 rigs still the same at frame 30, none at 45). The cause is the world-wide substep choice: in 4 of the first
130 steps something in today's shared world needed two substeps, and today's world then gives every rig two. An
island splits only its own step. Each island is today's engine stepping one rig in a world of its own, so this is no
new physics, but it is a difference from today's results: the fleet's machines never needed a split, which is why
they matched.

## P5 cargo merging on pickups: 2.9× at steady state, crates within 2 mm of full detail

`World::set_cargo(Some(Cargo::default()))` turns it on; off by default, and today's hash is unchanged (scene A
`a1ed42e8c80d0281`). A loose body that has moved with a machine within 3 cm/s, and turned with it within 0.15 rad/s and slowly
enough that its farthest point moves under 3 cm/s, for 0.25 s is welded to
what it rests on by a fixed joint at the middle of its contact patch, so it rides in the machine's composite link
(`kn-physics/src/world/cargo/`; Coevoet, Benchekroun and Kry 2017). Each step every weld's load, from the
composite's statics, is checked against what its contact could hold:

- a pull along the normal cuts it at once;
- shear past 1.5 μN cuts it at once, and past 0.8 μN averaged over 20 ms cuts it;
- tipping past N × patch half-width, and twist past what the patch's friction holds, cut it once their impulse would
  have set the load it carries moving at 1 cm/s at the patch's edge.

The first rule set (every limit at 0.8, cut at once) churned: the bed's bounce lifts a 4-high stack's edge for an
instant, so the bottom crates were merged and cut 7,845 and 7,657 times in 4 s and the scene ran slower. Tipping on
an instant was 3,384 of 3,571 cuts, though full detail barely moves those crates.

Pickups, 100 rigs, 9,600 crates, 4 threads, `examples/cargo_drift.rs`, same machine, same run:

| Second | Full detail, ms a step | Merged, ms a step | Crates merged |
|---|---|---|---|
| 2 | 106.1 | 125.5 | 1,174 |
| 4 | 137.6 | 138.6 | 2,990 |
| 6 | 175.6 | 127.4 | 4,613 |
| 8 | 179.8 | 113.8 | 8,886 |
| 10 | 186.6 | 63.6 | 9,594 |

At steady state that is 2.9×. Merging all crates takes 8 s of driving here, because each layer of a stack merges only
once the layer under it has. 0 cuts in 10 s, so no crate ever let go.

Error against full detail at 10 s, crate positions in the chassis frame: median 2.0 mm, 90 % 3.8 mm, 99 % 6.1 mm,
max 10.1 mm. One crate of 9,600 is more than 1 cm off. Full detail itself moves the crates 1.0 mm at the median from
1 s to 10 s.

First slip (`kn-physics` test `a_merged_box_on_a_bed_pushed_ever_harder_slides_when_full_detail_does`): a box on a bed
pushed ever harder, merged, starts to slide 1 step (4 ms) after full detail's. Both are within 7 % of μg; full
detail's own onset reads 7 % early.

Not yet: the fleet (the plan's second target for P5); wheel loads compared; joint and tree slots reused when merges
churn (not needed at 0 cuts).

## P5 cargo: a 3 cm/s stillness limit merges sooner, 1.28× over 10 s, no worse against full detail

The table above used a 1 cm/s limit. With 3 cm/s (`Cargo::default().slide`), same scene, same machine, one run each:

| Limit | Merged, ms a step over 10 s | At 10 s | All but 3 merged by | Against full detail at 10 s: median, 99 %, max | Cuts |
|---|---|---|---|---|---|
| 1 cm/s | 96.7 | 55.7 | 10 s | 2.00, 6.07, 10.1 mm | 0 |
| 3 cm/s | 75.3 | 42.0 | 7 s | 2.02, 4.59, 6.8 mm | 0 |
| 5 cm/s | 75.0 | 43.0 | 7 s | 2.02, 4.59, 6.8 mm | 0 |

Full detail ran 132.8–137.6 ms a step over the same 10 s, so 3 cm/s is 1.8× over the run and 3.9× at 10 s. Resting
crates on a bouncing bed take longer to stay under 1 cm/s; past 3 cm/s nothing merges sooner, so the limit stays
at the tighter 3. The slip test still passes.

Tried and dropped: merging a whole stack in one pass, a crate on a crate that is merging this pass taken with it. 95.8
against 96.7 ms a step at 1 cm/s, under the 5 % gate: the layers were waiting on the limit, not on each other.

## P5 cargo: a turning limit by the body's size, 1.83× on pickups, and rigs with no tow chain merge at all

The turning limit was 0.05 rad/s for every body. Crates on a rig with no tow chain (the same scene with its 40 links
taken out, a run only, not a scene of its own) rock at 0.05–0.15 rad/s against the bed (rigs with the chain: mostly
under 0.04), so only 194 of 9,600 ever merged and merging gained nothing (50.9 against 51.1 ms a step). A body now
counts as still while it turns with its support within 0.15 rad/s and its farthest point (its bounding box's
half-diagonal out) moves under the 3 cm/s slide limit: 0.115 rad/s for a 0.3 m crate, 0.01 rad/s for a 3 m one.

Same scenes, same machine, 10 s, 4 threads:

| Scene | Full detail, ms a step | 0.05 rad/s | By size | At 10 s, by size | Against full detail at 10 s, by size: median, 99 %, max | Cuts |
|---|---|---|---|---|---|---|
| Pickups | 134.7 | 75.3 | 41.2 | 27.4 (160.2 full) | 2.09, 5.02, 8.5 mm (0.05 rad/s: 2.02, 4.59, 6.8) | 0 |
| No tow chain | 51.1–51.7 | 50.9 | 28.5 | 14.7 (61.0 full) | 2.89, 13.89, 23.6 mm | 0 |

Pickups merges 1.83× faster than before, 3.3× against full detail over the run and 5.8× at 10 s. With no chain, full
detail's crates creep against the bed (median 2.40 mm, max 23.1 mm from 1 s to 10 s, 439 over 1 cm); merged crates
hold, so the error against full detail is that creep. A flat 0.15 rad/s for every body gave about the same (40.0 and
24.1 ms) but would let a big load rock unseen. The slip test still passes.

## Joint locks (plan idea 6, chains as rigid groups): tried, no gain, dropped

Once its crates merge, most of what pickups still costs is the tow chains (rigs with no chain settle at 14.7 ms a step,
with it 27.4). Locks were built and run: a plain ball joint whose two sides turned together within the same limits as
cargo for 0.25 s became a weld in place (same joint, same anchors, its parent frame turned by its rotation, so nothing
moved), and was freed once its weld's moment, which a ball cannot carry, had an impulse that would have set what hangs
from it moving at 3 cm/s at its centre of mass. Two things stopped it:

- A chain lying on the ground rests on 40 contacts. Welded into one composite it is a rigid body on far more supports
  than it needs, so how the push is shared among its links is whatever the solve gives (statically indeterminate), and
  the moments its welds read were that sharing: up to 1,500 N m on a 30 kg chain. Every lock was freed within 30 steps.
- Left only to joints whose bodies touch nothing, nothing locked once the chain was down, and the one time it did was
  wrong: the chain is built straight out behind the bed and falls as a bar for its first half second, its links not
  turning against each other. 2,800 locks were made and freed in the first second; then 27.4 ms a step, as without.

A falling or freely swinging chain cannot be told from a still one by relative motion alone, and a resting one cannot
be judged by its welds' loads. The code is kept aside in `/mnt/project-files/kinetic-research/joint-locks-tried.tgz`.

## Sized block kernels: the spike's step 1.35× faster, bit for bit

`kkt/dense.rs` now runs `right_inverse` and `sub_abt` through copies sized at compile time for the block sizes the
pattern uses (6, 3 and 1), so the compiler unrolls and vectorises them; other sizes take the general loop. The sums run
in the same order, so the result is bit for bit the same (scene A final hash `4f35522e28c8eb07` both ways).

Scene A, 1,200 steps, 4 passes, one thread, both binaries in one run on this machine, three runs each:

| | physics, ms a step | factor and solve, ms a step |
|---|---|---|
| general loops | 1.643, 1.611, 1.627 | 1.048, 1.030, 1.040 |
| sized kernels | 1.163, 1.208, 1.246 | 0.557, 0.580, 0.599 |

So the step is 1.35× faster and the factor 1.8×. The research spike reported 1.46×; this run measured less. The spike
is still about three times P3's gate, so P4 stays unstarted.

## Partial re-factorisation: a further 1.18×, bit for bit

A pass after the first (the active set changed) now redoes only the factor's columns on the elimination-tree paths
of the blocks that changed (Liu 1990; Davis and Hager 2001): 12.3 of 543 columns on average. Each redone column's
blocks are made again from the assembled matrix and every update into them, in a full factorisation's order and from
the same numbers, so the factor is a full one's bit for bit: scene A's hash stays `4f35522e28c8eb07`. It is on by
default (`Settings::partial`); `full` on the example's command line turns it off.

The research spike instead added each pass's change and the difference of the old and new updates to the saved
blocks. That matched a full factor to 1e-15 on one pass, but on scene A the second extra pass of a step lost a light
body's block to cancellation (its block is the small difference of updates near 1e11), raised five pivots and went
to NaN. The exact version has no such drift.

Scene A, 1,200 steps, 4 passes, one thread, one binary, three runs each way:

| | physics, ms a step | factor, ms a step |
|---|---|---|
| every pass in full | 1.133, 1.163, 1.142 | 0.585, 0.595, 0.587 |
| later passes partial | 0.968, 0.984, 0.973 | 0.412, 0.425, 0.415 |

An extra pass's factor now costs about 10 µs here against about 200 µs. What is left of an extra pass is assembling
the whole system again (about 0.15 ms) and the solve.

## Row groups kept between passes: a further 1.13×, bit for bit

The active-set check now marks the row groups it changed (a joint limit taken or let go, a span gone slack or taut),
and a later pass of the same step fills only those again. Every other row group keeps its blocks from the pass before
and writes only its right side and drive again; bodies and contacts are still built in full each pass, since a
sliding contact's push and a span's stiffening change every pass. Same system, same hash (`4f35522e28c8eb07`).

Scene A, 1,200 steps, 4 passes, one thread, both binaries in one run, three runs each:

| | physics, ms a step | assembly, ms a step |
|---|---|---|
| every row group each pass | 0.977, 0.967, 0.994 | 0.294, 0.290, 0.298 |
| changed row groups only | 0.876, 0.868, 0.863 | 0.193, 0.191, 0.192 |

Sized kernels, partial re-factorisation and this together take the spike's step from 1.63 to 0.87 ms here (1.88×),
all bit for bit. At the 1.9 to 2.3 times this machine is slower than the M4, that is about 0.4 ms there, still well
over P3's 150 µs gate.

## The factor works in place: a further 1.09×, bit for bit

The factorisation copied every block twice on the way: once to keep it before its column was scaled (what a partial
re-factorisation gathers from) and once into a scratch column. Now the updates go into one working matrix and each
column is scaled straight out of it into `L`, so after the factorisation the working matrix already holds every block
as it stood before scaling, with no copy. A partial re-factorisation also stops copying the whole matrix to remember
it: only the blocks that changed are written, in the scan that finds them. In the spike's run, copies were 17 % of its
instructions (callgrind, 600 steps); the factor's share of them is gone.

Scene A, 2,400 steps, 4 passes, one thread, old and new builds alternated twice in one run on this machine:

| | before | after |
|---|---|---|
| physics, ms a step | 0.907, 0.920 | 0.813, 0.846 |
| factor and solve, ms a step | 0.430, 0.458 | 0.359, 0.364 |
| final state hash | 9c011155f52862ee | 9c011155f52862ee |

The arithmetic is the same in the same order, so the result is bit for bit; `kkt_solve_matches` still checks a partial
re-factorisation against a full one exactly. (The hash differs from the 4f35522e… above because the scene's run length
differs: these are 2,400-step runs.)

## Sized solve kernels and lighter row groups: a further 1.11×, bit for bit

Three small changes, measured together. The solve's block products (`y −= a x`, `y −= aᵀ x`) now have their sizes
fixed at compile time for the pattern's blocks of 6, 3 and 1, as the factor's did (scene A's blocks are only those
sizes: 382 bodies of 6, 153 row groups of 3 and 8 of 1). A row group cleared all 6 × 6 × 6 of its Jacobian's numbers
before each refill; it now clears only the slots of the bodies it joins, which is all anything writes. And a row's
Jacobian is added to directly, not through an iterator chain. The diagonal Cholesky writes straight into its stored
block. The same sums run in the same order, so the result is bit for bit.

Scene A, 2,400 steps, 4 passes, one thread, old and new builds alternated three times in one run:

| | before | after |
|---|---|---|
| physics, ms a step | 0.822, 0.816, 0.818 | 0.734, 0.746, 0.730 |
| assembly, ms a step | 0.196, 0.192, 0.195 | 0.146, 0.150, 0.146 |
| factor and solve, ms a step | 0.359, 0.365, 0.357 | 0.331, 0.334, 0.327 |
| final state hash | 9c011155f52862ee | 9c011155f52862ee |

A left-looking full factorisation (each column gathered from the matrix, so the matrix is never copied whole) was
also tried: bit for bit, but factor and solve went from 0.355 to 0.39 ms, so it was dropped.

## Contacts: a reach test and a sorted lookup, a further 1.08×, bit for bit

Contact search computed every feature of every moving piece and tested it against every surface, and found each
contact's last state by scanning the whole last list. Now a piece whose lowest possible point (its centre less the
farthest any feature lies from it) is above every surface by more than the margin plus the most it can close in a step
(its body's speed plus spin times the farthest a feature reaches, times the step, with a slack of 1e-9 far above the
features' rounding) is skipped: it could have made no contact, so nothing else changes. The last list is made in
(body, piece, feature, surface) order, so it is now searched by halves. Bit for bit.

Scene A, 2,400 steps, 4 passes, one thread, alternated three times in one run:

| | before | after |
|---|---|---|
| physics, ms a step | 0.733, 0.740, 0.720 | 0.692, 0.666, 0.671 |
| rest of the step (contacts, rows, moving), ms | 0.257, 0.258, 0.251 | 0.207, 0.197, 0.200 |
| final state hash | 9c011155f52862ee | 9c011155f52862ee |

## A parallel factorisation within one island, bit for bit

The elimination tree of scene A's factor (543 columns, one root) has a critical path of about 3 % of the work, so it
can split many ways. `kkt/split.rs` cuts it into whole subtrees of at most an eighth of a thread's share of the work,
packs them into one share a thread of the pool (largest first into the lightest), and renumbers the slots so that each
share's lie together, then the top's. A column's blocks are updated only from its own subtree (Liu 1990), so the shares
run side by side, each right-looking within its own slots. An update a share makes into a slot above it is computed
there into a buffer (`dense::abt`, summing each entry exactly as `sub_abt` does) and subtracted later (`dense::sub`).
The top then scales its columns and applies every update into its slots, from the top's columns or the shares'
buffers, in a whole factorisation's order. Every block comes from the same numbers in the same order, so the result
is the one-thread factorisation's bit for bit; a test checks a split factor against an unsplit one exactly. The
diagonal Cholesky blocks now live in the factor's own diagonal slots, so a share owns them too. One thread, or a pool
of one, keeps the plain right-looking factorisation. `Settings::shares` picks the number (0 for one a pool thread).

Scene A's split on four threads: shares of 91–92 k multiply-adds each, top 38 k (9 %) plus the shares' products.

Scene A, 2,400 steps, 4 passes; the example now runs the spike once in a pool of one thread and once in the pool of
four (before, its "one thread" spike ran in the global pool, so its networks used four threads):

| | 1 thread | pool of 4 |
|---|---|---|
| full factorisation, µs | 264, 283, 266 | 199, 193, 197 |
| factor and solve, ms a step | 0.314, 0.318, 0.317 | 0.251, 0.254, 0.249 |
| physics, ms a step | 0.631, 0.630, 0.632 | 0.604, 0.581, 0.606 |
| final state hash | 9c011155f52862ee | 9c011155f52862ee |

So 1.37× on the full factorisation and 4–8 % on physics on this VM. The limit here is the VM: waking the pool's
threads takes 30–100 µs, and each share takes 50–80 µs when the four run together against about 45 µs alone. On a
machine whose threads wake in a few microseconds (the M4's performance cores) the share of the gain should be larger;
that is not measured.

Also in this change: assembly no longer clears the whole matrix before a full pass (every block it uses is zeroed or
written outright, and fill-in stays zero): about 2 %, bit for bit.

Found on the way: the networks take 0.41 ms a step in a pool of one and 0.44–0.47 ms in the pool of four, so their
parallel split costs more than it saves at scene A's size.

## No copy of the whole matrix: assembly notes what it may change, 1.05–1.09×, bit for bit

A saving factorisation copied the whole assembled matrix (1,552 blocks, 447 kB) so that the next pass could find
which blocks changed by comparing all of them. Only a pass's assembly writes the matrix, and a pass after the first
writes only the moving bodies' blocks and the row groups its check marked. So assembly now notes each block it is about
to write, with its value, before writing it (`Factor::touch`), and the partial re-factorisation compares only those.
The same blocks are found changed, so the same columns are redone (15.8 a pass on average, as before) and the result
is the same bit for bit.

Scene A, 2,400 steps, 4 passes, alternated three times in one run:

| | before | after |
|---|---|---|
| physics, 1 thread, ms a step | 0.629, 0.628, 0.619 | 0.567, 0.584, (third run cut short) |
| physics, pool of 4, ms a step | 0.586, 0.601, 0.607 | 0.570, 0.566 |
| factor and solve, 1 thread, ms a step | 0.320, 0.319, 0.315 | 0.264, 0.271 |
| final state hash | 9c011155f52862ee | 9c011155f52862ee |

## Tried and dropped: an elimination order weighted by group size

Minimum degree counts a group's neighbours, not their sizes (1, 3 or 6 unknowns). An order that eliminates next the
group whose fill, weighted by the sizes of the blocks it creates, is least cut scene A's factorisation from 404 k to
349 k multiply-adds (more, smaller blocks: 1,621 against 1,552), and weighting the degree by size alone to 351 k.
Measured, factor and solve went from 0.269–0.287 to 0.247 ms a step on one thread and from 0.227–0.231 to 0.218 in the
pool: about 3 % of physics, under the 5 % a kernel change has to win, and it changes the rounding (a new hash, the same
loop gaps), so it was dropped.

## The owner's build optimised whole: `profile.dist`, 1.05–1.09× on both engines, bit for bit

`release` builds each crate in 16 parts and links them with thin LTO, so a call from one crate into another (the
articulated-body passes into `kn-body`'s spatial algebra, the factor into `dense.rs` across modules) is often not
inlined. A `dist` profile builds the program as one unit (`lto = "fat"`, `codegen-units = 1`), and `just app` now uses
it; `release` stays the quick build for benches (a one-example rebuild: about a minute against about 25 s). Rust does
no fast-math and does not contract a multiply and an add into one, so the same operations run in the same order: the
hashes are the same. The bench now also prints the shipping world's final state hash (every body's pose and velocity,
as the spike's).

Scene A, 2,400 steps, 4 passes, alternated twice in one run:

| ms a step | `release` | `dist` |
|---|---|---|
| shipping physics, 1 thread | 2.593, 2.617 | 2.465, 2.461 |
| shipping physics, pool of 4 | 2.241, 2.316 | 2.094, 2.114 |
| implicit physics, 1 thread | 0.582, 0.605 | 0.561, 0.551 |
| shipping hash | 45adc61bdc40a670 | 45adc61bdc40a670 |
| implicit hash | 9c011155f52862ee | 9c011155f52862ee |

The shipping engine's profile on this machine also explains why four threads gain it only 1.2×: scene A's
articulated trees are two (164 and 80 links, both free, one Runge-Kutta step a substep), so the free motion, about a
third of its step, runs on two threads at most, and the larger tree sets its time.

## Pivot reciprocals: the factor multiplies where it divided, 1.07–1.09×, accuracy unchanged

Each step of a triangular solve divides by a pivot, and that division sits on the solve's chain of dependent
operations: a double division takes about 13 cycles against a multiplication's 4 on this Xeon. Each scaling of a
column runs two such solves for every row of every block in the column, and each right side two more a group. The
Cholesky factor now keeps each pivot's reciprocal in its diagonal block, in a slot nothing else reads (the unused last
row, or the superdiagonal of a full 6 × 6 block), and the solves multiply by it (`dense::inv_at`).

`x / r` and `x · (1/r)` can differ in the last bit, so this changes the rounding: a new hash, judged on accuracy.

Scene A, 2,400 steps, 4 passes, alternated three times in one run, one thread:

| | before | after |
|---|---|---|
| implicit physics, ms a step | 0.561, 0.562, 0.558 | 0.525, 0.520, 0.520 |
| final state hash (2,400 steps) | 9c011155f52862ee | 119f039726fb08a9 |

Over 14,400 steps (60 s), both runs beside the 8-substep reference in one process:

| at 60 s | reference | before | after |
|---|---|---|---|
| hook height | 2.2267 m | 2.2399 m | 2.2395 m |
| boom angle | 34.853° | 34.895° | 34.895° |
| widest loop gap | 8.38e-6 m | 3.17e-5 m | 3.16e-5 m |
| implicit physics, 1 thread | | 0.573 ms | 0.527 ms |
| factor and solve, 1 thread | | 0.264 ms | 0.222 ms |

The hook stays within 0.4 mm of where it was (and 0.4 mm nearer the reference); the boom and the loop gaps are as
before, and no step faulted. The shipping hash (6bef8f059bd84aee at 60 s, 45adc61bdc40a670 at 10 s) is unchanged: this
is the spike's code alone.

Tried beside it and kept aside, bit for bit and under 5 %: lighter articulated-body algebra in the shipping engine
(skew products in place of 3 × 3 cross matrices, 4 % fewer instructions, 1.4 % of time). The shipping engine's weld
load readout takes 0.08 ms of its 2.4 ms step, under 5 % even if it were free, so it was left as it is.

## A sized pivot solve and no block copies in the factor: a further 1.08×, bit for bit

Each solve ran every group's pivot solve through the general loop, sized at run time (1,135 a step); it now runs the
kernels sized at compile time for 6, 3 and 1 unknowns, as the column scaling already did. And the scaling wrote `L`'s
diagonal block into a local block and copied it in, and a partial re-factorisation gathered each block into a local
copy before storing it: both now work in place, and the whole factorisation calls the same `scale` as the split one.
Same operations in the same order, so the same hash. Each alone was under 5 % (about 4 % and 1–2 %).

Scene A, 2,400 steps, 4 passes, alternated five times in one run, one thread:

| | before | after |
|---|---|---|
| implicit physics, ms a step | 0.517, 0.527, 0.519, 0.519, 0.523 | 0.491, 0.478, 0.481, 0.478, 0.489 |
| final state hash (2,400 steps) | 119f039726fb08a9 | 119f039726fb08a9 |

## The networks' secant line: the spike's networks 1.09× faster, two cylinders no longer rattle (a switch)

The spike's network time went mostly to the two 79-unknown parts of the crane's hydraulics, and in two of its three
such parts Newton's method took 7 iterations every other step. The cause: two cylinders whose rods sit on a chamber's
cavitation. Extending, the chamber cavitates and the port's line is soft (0.41 MN·s/m); retracting, it is pressurised
and stiff (5.2 MN·s/m). Each step the multibody solver moved the rod along one side's line to the other side, the
network linearised it there and the next step moved it back: the rods reversed at 0.8 mm/s every step, the chamber
swinging between 260 kPa and a vacuum. Today's physics (the articulated engine) holds the same cylinders steady.

`kn_net::Settings::secant` (off by default) gives each moved port's line the steepest chord to its points at the last
three steps where that is steeper than its own slope, up to twice the steepest own slope among them: regula falsi's
step (Dahlquist and Björck, *Numerical Methods*, 1974, §6.2), which lands between the two sides and closes in on the
kink. Each line still passes through its own point, so only its slope changes, and more damping is stable at any size
in the multibody solver's implicit step. With the chord to the last step alone the rods still overshot every fourth
step (a step that stayed on the soft side gave as soft a chord), so three points are kept.

Scene A, 2,400 steps, 4 passes, one thread, three runs each alternated:

| | secant off | secant on |
|---|---|---|
| spike networks, ms a step | 0.410, 0.405, 0.407 | 0.370, 0.377, 0.373 |
| spike physics, ms a step | 0.481, 0.479, 0.480 | 0.459, 0.465, 0.463 |
| 79-unknown parts' element passes, 600 steps | 14,398 | 7,655 |
| final state hash | 119f039726fb08a9 | 342396883913d77f |

Against today's physics at 8 substeps (the fine reference), sampled every second over 10 s: the spike's hook within
23.8 mm and boom within 0.060° with the secant off, 24.2 mm and 0.060° with it on, so the hook moves under 0.5 mm and
the boom not at all. On today's physics itself (1 substep) the switch makes its networks no faster (0.771 against
0.780 ms) and brings its hook from 20.5 to 12.2 mm of the reference, a single run's figure. Off by default, the
shipping hashes are unchanged (45adc61bdc40a670 at 10 s).

Tried and dropped beside it: keeping a hydraulic drive's damping implicit at a joint's stop in the spike (a damper
beside the stop's SPOOK row, `c ε` added to its time). Its explicit form looked suspect, but the change neither stopped
the rattle nor improved the hook, and it slowed the networks (0.448 against 0.389 ms), so the explicit form stays.

## The spike's best networks: the one-solve step with the secant line, 1.87×, accuracy held over 60 s (switches)

The secant line (above) took away the rattle that made the linearly implicit step (P2, `Settings::linear`) fall back
to Newton's method, and the later kernel work sped its one solve more than Newton's loop. Together the two switches now
give the spike's networks 1.87 times, with no code change: scene A, one thread, the example run as
`implicit 2400 4 0 x secant` and `implicit 2400 4 0 linear secant`, two runs each alternated.

| | Newton, secant | linear, secant |
|---|---|---|
| spike networks, 1 thread, ms a step | 0.353, 0.358 | 0.196, 0.190 |
| spike networks, pool of 4, ms a step | 0.400, 0.396 | 0.289, 0.287 |
| spike physics, 1 thread, ms a step | 0.462, 0.467 | 0.472, 0.462 |
| final state hash (10 s) | 342396883913d77f | e78b0d178b66cac0 |

Over 60 s against today's physics at 8 substeps (`implicit 14400 4 8 linear secant`, and the same comparison with
Newton's networks run beside it): the hook within 37.5 mm at worst (37.2 mm with Newton's networks) and 8.5 mm at 60 s
(9.6 mm), the boom within 0.060° at worst (0.060°) and 0.041° at 60 s, against today's physics' own 75.6 mm and
0.067°. One network solve of 14,400 stayed unconverged (a part that fell back to Newton's method), against none with
Newton's networks; it raised no world fault. The step still keeps oil to about 1e-9 m³ a cycle on the hydraulic test
circuit, not Newton's 1e-11 (P2's section above), which is the reason both switches stay off by default.

A whole spike step at 60 s on one thread: 0.493 ms physics and 0.236 ms networks, against today's 2.724 ms and 0.533 ms
(its own networks on the same switches) or 0.780 ms (Newton's networks): 4.5 to 4.8 times the whole step.

Tried and dropped on the way, each measured on scene A:

- Extrapolating each part's first guess from its last two answers (a predictor): the 3-unknown parts took a quarter
  fewer iterations, but the 79-unknown parts took 7 % more (their valves and cavitation make the motion kinked), and
  the networks were slower overall.
- Reusing the solve's factorisation for the commit's Newton finish (chord steps): 30 % fewer factorisations but 13 %
  more element passes, and an element pass costs more than a factorisation, so slower (0.390 against 0.382 ms).
- Accepting the commit's finish as soon as its residual is within tolerance at any iteration, as the commit's check
  already does at the first: commit 12 % faster but networks only about 3 %, under the 5 % bar.
- Keeping the networks on the calling thread when the pool is idle: the spike's networks on four threads went from
  0.285 to 0.192 ms a step (the pool's wake-ups cost more than the parallel passes save, as noted under the parallel
  factorisation), but the physics' split factorisation then found the threads asleep and lost the same time (0.46 to
  0.53 ms), so the step on the pool did not improve. On this VM scene A's whole spike step is fastest on one thread
  (0.66 ms against 0.72–0.75 ms on four); on the M4, whose threads wake far faster, that is not measured.
