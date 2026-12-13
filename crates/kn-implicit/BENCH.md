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
