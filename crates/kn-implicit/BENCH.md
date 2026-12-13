# kn-implicit spike (physics plan P3): scene A results

Run with `cargo run --release -p kn-stress --example implicit -- [steps] [passes]`. Both paths run in the same process on
the same machine: today's physics (`kn-physics`, unchanged and still the default) and this spike, each stepping scene A's
crane at scale 1 with its real hydraulic network, controls and seed 1, at 1/240 s. Physics time is the step alone; the
networks and ports are timed apart. Ratios only: these are not M4 numbers, which need a run on the Mac.

Machine: cloud VM, Intel Xeon @ 2.10 GHz, 4 cores (1 thread each), 15 GB, Linux 6.18, rustc 1.97.1.

| run (2,400 steps, 10 s) | physics a step | worst step | widest loop gap |
|---|---|---|---|
| today's physics, 1 thread | 2.409 ms | 9.57 ms | 4.41e-4 m |
| today's physics, 4 threads | 2.069 ms | 5.70 ms | 4.41e-4 m |
| spike, 1 thread, 4 passes | 1.446 ms | 9.70 ms | 2.86e-5 m |
| spike, 1 thread, 2 passes | 1.161 ms | 3.00 ms | 3.46e-5 m |
| spike, 1 thread, 1 pass | 0.814 ms | 2.58 ms | 2.90e-5 m |

Over 14,400 steps (60 s): today's 2.582 ms (1 thread), 2.244 ms (4 threads), spike 1.415 ms (4 passes); widest loop gap
6.09e-4 m against 3.24e-5 m. No faults and no failed or unconverged network solves on either. The spike's factor holds
2,759 unknowns in 1,552 blocks and is factorised about twice a step with 4 passes.

Where they differ: the boom holds 34.89° on the spike while today's sags from 34.97° to 34.79° over 60 s; the hook,
lowering, ends 0.33 m higher on the spike (2.49 m against 2.15 m) because its hoist ropes pay out and share out
differently over the drum and sheaves (main rope 0.59 m shorter in all). The spike has no rope slip over rims, no drum
layering, no joint dry friction, no member stress or breaking, no sleeping, contacts only against fixed boxes, and one
thread. It is deterministic run to run (same final-state hash); it is not bit-for-bit with today's physics, whose own
hash (a1ed42e8c80d0281) is unchanged by this branch.
