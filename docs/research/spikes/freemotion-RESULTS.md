# A-monster free-motion spike

**A-monster's free motion went from 3.76 to 1.99 ms per frame (1.89×), bit for bit.** A-monster's frame went from 20.09 to 17.01 ms on three reversed timing pairs. Scene A is unchanged, because its trees are below the 512-link threshold.

The lever is the monster spike's projection technique applied to the free motion. The crane's single free tree (1,084 links, 393 root children) runs each Runge-Kutta stage batch by batch. Each batch replays the original recurrences in their original order on its own links in place. Only the root is serial. It sums the batches' contributions in the serial pass's order and solves its acceleration.

## Times

### Frame times without counters

Production pool policy, so this world steps on 5 threads. Each mode ran 120 frames, three times, in the order base, new, new, base, base, new ([`base`](base.jsonl), [`new`](new.jsonl), [`new2`](new2.jsonl), [`base2`](base2.jsonl), [`base3`](base3.jsonl), [`new3`](new3.jsonl)). The table gives means in ms per frame.

| Scene | Mode | Frame | Physics | Network | Worst |
|---|---|---:|---:|---:|---:|
| A | Base | 5.186 | 3.989 | 1.153 | 6.58 |
| A | Branch | 5.233 | 4.015 | 1.172 | 12.66 |
| A-monster | Base | 20.089 | 17.538 | 2.390 | 35.76 |
| A-monster | Branch | 17.007 | 14.587 | 2.277 | 37.42 |

The three A-monster pairs saved 2.49, 3.63 and 3.13 ms. That is more than the profiled phase saving (1.77 ms), so part of it is load noise. Other agents' jobs kept the Mac at a one-minute load of 3–5, and the base runs here are slower than the monster spike's 18.5 ms. **Count on about 1.8 ms**: 18.5 → about 16.7 ms on the monster spike's quieter numbers. The worst-frame spikes (35–37 ms) fell in single runs of both modes and are machine noise. A's difference of +0.05 ms is noise: A never takes the new path.

### Profile

60 frames per mode, in ms per frame, with counters on. Sources: [base](base.profile), [branch](new.profile), and the 1-thread profiles [base](base-1thread.profile) and [branch](new-1thread.profile).

| Phase | A base | A branch | Monster base | Monster branch | Monster base, 1 thread | Monster branch, 1 thread |
|---|---:|---:|---:|---:|---:|---:|
| **Free motion (`sub.free`)** | 0.678 | 0.660 | **3.758** | **1.989** | 4.018 | 3.897 |
| … of which the crane's step (branch work + root + finish + plan) | — | — | ≈3.22 | 1.592 | ≈3.23 | 3.242 |
| … held forces (`free.hold`, serial) | 0.038 | 0.038 | 0.159 | 0.179 | 0.136 | 0.141 |
| All substeps | 2.948 | 2.922 | 14.511 | 12.960 | 16.995 | 17.145 |
| Whole frame with counters | 5.443 | 5.433 | 19.845 | 19.049 | 22.203 | 22.459 |

The whole-frame profile row is noisier than the timing pairs. The branch profile also counts each of the 34 batch tasks per stage through a mutex (`branch.busy`, 40,800 calls a run). Use the timing pairs for the frame.

What limits it further:

- **The replay costs no more than the serial passes.** On one thread the crane's step costs 3.24 ms per frame against about 3.23 for the original four stages plus the end evaluation. Batching adds no work. The base figure is the `aba.*` and `rk.*` phases minus the second, 100-link tree's share, read from the branch profile.
- **Threads: 5 give 2.0×.** The free motion uses the production half pool. The summed busy time of the batch tasks grows with the thread count: 0.75 ms per step on 2 threads (the same as serial), then 0.92, 1.0 and 1.2 ms on 3, 4 and 5. Scaling past two threads is lost to the Mac's 4 performance and 6 efficiency cores, and to other jobs on the performance cores. It is not lost to imbalance: the slowest batch was a fifth of a stage's wall time.
- **Barriers are inherent.** Each stage needs the root's acceleration, which needs every branch, so the step has 5 joins (4 stages and the end evaluation). Each join does no extra work. Pass 3 of the previous stage, its Runge-Kutta transition, forward kinematics, pass 1 and pass 2 all run in one task per batch.

### The other levers, checked

- **Specialised per-joint kernels and SoA.** Most of a hinge's work is zero columns of the motion subspace (`u[1]`, `u[2]`, the 3×3 `D`). Skipping them changes the signs of zeros wherever every term is zero. An exact version must reproduce those signs, and the gain would be about 10% of a phase that is now 1.6 ms. Not done. The one provably exact cut is done: `reduce` shifted every link's inertia to its joint anchor, but only a ball joint reads it. That was a third of the spatial shifts in a step, and 7% of scene A's inertia pass on one thread (0.431 → 0.402 ms). The `serial` feature keeps the old work, so the baseline matches the monster spike.
- **Skipping Runge-Kutta stages.** Not exact. Stages two and three share an offset but not a state. The end evaluation is at the free motion's end, while the next step starts where the constraint solver has moved the tree.
- **Cache-ordered numbering.** No gain to be had: busy time on 2 threads equals serial time, so moving batches between cores costs nothing measurable.
- **Faster held-force gathering** (0.16–0.18 ms, serial). It is small and outside the articulated passes. Left for later.

## Exactness

The [audit](crates/kn-stress/src/main.rs) hashes the raw f64 bits of three things at **every step**: every body's pose, every body's linear and angular velocity, and every indexed load (point, force and moment), joint force and moment, and rope tension. The [scene hash](crates/kn-stress/src/hash.rs) covers the whole world and network state every 240 steps. Each run covers 1,200 steps per scene, A then A-monster, including one second of valve commands. No tolerance.

| Run | Base | Branch |
|---|---|---|
| 1 thread | [base-1](base-1.audit) | [new-1](new-1.audit) |
| 10 threads (global pool) | [base-10](base-10.audit) | [new-10](new-10.audit) |
| Production policy (5 of 10) | [base-pool](base-pool.audit) | [new-pool](new-pool.audit) |

All six logs are byte-identical, with SHA-256 `c76ea22b…2b543` ([verified.txt](verified.txt)). Their per-step load hashes and all ten state hashes also match the monster spike's own [baseline log](../monster/base-300.audit). That log hashed pose and velocity together, so only loads and states compare directly. The final states are `68e635c74785ccf0` for A and `2fab76dc72353bd8` for A-monster. The A-monster step-1,200 hashes are pose `6cde67e3d1e37d61`, velocity `e95389e1cf740e0b` and loads `397c537903d6a4d9`.

[Unit tests](crates/kn-articulation/src/dynamics/branches/tests.rs) compare the whole tree's `Debug` text after each step. That covers every field, scratch included, and tells −0.0 from 0.0. The test tree is a 577-link free tree of hinges, sliders, balls and welds, some sprung and some driven, with held forces. Half its branches are numbered breadth first, so their descendants come after later root children's, as in the crane.

- 24 steps, branch against serial, each step checked to have taken the branch path.
- 6 steps on a 1-thread pool against the global pool.
- A step whose rates end infinite, and a step with a singular root inertia. Both must fail as the serial path fails, leaving the same state.

Two mutations confirm the tests bite. Dropping the rollback fails the infinite-rate test. Summing the root's contributions in the other order fails the 24-step test.

The [release suite](tests.txt) passed: **274 unit tests and one doctest** across the 20 copied crates. That is the monster spike's 270 plus the 4 above. No failures; the 8 tests ignored before are still ignored. No copied test or threshold was changed.

## What changed from the earlier attempt in this folder

A previous agent had started this folder: branch replay, audits matching, then stopped during the test run with no write-up. I reviewed and kept its design, and changed four things:

1. **Failed steps.** The earlier version returned `false` from inside the branch step. On a singular root inertia it skipped the serial path's pass 3 with a zero root acceleration. On infinite rates it ran the end evaluation the serial path never reaches. Both left different `qdd` and scratch, and the next `step_length` reads `qdd`. Now a failed step restores every link's joint position, rate and pose, plus the root's, and returns `false`. `integrate_free` then runs the serial step with the same `dt`, which fails it exactly as before.
2. **No panics or indexing.** The `unreachable!()` is gone, because each node carries its joint description. Indexing became checked access, and `as` casts became `try_from`, here and in the profile-only tree-shape counters.
3. **Audit coverage.** `AUDIT=pool` adds the production pool policy to the 1- and 10-thread audits.
4. **The dead anchor shift** in `reduce`.

## Adoption recipe

1. **Port the [branch step](crates/kn-articulation/src/dynamics/branches.rs).** Also port the split of the serial passes into the shared `velocity` and `reduce` functions in [dynamics.rs](crates/kn-articulation/src/dynamics.rs), and `subspace` in [kinematics.rs](crates/kn-articulation/src/kinematics.rs). The serial and branch paths must call the very same per-link code: that is what makes them bit-identical.
2. **Gate it in `integrate_free`** ([rk4.rs](crates/kn-articulation/src/rk4.rs)). Use it only when the step is a single Runge-Kutta step (`dt == h`) of a free tree with at least 512 links (`BRANCH_LINKS`) and at least 4 batches. Batches are runs of adjacent root children of at least 28 links. Every link must be jointed and parents must come before children. Otherwise it declines before touching anything. A split step (a whipping chain) stays serial. These cutoffs are provisional: scene A's trees (a few hundred links) were not tried.
3. **Keep the order.** Within a batch, keep links in tree order and pass 2 in reverse. The root adds the batches' contributions last batch first, each batch's in its own decreasing order: the serial pass 2's order. Ball joints read their parent joint frame's rotation from the parent's pose at that stage, as `parent_rotations` does.
4. **Fuse the passes.** Per stage and per batch, run pass 3 of the previous stage, then its weighted sums and move to the next stage, forward kinematics, pass 1 and pass 2. The end evaluation's pass 3 also stores `qd_free`, `rot_free` and `w_free`. Pass 1's `v` already equals `refresh_velocities`'s.
5. **Roll back on failure**, as above. Keep the unit tests, the `serial` feature for A/B runs, and the per-step audits in the core's own test bench.
6. **Pick up the dead shift** in `reduce` independently. It is exact and helps every tree.
7. **No new dependencies:** rayon was already used by `kn-constraint`. No unsafe code.

Recheck with several large machines at once: the trees then already run in parallel with each other, and nested batches may help less. Also recheck long runs with split steps.

Sources: Featherstone, *Rigid Body Dynamics Algorithms* (2008), table 7.1 (the articulated-body algorithm) and §9.6 (armature); Munthe-Kaas, *Applied Numerical Mathematics* 29 (1999), for the Runge-Kutta-Munthe-Kaas stages, as cited in the copied `rk4.rs`.

## Method and provenance

This folder is a copy of `spikes/monster/` (round-20 snapshot `d4597ca8`, projection replay and store fix on), with its license files. The original folder was not modified, only read. The machine has 10 cores (4 performance, 6 efficiency) and the build is release, thin LTO. The scenes are built by the production scene factory at scale 1, seed 1, with four 240 Hz steps per 60 Hz frame. Every build and run went through the [guard](quiet.sh): one Cargo job, nice 10, a one-minute load under 5, and no other spike process. No logged process exceeded 100 MB peak footprint. Every run was silent.

## Reproduction

From this directory, `./run.sh` does the following:

- builds both modes, with and without counters;
- profiles them on 10 and 1 threads;
- runs the [timing pairs](measure.sh), the [audits](verify.sh) and the [copied tests](test.sh).
