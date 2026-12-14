# A-monster projection spike

**A-monster took 21.82 → 18.51 ms per frame (1.18×). The 5× frame target was missed.** The largest cost that grew disproportionately was position projection. Replaying the carrier's motion in separate branches cut the projection phase from 6.07 to 2.78 ms. The crane still exceeds its 5 ms average budget. Physics alone costs about 16 ms after the change.

## Frame times without profiling

Means over two 120-frame runs per variant, in ms per frame, with run order reversed for the second pair. The worst column takes the maximum after frame one across the two runs. The [first baseline](base.jsonl), [first replay](new.jsonl), [second replay](new2.jsonl) and [second baseline](base2.jsonl) all use the unchanged round-20 network. No failed solves, faults, folds, refused inputs or unsettled contacts were reported.

| Scene | Mode | Frame | Physics | Network | Coupling | Controls | Worst |
|---|---|---:|---:|---:|---:|---:|---:|
| A | Original | 4.985 | 3.835 | 1.107 | 0.031 | 0.011 | 6.12 |
| A | Replay build, original path | 5.048 | 3.878 | 1.126 | 0.032 | 0.011 | 6.45 |
| A-monster | Original | 21.818 | 19.443 | 2.234 | 0.117 | 0.024 | 27.85 |
| A-monster | Replay | 18.506 | 16.147 | 2.219 | 0.116 | 0.024 | 20.15 |

The two A-monster pairs saved 3.12 and 3.50 ms. A changed by +0.063 ms on average with opposite signs across pairs. Its blocks stay below the replay threshold. Before replay, A-monster took 4.38× as long as A, with 5.07× the physics cost and 2.02× the network cost. Moving parts grew 4.43×. The observed savings cover 19% of the reduction needed to reach 5× (4.36 ms). Neither crane meets its budget.

## Method and provenance

Copied the 20 crates needed by `kn-stress` from the committed round-20 snapshot `d4597ca874e17f7768485546481f0a7ef7bdd03d`. This excludes concurrent round-21 edits. Sources for the test contract are the core's `docs/PLAN.md` §§17.2–17.5 and `docs/decisions.md` §§32–36, especially §34 on independent block preparation and §36 on the 120-frame run. The copy retains both license files. No new dependencies or external game code. Safe Rust throughout the change.

The [driver](crates/kn-stress/src/main.rs) calls the production [bench](crates/kn-stress/src/bench.rs) and [scene factory](crates/kn-stress/src/scene.rs) with scale 1 and seed 1. A uses six axle lines and A-monster uses 48. The [moving-part count](crates/kn-physics/src/world/readout.rs) gives 245 and **1,085** respectively, with 290 and 1,424 non-weld joints. The historical 938 in the scene comment predates these counts. Body records number 799 and 2,017, including welded pieces. Both have a single coupled network, growing from 342 nodes and 607 elements to 972 and 1,615.

Release, thin LTO, 16 codegen units, 10 Rayon threads with the [normal physics pool policy](crates/kn-physics/src/world/pool.rs). Each process builds A followed by A-monster from scratch. Each sample measures 120 frames, no warm-up, four 240 Hz coupled steps per 60 Hz frame. Construction and hashing are outside the frame. The mean includes frame one, the worst excludes it. No sample hit the 60 s cap.

## Profile

Separate 60-frame [baseline](baseline.profile) and [replay](new.profile) runs, in ms per frame. Counters add overhead. Some phases contain parallel work, so the table uses outer wall timers. Joint-block timings in the paragraph below the table are nested.

| Phase | A before | A after | Monster before | Monster after | Baseline growth |
|---|---:|---:|---:|---:|---:|
| Detection, broad + narrow | 0.361 | 0.363 | 0.415 | 0.430 | 1.15× |
| Loop setup | 0.119 | 0.118 | 0.559 | 0.556 | 4.69× |
| Free motion | 0.644 | 0.653 | 3.585 | 3.558 | 5.56× |
| Ω | 0.188 | 0.183 | 0.857 | 0.854 | 4.55× |
| Row and block preparation | 0.474 | 0.465 | 1.901 | 1.850 | 4.01× |
| Biased + relaxing sweeps | 0.787 | 0.786 | 3.008 | 3.017 | 3.82× |
| **Position projection** | **0.336** | **0.335** | **6.070** | **2.777** | **18.09×** |
| Momentum correction | 0.246 | 0.231 | 1.240 | 1.213 | 5.05× |
| Load readout, including welds | 0.294 | 0.292 | 0.690 | 0.681 | 2.35× |
| All physics | 4.012 | 3.952 | 19.810 | 16.382 | 4.94× |
| Networks | 1.339 | 1.368 | 2.699 | 2.695 | 2.02× |
| Whole frame with counters | 5.391 | 5.360 | 22.636 | 19.209 | 4.20× |

The block count grows 12 → 54, joint rows 238 → 1,414, and contact rows about 156 → 660 per step. Both scenes stay at one substep per step. Within the baseline, block preparation grows 0.385 → 1.465 ms and block sweeps 0.573 → 2.142 ms. Block projection alone grows 0.312 → 5.968 ms and falls to 2.671 ms with replay. [Matrix assembly and factorization](crates/kn-constraint/src/block/path.rs) already run across blocks. Summed worker time for those tasks would overstate their contribution.

Even a zero-cost projection leaves 22.636 − 6.070 = **16.566 ms** on this profile, a ceiling of 1.37× with other work unchanged. Free motion and networks alone sum to 6.28 ms. A 5× frame gain would require changes across several phases. This experiment stops at the profiled lever.

## Adoption recipe

1. Port the [projection hook](crates/kn-constraint/src/project.rs) and [branch replay](crates/kn-constraint/src/project/replay.rs). The spike's `original` feature disables replay for comparison. The projection change leaves the machine, timestep, force model, iteration count, network and tolerances intact.
2. Per island, select the largest free tree with at least 256 links and check that at least 24 blocks touch it. Keep the regular path otherwise, including A. Partition by the first child below the free root using parent-before-child order. The cutoffs and 12-block window are provisional.
3. Keep block solves and the shared root in the original Gauss–Seidel order. The previous implementation propagated each block through the entire tree and updated every joint. Here the existing [sparse response](crates/kn-articulation/src/sparse.rs) walks just the source paths inward. Store the root displacement, its pre-move rotation and the local joint impulses. Move the root immediately. A branch can receive a local impulse only after it has consumed all previous events.
4. Advance the branches needed by an upcoming window in parallel to the window boundary. Before reading each block, apply any newer events to its branches and write their joint coordinates. Drain all remaining events in parallel before contact projection, write back in branch order and restore the final response scratch for the state hash. Branches share only immutable event data while advancing. Each replays the original [outward recurrence](crates/kn-articulation/src/response.rs) and [position update](crates/kn-articulation/src/rk4.rs) in order, including the old parent frame for ball joints. Summing root impulses would change the order of quaternion products and floating-point additions.
5. Keep the differential checks when integrating. This still performs work proportional to links times displacement events, with extra branch storage and a final full response. It improves locality and concurrency. Recheck mixed islands and long operation after valve actuation before promoting the spike to general use.

The numerical references are the core's projection method, ICRA 2003, *Post-stabilization for rigid body simulation with contact and constraints*, and *Rigid Body Dynamics Algorithms* (2008), §§7.3 and 10.2, as cited in the copied projection and sparse-response modules.

## Exactness and tests

The [audit](crates/kn-stress/src/main.rs) collects a separate pair of raw-f64-bit hashes at **every step**. One covers every body pose, linear velocity and angular velocity. The other covers every indexed body load (application point, force and moment), joint force and moment, and rope-span tension. The existing [scene hash](crates/kn-stress/src/hash.rs) also covers world and network state at steps 240 and 480. No numerical tolerance was used.

| Scene | State at 240 | State at 480 | Motion at 480 | Loads at 480 |
|---|---|---|---|---|
| A | `95a4ce9ccb50d0cf` | `b8dfa03f6b683125` | `f44b0b47d1c93f41` | `046cb8a5850aa923` |
| A-monster | `c218c5668a9164d0` | `7efa66a6b00ab81f` | `8d8634abf267f114` | `858c29a36f5ba898` |

[Eight runs](verified.txt) compared byte-for-byte equal to the [baseline hash log](base.audit), two fresh processes each for baseline and replay with both 1 and 10 Rayon threads. The [replay log](new.audit) has the same 964 records. This is empirical evidence over two simulated seconds per crane. The starter ramps during that time and the [valves](crates/kn-stress/src/scenes/machine/run.rs) begin moving at four seconds.

A further ten-thread comparison ran five seconds, including one second of valve commands. The [original](base-300.audit) and [replay](new-300.audit) logs matched on all 1,200 steps per scene and every 240-step state check. The final states were `68e635c74785ccf0` for A and `2fab76dc72353bd8` for A-monster.

### Separate release-test finding

The [initial release suite](tests-round20-stores.txt) failed only the [two-fitting tank test](crates/kn-net-fluid/src/tests/hydraulic.rs#L298). It measured 0.004995859946461345 m³ after 240 steps against 0.005 m³ expected. The fluid crate has no dependency on the modified physics solver. [Commit stamp comparison](crates/kn-net-core/src/network/latency.rs#L237) happens before the shared store publishes a new head. A component could reuse its old solve even though the fitting's flow now depends on a different head.

The separate [store fix](crates/kn-net-core/src/network.rs#L417) invalidates each attached component when the published contents change bits. It leaves the copied test and tolerance untouched. The feature `kn-net-core/round20-stores` restores the old behavior. Keep this fix separate when porting. With the fix enabled, [one more timing run](fixed.jsonl) measured A at 5.15 ms and A-monster at 18.63 ms. Both [one-thread](fixed-1.audit) and [ten-thread](fixed-10.audit) audit logs matched the original exactly.

The [final release suite](tests.txt) passed all **270 enabled unit tests and one doctest** across the copied crates. Eight pre-existing ignored tests remained ignored. No test or threshold was changed.

## Reproduction

From this directory, `./run.sh` builds the original and replay modes with the round-20 network, runs both profiles and both timing pairs, checks the 1/10-thread and extended audits, then builds the store correction, checks it against the original audit and runs the copied tests. The measured baseline was built directly from the snapshot before editing projection. The script selects the original projection path by feature for reruns. The [guard](quiet.sh) waits for a one-minute load below 5, runs serially at nice 10 with one Cargo job, and keeps builds in the local target directory. The [test runner](test.sh) uses one test thread and checks load again before each crate's test binary. [Recorded starts](starts.txt) begin at the test stage, after the first benchmark pair. The repo under active development was read only.
