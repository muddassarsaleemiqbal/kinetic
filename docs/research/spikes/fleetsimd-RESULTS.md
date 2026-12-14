# Fleet SIMD at ec9402e

**Do not adopt.** Two-lane f64 SIMD plus RK work reduction measured 0.971× on B10 (54.376 → 55.977 ms/frame against a 10.875 ms target). The targeted passes together were 1.013× at one worker. All four B replays matched byte for byte. Standalone archive on Apple M4.

## Bound and method

Source audit of kn-constraint/src/substep.rs and kn-physics/src/world/pool.rs shows the general awake trees already share a parallel pass. Each tree goes through four RK stages plus an end evaluation for an unsplit step (kn-articulation/src/rk4.rs). Previous same-revision fleetreuse B10 profile gives 7.524 / 60.325 ms for sub.free including setup. At that share two lanes with free conversion and no loss of parallelism imply 1.067× for a perfect 2× phase. Even zero-cost free motion gives 1.142×. Neither gets near 5×. The already vectorized stock compiler output may have less headroom.

Release kn-stress fleet_study harness from fleetreuse. Cold 600-frame runs at scale and seed 1 with normal pool policy. Full B replay separately uses raw body pose and velocity bits, World::write_state and DC and AC network state in stage order plus split count each step. No changes to physics in stock timing or replay. Additional diagnostic timers in dynamics.rs only for profiles, summing worker elapsed intervals including preemption. ABA timers exclude zero-duration momentum calls. free.task includes preparation and omega. Task sizes differ, so total elapsed worker intervals and wall time are reported separately.

## Prototype

B10 stock 54.376 ms/frame, target 10.875 ms. F10 stock 60.008. The patch uses the workspace's existing wide 1.7.1 f64x2 on this Apple M4 (sysctl hw.optional.neon = 1). Each lane is a different tree. No reused numerical state or machine IDs. Group awake general trees by link count and tree index, pair adjacent entries, then check parent graph and joint discriminants. World roots can use different static IDs. An unmatched tail, different shape, lone body, 512+ links or either lane requiring adaptive RK uses existing scalar/branch integration. Some partner opportunities can be missed in mixed groups. Fallback pairs still share a task. No changes to global split, pool selection or later constraint order.

In kn-articulation/src/rk4/pair.rs, gather two links into register-sized pairs field by field, evaluate zero/one DOF projection including all three columns, preserve singular inverse checks lane by lane, use scalar reduce for balls, then pair the shift and parent addition for all joint types. Outward acceleration pairs the parent shift and joint solve, with scalar root inversions. Reverse and forward traversal orders match dynamics.rs. Preserve signed zeros and left-to-right matrix sums (kn-body/src/spatial.rs and glam 0.33.12 f64/dmat3.rs and dvec3.rs). No explicit fused arithmetic. A failed lane retires and the other can finish scalar. Formulas follow Featherstone (2008), chapters 2 and 7, and the existing RKMK integration in rk4.rs.

Combined work reduction shares leaf/child construction, folds start storage into RK initialization, reads the previous rate directly when accumulating a ball's rotation correction, and drops four theta and four parent-rotation arrays per tree per unsplit step. Free trees keep the final velocity pass's values, avoiding refresh. World-rooted trees retain refresh for signed zero. No persistent SoA cache. The paired pass timers include loads, transposition, spills, output stores and scalar exceptions. sub.free additionally includes force holding, drive setup, matching, scheduling, tails and omega. Separate instrumented builds use shared phase locks, so one-worker profiles are the cleaner kernel comparison.

All stock 600-frame runs completed. B1 148.507, B10 54.376, F10 60.008, A10 4.248 ms/frame. B1 / 10 = 14.851 ms, already above target even assuming ten identical cores, ideal balance and no overhead.

## Baseline profile and tighter bound

Both stock replay files match, through step 1200 d3449c7b836ba4f9. B1 profile gives 5.317 / 8.849 / 1.491 worker-ms per frame for velocities, inertias and accelerations. B10 gives 10.592 / 14.878 / 2.073 worker-ms. There were 526,972 calls per pass for 96,000 tree tasks, more than five per tree due to adaptive RK. B10 sub.free wall 7.499 of 59.422 ms (12.62%). This implies 1.067× at 2× phase speed and 1.144× at zero phase cost. Even halving every part after holding forces and gathering drives would give just 1.048×. For B1 only 10.340 worker-ms correspond to the two targeted passes and only a subset is actually packed. Timing includes independent jobs sharing the machine.

## Machine code

otool -tvV on target/new (see asm.py and simd.txt) shows fmul.2d, fadd.2d and fsub.2d in project, accumulate and accelerate. Static counts of these two-lane instructions are 438, 234, 93 respectively. No fused multiply-add spotted in these functions. The same bodies have 438, 203, 105 load/store/insert/zip/unzip/transpose instructions respectively, counting mnemonic prefixes. These counts include stack traffic and normal memory operations. They are neither dynamic costs nor a direct measure of conversion alone. The explicit f64x2 loads in pair.rs take one scalar from each tree.

## Release pairs

|Run|Base ms|New ms|Ratio|CPU ms/frame|Scheduled cores|Instructions G/run|Hash|
|---|---:|---:|---:|---:|---:|---:|---|
|b10|54.376|55.977|0.971×|355.02 → 359.87|6.13 → 6.05|1611.6 → 1606.5|40f3cfec834b4a0b|
|b1|148.507|150.670|0.986×|151.80 → 154.05|1.00 → 1.00|1413.6 → 1408.6|40f3cfec834b4a0b|
|f10|60.008|61.345|0.978×|387.75 → 391.23|6.08 → 6.01|1757.6 → 1754.8|3bf8cced18c52184|
|a10|4.248|4.261|0.997×|9.80 → 9.88|2.22 → 2.25|79.6 → 80.0|a1ed42e8c80d0281|

Stock order B10, F10, A10, B1. Candidate reverse. One timing pair per configuration on a shared machine. CPU time and instructions are whole process, including setup, final hash and pool spin. All eight runs zero faults, all endpoints match. B10 saved 0.32% retired instructions but consumed 1.37% more process CPU and missed its target by 45.102 ms. B1 also lost time. Small deltas could reflect load. There is no evidence of a useful frame gain. Release library tests on the same nine crates as fleetreuse passed 245, including two new tests on mixed joints, different state, failed lanes, mismatch and adaptive fallback. Four pre-existing ignores.

## Kernel results

B1 inertia 8.849 → 8.593, acceleration 1.491 → 1.616, combined 10.340 → 10.209 worker-ms/frame (1.013×). B10 combined 16.951 → 16.868 worker-ms (1.005×), sub.free wall 7.499 → 7.912 ms (0.948×). Velocity remains scalar. B10 free task sum 44.304 → 42.800 worker-ms over 96,000 → 48,000 tasks. Subtracting force and drive setup, the task region spans roughly 5.428 → 5.754 ms/frame, or 8.16 → 7.44 concurrent task equivalents. Nominal unoccupied capacity at ten is 9.97 → 14.74 worker-ms, including matching, joins, work imbalance and timing overhead. The profile suggests reduced concurrency offsets the small work saving. This is not a direct CPU utilization trace.

Both B widths paired 10,152,072 of 11,712,000 link steps in 39,060 pairs. All 1,559,928 scalar links came from 8,940 pairs declined for adaptive RK. Link steps understate scalar work because a split adds stages. One or both trees in each declined pair required shorter steps. A10 paired none and exercises tails. Full control phase figures in phases.md.

F10 paired 81.88%, combined inward and acceleration 17.709 → 17.767 worker-ms and sub.free wall 8.499 → 8.465 ms. A10 combined 0.578 → 0.574 worker-ms and sub.free wall 0.796 → 0.799 ms. Profiled 600-frame runs all have zero faults and matched the corresponding stock release endpoint.

### Scalar comparison

With the same paired jobs and fused RK loop but stock scalar ABA, B1 prof-scalar-1.log recorded 26.157 ms/frame sub.free and 10.359 ms combined inertia and acceleration. The full paired version measured 25.847 and 10.209 respectively, 1.012× and 1.015× relative to that comparison. The fused scalar version alone was 0.996× stock for free motion. Same 600 frames, zero faults and matching endpoint. The two-lane version enters the ABA timers 331,672 times against 526,972 for scalar. Less timer overhead may account for some of the difference. No isolated benefit from the RK changes is established.

## Next 5× experiment

Target **5× less work for rank-deficient constraint blocks** by solving the small null-space correction to a reduced active set. First measure by block size and rank. B1 has 576,000 blocks and 2,123,123 active-set solves. 48,000 reductions detect dependence spanning equality and inequality rows and fall back to the whole block. There are also 48,000 blocks in the 48+ bin. Equal counts alone do not establish that these are the same blocks. Attribute time and pivots to this intersection before implementing. See kn-constraint/src/block/reduce.rs, block.rs and dense.rs. Current reduction correctly protects the least-norm load split. Simply dropping the guard would give incorrect transmitted forces.

For a reduced null vector v, carry the full vector (−Wv, v) through the active set. Solve for the minimum-norm correction in that small space including equality coordinates, with bound checks and a full fallback on rank ambiguity. Compare against full pivoting, including signed zero, joint loads, active-set decisions and every step hash. Different elimination order is a serious bit-exactness risk. Treat any mismatch as a failed exact spike and keep the reference path. This is an algorithmic target, independent of SIMD or reuse. B1 block preparation, sweep and projection cost 15.069 + 12.363 + 7.594 = 35.026 ms. Even 5× on all three would save only 28.021 ms at one worker. No evidence supports a single 5× whole-frame lever. To approach the fleet target also requires cutting other phases, including the 25.742 worker-ms of Newton solve and commit at B1.

## Exactness and reproduction

All four B files compare byte for byte over steps 1–1200. SHA-256 f7c607fb7f46ec4d8bd52dc0c7c89ff0303c15bf39aa0b8e2619e52574a1dfee. Every world step had one substep. Internal adaptive RK splits are separate. This covers the seed-1 trace through the first controls, without proving all topologies or exceptional states. F and A have endpoint checks only. See verified.txt, tests.log, pairs.md, phases.md and simd.txt.

For experimental reproduction, use a fresh git archive of ec9402e. Run git apply --check adopt.patch then git apply adopt.patch for the candidate alone. Forward and reverse checks and byte comparison against the staged files passed. Do not layer it on another fleet experiment. To rerun the study, start with an unpatched archive and overlay adopt.patch, executable guard, reproduce.sh, baseline.sh, replay.sh, watch.py, phases.sh, instrument.py, candidate.sh, compare.py, phases.py, scalar.sh, asm.py, verify.py and crates/kn-stress/examples/fleet_study.rs. Run bash reproduce.sh. The scripts temporarily instrument the two profile builds and remove vectorization for the scalar comparison, restoring sources on exit. The scalar diagnostic leaves unused helpers, so dead-code warnings are expected.

Sequential heavy commands, nice 10, load below six at each launch with 60 s retries, offline Cargo with two jobs and local target, silent runs under scratch HOME. Replay RSS watchdog at 1,500,000 KiB. No app or Bevy build. Peak replay footprint under 240 MB. No changes outside the spike to source trees.

Maximum recorded benchmark footprint 316,179,152 bytes. Local target 469 MiB after builds.
