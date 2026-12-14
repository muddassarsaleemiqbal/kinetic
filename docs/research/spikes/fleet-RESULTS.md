# Fleet study at 260f7d3

**5× missed.** At ten workers B went from 59.036 to 55.842 ms/frame by median of three run means (1.057×, 5.4% less time). The gain is smaller than the baseline range. The candidate still takes 9.3 times the 6 ms budget. Keep the patch experimental.

Standalone archive, scale 1, seed 1. kn-stress bench::measure, zero warmup, 600 frames including the first, four steps/frame. RAYON_NUM_THREADS sets the global width. A may use the smaller pool (kn-physics/src/world/pool.rs). Load checked below 6 before launch, one command at a time.

## Baseline audit

kn-stress/src/scenes/fleet.rs builds 20 machines at distinct offsets and seeds on one stage. kn-constraint/src/part/split.rs already partitions awake trees and runs disjoint parts in parallel. substep.rs rebuilds these borrows for prepare, bias, projection and relaxation separately, with joins between them. lone/substep.rs exchanges velocities and poses with shared packed bodies. The split stays global. Independent worlds could change contacts, identifiers and split decisions. See also ../achain, ../aframe and ../asweep for A.

One worker with timers took 150.327 ms/frame. Each of 2,400 steps ran one substep, averaging 40 general trees and 20 shared packed bodies, 20 islands plus the still bucket. Packed warm/push/settle together took 0.005 ms/frame. The one-worker run alone implies 15.03 ms at perfect ten-way scaling of this instrumented workload. The uninstrumented baseline below is the appropriate comparison.

## Profile

Instrumented 600-frame means in ms/frame. Nested phases overlap their parents. Task rows sum elapsed worker intervals, including preemption. Raw counts and split decisions in prof-b1.log and prof-b10.log.

|Phase|1|10|
|---|---:|---:|
|task: network solve|16.024|26.393|
|broad.query|0.056|0.053|
|broad.update|2.114|1.373|
|broad.bounds|4.665|2.190|
|broad|17.047|4.822|
|narrow|1.272|0.704|
|wake.touched|0.084|0.093|
|wake.islands|0.218|0.315|
|wake.quiet|0.018|0.041|
|wake|0.322|0.451|
|plan.lone|0.950|1.266|
|plan|0.958|1.274|
|loops.clear|0.339|0.356|
|loops.drives|0.162|0.180|
|loops.forces|2.544|2.845|
|loops|4.095|4.502|
|free.hold|1.656|1.808|
|free.drives|0.170|0.181|
|task: free|24.046|41.680|
|sub.free|25.934|7.232|
|lone_free(h)|0.026|0.042|
|sub.islands|2.142|2.173|
|task: rows|2.317|6.061|
|sub.rows|2.419|1.123|
|prep.rows|0.552|1.262|
|blk.factor|6.004|11.180|
|blk.matrix|13.514|26.544|
|prep.blocks|14.985|32.503|
|task: island|41.348|110.940|
|sub.prepare|15.852|3.956|
|blk.terms|1.749|3.904|
|blk.dense|7.083|20.719|
|sweep.blocks|12.569|39.649|
|sub.biased|10.257|4.146|
|sub.positions|0.950|0.420|
|proj.blocks|7.556|14.341|
|sub.project|8.097|2.332|
|sub.relax|7.382|3.636|
|sub.momenta|6.637|1.742|
|substeps|80.730|27.927|
|finish.store|0.006|0.017|
|finish.lone|1.154|0.504|
|finish.anchors|0.081|0.165|
|finish.loads|8.875|3.906|
|finish|12.584|6.332|
|sleep.local|0.621|1.007|
|sleep|1.826|1.982|
|task: network commit|13.441|31.304|
|broad.schedule|0.191|0.251|

Worker occupancy within the four run_parts calls. Busy is time inside island closures. Remaining worker capacity includes gathering borrows, allocation, joins, waiting and scheduling. No nested prep times added.

* 1 worker, 41.588 wall ms, 41.348 busy and 0.240 outside tasks in worker-ms/frame (99.4% occupied).
* 10 workers, 14.070 wall ms, 110.940 busy and 29.758 outside tasks in worker-ms/frame (78.8% occupied).

The ten-worker timed profile took 58.289 ms/frame (49.798 physics, 7.204 networks, 1.030 coupling, 0.257 controls). The profile feature uses shared mutexes in kn-math/src/profile.rs. Contention inflates timings, especially inside the island tasks. Even deleting all 27.927 ms of substeps leaves 30.362 ms on that trace. Solve scheduling alone cannot deliver 5×. Loop design, island finding and holding forces barely scale. The fleet already runs free motion in parallel and networks concurrently with each other in separate phases.

## Prototype

One run_parts dispatch per eligible substep after row construction, through block preparation, warm start, biased sweep, integration, projection, relaxation and momenta. The original passes remain for a single island, a packed contact bundle, unshared packed bodies or incomplete tree coverage. Each island owns all writes to its trees. Shared packed bodies use the original displacement and exact pose and velocity round trips (lone/stages.rs, lone/state.rs). Only the integer fault count is reduced. World split, free motion, rope advance, row build, ordered impulse writeback, readout and networks keep their original boundaries.

Two supporting changes target the measured serial time. Store each member's first awake tree during union to avoid a second connectivity walk. For at least 4,096 joints, evaluate independent loop paths in parallel with a minimum grain of 512 joints, collecting in joint order before the original stiffness accumulation (kn-physics/src/world/loops.rs). Thresholds are experimental.

## Release baseline

B measured 149.336 ms/frame with one worker and 53.701 with ten (2.78×). The 5× target is 10.740 ms. At unchanged one-worker speed, even ten equally fast cores with zero overhead would need 14.934 ms. That model needs at least 28% less work as well as perfect parallelism, and ignores slower cores. The bench reports 15,980 bodies, 26,500 joints, 4,900 moving bodies and 20 networks. Its measured single-thread cost is 7.47 ms per machine including fleet-wide work, higher than the assumed 3.2.

Whole-process CPU occupancy from time -l (includes setup, final hash, runtime and spinning). One worker used 91.57 CPU seconds over 91.63 s. Ten used 210.08 CPU seconds in 34.28 s, averaging 6.13 cores scheduled and 3.87 core equivalents unused against a nominal ten. This differs from the narrower island closure occupancy above.

F baseline 60.095 ms/frame, A 4.308, both at global width ten. All baseline timing runs had zero reported faults. Peak footprint below 311 MB.

## Replay procedure and resource incident

The first one-worker replay exceeded the requested 2 GB limit. Stopped at 55 steps, peak footprint 4,896,626,400 bytes. The stock Scene::hash path allocates a fresh formatted world string every call. The replay example now reuses one String across steps for World::write_state and every Network::write_state in stage order, after the same pose and velocity bits (kn-stress/src/hash.rs, stage.rs). The timed measure still uses the stock hash once at the end. A separate RSS watcher stops replay above 1,500,000 KiB.

Reusing the buffer matched every one of the 55 saved stock hashes. The progress file tracks subsequent runs.

Both 1,200-step baseline files match byte for byte (last hash d3449c7b836ba4f9). Peak footprints with the reused buffer were 224 and 237 MB.

The first candidate B run took 61.418 ms/frame at ten workers. The one-minute load rose from 5.36 to 10.61 during it, worst frame 191.52 ms, so the study includes repeats in reverse and forward order. Same final hash as baseline.

Candidate F 63.676 ms/frame and A 4.226. All three timed scenes matched baseline final hashes at step 2,400 with zero reported faults.

**Exactness passed.** All four 1,200-line files (base and new × 1 and 10) matched with cmp, SHA-256 f7c607fb7f46ec4d8bd52dc0c7c89ff0303c15bf39aa0b8e2619e52574a1dfee. Each line contains the step number, full scene FNV-1a hash and world split count. All splits were one. This covers B at seed 1. F and A were checked only at the timing endpoint. Candidate replay peak footprints 224 and 236 MB.

## Validation and candidate profile

Release library tests in kn-constraint, kn-physics, kn-stress, kn-articulation, kn-body, kn-rope, kn-contact, kn-couple and kn-math passed (241 passed, 0 failed, 4 existing ignores for #43, #90, #59 and a reduction tool). No game or Bevy build.

The ten-worker candidate profile took 57.261 ms/frame and entered sub.fused on 2,400/2,400 substeps. The four passes plus positions and momenta previously took 16.232 ms/frame and the fused phase took 13.904. Island setup went from 2.173 to 1.962, loops from 4.502 to 3.186, total substeps from 27.927 to 26.505. The baseline has additional task timers, and profiles are separate runs. Use release timings for speedup. The 30.756 ms outside substeps in the candidate profile alone exceeds the target.

## Final release comparison

Times are mean ms/frame over 600 frames per run. Speedup divides baseline by candidate. B10 uses the median of the three means per build. Other rows each have one run per build.

|Scene and global workers|Baseline|Candidate|Speedup|Step 2,400 hash on both|
|---|---:|---:|---:|---|
|B 10|59.036|55.842|1.057×|40f3cfec834b4a0b|
|B 1|149.336|151.682|0.985×|40f3cfec834b4a0b|
|F 10|60.095|63.676|0.944×|6f301927efcefc1b|
|A 10|4.308|4.226|1.019×|a1ed42e8c80d0281|

B10 ran baseline 53.701, candidate 61.418, then candidate 55.842, baseline 59.036, baseline 60.698, candidate 54.598. The first two runs were separated by other validation work. Both repeat pairs improved, but the fastest baseline beat every candidate. Median retired instructions for the whole B10 process fell only 1.7% (1.609 to 1.581 trillion). Treat small differences as uncertain on a shared machine. F's observed regression also argues against adoption.

## Adoption recipe

Keep the existing scheduler for now. The largest opportunity left spans the whole step. First profile loop preparation, collision and load readout alongside network work on a quiet machine. A machine-local schedule would have to preserve cross-machine contact discovery, world split decisions, global IDs and ordered writes. The one-worker measurement also calls for reducing total computation.

For an experimental port, start with a clean checkout at 260f7d3. Use the adjacent [adopt.patch](adopt.patch) with git apply --check and then git apply from the repository root. It changes five files under kn-constraint and kn-physics. Verified both application to fresh archived sources and byte comparison against the tested files. There are no new dependencies. The implementation follows the pinned sources cited above and the local A studies.

For reproduction, overlay guard, reproduce.sh, baseline.sh, candidate.sh, pairs.sh, watch.py, instrument.py, profile.py, adopt.patch and crates/kn-stress/examples/fleet_study.rs on a separate clean archive. Run bash reproduce.sh from its root on the same host. Keep the original HOME for launching guard. It derives the toolchain locations there and gives benchmarks a scratch HOME. Compare all four replay files and the timed endpoint hashes, and rerun the listed tests before considering a merge.
