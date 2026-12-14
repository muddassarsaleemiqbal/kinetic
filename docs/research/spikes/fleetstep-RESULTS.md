# Fleet whole step at ec9402e

Standalone archive. B target 5×, F and A controls. Release kn-stress, scale and seed 1, zero warmup, 600 frames. **Do not adopt. B10 measured 1.038× against the 5× goal.**

## Source audit

The baseline in crates/kn-stress/src/stage.rs overlaps only a single port-bearing DC network without AC. Multiple networks run independent Rayon tasks inside separate sensing, solve, settle and commit passes. Drive lines accumulate in DC then AC order (kn-couple/src/port.rs). World::advance in kn-physics/src/world/step.rs retains global search, wake, plan, loop design and split. world/loops.rs builds paths and accumulates stiffness in order. world/readout.rs already parallelizes transmitted forces by tree and loads by joint before ordered writes. world/pool.rs selects the normal pool. No private machine worlds. Study harness adapted from ../fleet with reusable state buffer following kn-stress/src/hash.rs and Stage::hash_into.

## B baseline profile

Mean ms/frame including first frame. Nested rows overlap. Network worker-ms sum individual timed tasks, including descheduling. Unoccupied time is network wall × width minus task sum and includes joins. Scheduled cores use process CPU seconds divided by elapsed from time -l, including setup, spin and final hash. Profile mutexes perturb timings. See prof-b1.log, prof-b10.log and first.log.

|Phase|1 worker|10 workers|
|---|---:|---:|
|frame|153.652|60.004|
|physics|123.118|51.262|
|substeps|81.785|28.528|
|outside substeps|71.867|31.475|
|broad|17.331|5.001|
|broad.bounds|4.995|2.234|
|broad.update|2.189|1.393|
|narrow|1.338|0.739|
|wake|0.357|0.466|
|plan|1.157|1.331|
|loops|4.465|4.622|
|loops.clear|0.371|0.360|
|loops.forces|2.901|2.956|
|loops.drives|0.187|0.186|
|finish|13.563|6.587|
|finish.loads|9.412|4.040|
|sleep|2.050|2.080|
|networks|29.368|7.423|
|coupling|0.926|1.046|
|controls|0.240|0.272|
|task: network solve|15.869|26.994|
|task: network commit|13.489|31.314|
|network worker-ms|29.358|58.308|
|network unoccupied worker-ms|0.010|15.926|
|CPU cores scheduled|0.998|5.999|
|unused core equivalents|0.002|4.001|

The ten-worker profile schedules about six cores. Network tasks occupy 78.6% of available network intervals versus 100% rounded at one. The 7.423 ms of networks is the largest independent block outside substeps. Collision (5.740 ms) and finish plus sleep (8.667 ms) provide two windows to overlap that work. Loops are nearly serial but smaller and depend on drive updates. Even hiding every network interval for free would only give 1.14× at these costs. Substeps alone exceed the 12.001 ms profiled target, and outside work alone also exceeds it. Achieving 5× needs work reduction across both.

## Experiment

Extend the single-network schedule to multiple networks with ports using World::step_coupled. Sense from the original world, solve independent DC and AC networks beside the existing global contact search when all drives are awake and early detection is legal. Sum and apply all drives in original order before the global advance. Settle after integration and commit beside completion only under the existing no-break guard. No changes to IDs, physical kernels, collision scope, world split, pool selection or controls. The existing single-network and uncoupled paths remain. The coupled path measures enclosing elapsed time, charging overlap once. Baseline Stage::step omits handoff time outside wide closures, so the candidate pays a slightly stricter timing boundary.

Release baseline B1 152.941, B10 56.548, F10 63.521, A10 4.564 ms/frame. B target 11.310 ms. All 2,400 steps with zero faults. Baseline B1 divided by ten is 15.294 ms, already above target even in an ideal equal-core model. Baseline binary saved before applying the experiment. Patch checked with git apply --check and applied to a copy of the archived file, then compared byte for byte.

## Release results

|Scene / workers|Baseline ms/frame|Candidate|Speedup|Step 2400 hash|
|---|---:|---:|---:|---|
|b10|56.548|54.453|1.038×|40f3cfec834b4a0b|
|b1|152.941|149.756|1.021×|40f3cfec834b4a0b|
|f10|63.521|61.587|1.031×|3bf8cced18c52184|
|a10|4.564|4.377|1.043×|a1ed42e8c80d0281|

All pairs matched at step 2400 with zero faults.

## Tests and replay

243 passed, 0 failed, 4 existing ignores (#43, #59, #90 and a circuit reducer). Release library tests covered kn-articulation, kn-body, kn-constraint, kn-contact, kn-couple, kn-math, kn-physics, kn-rope and kn-stress. See tests.log.

B at seed 1 passed all four replays. Each file has steps 1 through 1200, full FNV-1a state hash and world split count. All four files compared equal byte for byte, SHA-256 `f7c607fb7f46ec4d8bd52dc0c7c89ff0303c15bf39aa0b8e2619e52574a1dfee`. Every step used one substep. Final replay hash `d3449c7b836ba4f9`. The hash covers pose and velocity bits, World::write_state and every DC and AC Network::write_state in stage order. F and A have endpoint checks only. This trace does not exercise multiple substeps or prove equivalence on every topology.

## Decision and reproduction

Keep the original scheduler. B10 saved 2.095 ms/frame but needs 43.143 ms more to reach 11.310. One run per build and configuration, baseline B1/B10/F10/A10 followed by candidate A10/F10/B10/B1. The unchanged A path shifted by 4.3% in speed, more than B's apparent gain. B1 also improved without parallel overlap. The measurement cannot establish a repeatable benefit. Release B10 used 5.96 vs 6.08 scheduled core equivalents, with little change in total CPU work.

All builds and launches used guard, one heavy job at a time, one-minute load under 6 at launch with 60-second retries, nice 10, local target, two Cargo jobs, offline, silent benchmarks with scratch HOME. Highest recorded benchmark or replay footprint 340,017,896 bytes. Replay RSS watchdog threshold 1,500,000 KiB. No app or Bevy.

For experimental use only, apply adopt.patch at ec9402e with git apply --check then git apply. Only crates/kn-stress/src/stage.rs changes. For full reproduction overlay guard, first.sh, second.sh, replay.sh, watch.py, profile.py, summarize.py, reproduce.sh, adopt.patch and crates/kn-stress/examples/fleet_study.rs on a fresh standalone archive, preserving executable permissions. Run bash reproduce.sh there from the original shell HOME. This regenerates raw logs, comparisons and test summaries. Source references above are relative to crates unless otherwise indicated.
