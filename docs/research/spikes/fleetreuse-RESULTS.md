# Exact reuse at ec9402e

**5× missed. Keep experimental.** Two 600-frame B10 pairs averaged 55.516 → 51.089 ms/frame (1.087×). The reverse pair confirmed the direction. Only about 1.35% fewer instructions and 2.6% less process CPU time. The 5× target from the paired mean is 11.103 ms. This leaves 39.986 ms to remove. Consider the loop cache separately after edit, break, sleep and deep-path memory stress tests. Two pairs on a shared host do not establish a stable effect size.

Standalone git archive. B fleet target 5×, F and A controls. Using the fleetstep bench and buffered full-state replay. Previous scheduling studies found substeps and other work each independently exceed the target.

## Baseline and bounds

Release kn-stress measure at scale and seed 1, 600 frames from cold, 2,400 steps. B10 55.798 ms/frame, F10 60.205. B10 target 11.160. Eliminate 44.638 ms. Prior same-commit fleetstep profile (RESULTS.md, B10) had 28.528 ms substeps and 31.475 outside, including 4.622 loops. Even free loop design gives at most 60.004 / (60.004 − 4.622) = 1.083× on that profile. Its 1-worker loops took 4.465 ms, indicating a serial opportunity.

## Source audit and candidate

See crates/kn-stress/src/scenes/fleet.rs and machine/run.rs for origin, group, seed and the independently scheduled hydraulic controls after 4 s. Translation alone does not preserve floating-point operations. Existing scheduling, contact search and global split remain intact. See kn-constraint/src/block/path.rs for existing reuse of same or opposite adjacent slider directions, kn-sparse/src/lu.rs for the existing factor cache and kn-net-core/src/network/latency.rs for existing network reuse.

Compile loop support paths per World at the existing weight-share edit generation. Walk topology without sleep filtering. Remove common suffixes of same-tree paths, omit rigid loops and zero-lever kinds, keep drive IDs even on sliders, preassign sorted accumulation slots. Same-tree sides sleep together. Read sleep on each tree, drive effort by joint ID, and point transforms from live body or child-link poses. Preserve order within each stiffness sum and sorted application. No cross-world sharing or approximate keys. See kn-physics/src/world/{state,loops,topology,api,edit,reload,composite}.rs for the generation and joint mapping. This relies on all structural mutators maintaining that generation. Long paths increase retained storage and edit-heavy worlds pay compilation repeatedly.

Baseline B1 149.858, A10 4.263. Perfect scaling from B1 at unchanged throughput gives 14.986 ms, requiring at least 25.5% less serial work even with ten equally fast cores and zero overhead. Process CPU work includes setup, scheduling, spin and hashing. It is not an estimate of pure solver cost.

## Reuse census

Separate diagnostic build at ten workers. Each generated machine is tagged by its actual body range, including ungrouped bodies, without modifying collision groups. Sample after each step. The six velocity components per body, in insertion order, are a necessary subset for directly copying machine state even with origins removed. A mismatch excludes exact translation-only equality. A match would still need all remaining state, controls, contact environment and floating-point frame dependencies checked. This does not test alternative coordinate formulations.

For each tree contribution in kn-constraint/src/block/path.rs::assemble record local span indices, parent indices or root kind, term offsets, term types and link slots. Compare that layout, then layout with all direction bits, separately layout with all output matrix bits. Matching directions omit live articulated factors and are insufficient for response reuse. Matching output is an optimistic opportunity, not an input key. Full vectors compared with equality after hashing, f64::to_bits including signed zero. Each record counts once if a different machine already supplied that key this step in sorted machine order, and independently if present anywhere on the same machine last step. Per-body keys include local ordinal. No previous sample at step 1. No reuse measurements in timed binaries.

10,580 loops, only 960 with paths, 5,700 retained link visits in each of the first three steps. Positive lever counts varied (4,889 / 4,964 / 4,974). Cache topology only.

|Key|Records|Across machines|Previous step|
|---|---:|---:|---:|
|Machine velocities|48,000|0|0|
|Body velocities|38,352,000|0|0|
|Block path layout|672,000|638,400 (95%)|671,720 (every eligible record)|
|Layout + directions|672,000|182,400 (27.14%)|191,920 (28.56%)|
|Layout + matrix|672,000|52 (0.00774%)|0|

One edit generation over all 2,400 samples. All 52 matrix matches were in steps 1–3. None after step 3, well before controls diverge at step 961. See reuse.dat, reuse.time and analyze.py. The fully repeated block layout is only the setup before the live column sweeps and factorization. Loop plan reuse targets the larger serial opportunity. No blind copying, scene tests or scheduling changes in the patch.

## Release pairs

|Run|Base ms|New ms|Ratio|CPU ms/frame|Scheduled cores|Instructions G/run|Hash|
|---|---:|---:|---:|---:|---:|---:|---|
|b10|55.798|51.127|1.091×|360.23 → 350.25|6.08 → 6.41|1609.8 → 1588.0|40f3cfec834b4a0b|
|b1|149.858|145.968|1.027×|153.13 → 149.22|1.00 → 1.00|1413.4 → 1390.8|40f3cfec834b4a0b|
|f10|60.205|57.906|1.040×|387.60 → 389.80|6.06 → 6.32|1758.2 → 1732.8|3bf8cced18c52184|
|a10|4.263|4.160|1.025×|9.85 → 9.67|2.22 → 2.25|79.6 → 78.6|a1ed42e8c80d0281|
|repeat|55.235|51.051|1.082×|359.73 → 351.13|6.11 → 6.44|1610.8 → 1589.2|40f3cfec834b4a0b|

Release base order B10/F10/A10/B1, candidate reverse. Original normal pool selection with global RAYON_NUM_THREADS as shown, including smaller pools where chosen. Reverse B10 pair ran candidate then baseline. All ten runs zero faults and matching endpoints. Timed frame means exclude setup and final hash. CPU numbers are from time -l over the whole process. The original pair saved 4.671 ms/frame on B10, still 39.967 ms above target. B10 retired instructions fell 1.35%, B1 1.60%. More scheduled cores contributed to the wall result. F CPU time rose slightly.

## Checks

243 passed, zero failed and four existing ignores in release library tests of kn-articulation, kn-body, kn-constraint, kn-contact, kn-couple, kn-math, kn-physics, kn-rope and kn-stress. See tests.log.

All four fresh B traces compared equal byte for byte, steps 1 through 1,200, baseline and candidate at 1 and 10. SHA-256 f7c607fb7f46ec4d8bd52dc0c7c89ff0303c15bf39aa0b8e2619e52574a1dfee. Final state hash d3449c7b836ba4f9. Per kn-stress/src/hash.rs and stage.rs the harness hashes each pose and velocity, World::write_state, then every DC and AC Network::write_state in order. It reuses one String. Each line also records the global split (always one here). These are hash comparisons, with the usual collision limitation. F and A have step 2,400 checks only. The B run has no edits after initialization, so it cannot validate every edit, sleep transition or multi-substep case.

## Separate profile runs

|Phase ms/frame|Base 1|New 1|Base 10|New 10|
|---|---:|---:|---:|---:|
|frame|150.412|147.477|60.325|57.001|
|broad|17.123|17.169|4.965|5.023|
|narrow|1.304|1.287|0.721|0.727|
|wake|0.335|0.339|0.458|0.465|
|plan|1.059|1.063|1.371|1.378|
|loops|4.183|1.163|4.778|1.303|
|loops.clear|0.350|0.350|0.374|0.374|
|loops.forces|2.621|0.722|3.093|0.830|
|substeps|80.259|80.466|28.724|28.962|
|sub.free|25.846|25.859|7.524|7.562|
|sub.islands|2.188|2.224|2.291|2.338|
|sub.rows|2.501|2.478|1.214|1.212|
|sub.prepare|15.855|15.905|3.976|4.026|
|sub.biased|10.012|10.049|4.095|4.143|
|sub.project|8.058|8.089|2.459|2.491|
|sub.relax|7.218|7.242|3.652|3.667|
|sub.momenta|6.601|6.619|1.816|1.827|
|finish|12.771|12.865|6.594|6.608|
|sleep|1.881|1.877|2.086|2.083|
|task: network solve|15.864|15.739|26.715|26.123|
|task: network commit|13.548|13.439|30.891|30.723|

Nested phases overlap. All four profile runs matched B's release endpoint with zero faults. Timers use locks and perturb elapsed time. Network tasks sum elapsed worker intervals including preemption. B10 network wall 7.430 → 7.342 ms, worker intervals 57.606 → 56.846 ms, leaving 16.698 → 16.574 worker-ms outside these tasks (joins and other overhead included). B1 tasks occupied almost the full network interval. Across the whole release process the nominal ten-worker idle equivalents were 3.92 → 3.59, including serial sections, assuming ten equally available cores. Scheduling is unchanged. Individual passes still run multiple islands concurrently, joining between passes.

B10 loops fell from 4.778 to 1.303 ms (3.67×), explaining most of the profiled frame improvement. Removing all baseline loop work would give 1.086× on this profile. Candidate substeps alone cost 28.962 ms and everything else costs 28.039 ms. Either alone exceeds the 11.160 ms release target.

## Distinct next experiment

Try SIMD across structurally matched but numerically independent systems. Start with batched free-motion ABA over equal parent graphs and joint kinds (7.56 ms B10, 25.86 B1). Use separate f64 lanes and preserve each lane's exact operation order, including rounding and branches. Measure gather/scatter and mask waste, refresh layouts after edits, keep scalar fallback and check full hashes. If worthwhile extend the same approach to block response columns and hydraulic Newton solves with divergent active masks. The profile recorded 1,757,633 Newton iterations for 79-unknown components alone. No single one of these kernels has a 5× whole-frame ceiling. A successful approach needs to cut work across phases.

## Reproduction

All work in a standalone ec9402e git archive. Apply adopt.patch from its root with git apply --check then git apply for the candidate alone. Verified forward application, file comparison and reverse check. Only kn-physics/src/world/{api,loops,state}.rs change. The adjacent harness follows the prior fleetstep study.

To regenerate the measurements, overlay guard (executable), baseline.sh, study.sh, probe.sh, probe.py, reuse.rs, analyze.py, phases.sh, phases.py, replay.sh, watch.py, candidate.sh, compare.py, repeat.sh, reproduce.sh, adopt.patch and crates/kn-stress/examples/fleet_study.rs on a fresh archive. Run bash reproduce.sh with the original shell HOME. Probe instrumentation is temporary and restored before the next build. See counts.txt, pairs.md, phases.md, tests.log and the four .hash files. Guard checks one-minute load below six before each build and launch with 60 s retries, nice 10, two Cargo jobs, offline, local target, silent benchmarks and scratch HOME. Sequential heavy jobs, replay watchdog at 1,500,000 KiB RSS, no app or Bevy. Highest recorded run footprint 312,148,688 bytes. Build logs have local paths redacted.
