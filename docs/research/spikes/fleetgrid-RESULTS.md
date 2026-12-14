# Fleet grid experiment at ec9402e

**Recommend the combined patch for integration review. B incremental maintenance 7.39×, whole broad 3.02×, frame 1.081×. All exactness gates passed.**

Standalone archive. Target 5× on Broad::update excluding the first build, including flags, cell maintenance, query, sort and fat edge replacement. Also count all calls including construction, whole World::broad_phase through weld filtering, and clean stress frames separately. Prior fleetpairs results suggest 346 rediscoveries per changed step. The detect study requires exact fat list access for sparse schedules. No change to sleep policy or motion bounds.

Use the fleetpairs fleet_study harness with seed and scale one, release normal pool, four steps per frame. Compare stock, fleetpairs only and combined. Check full ordered fat and candidate lists and serialized replay independently of clean timing.

## Stock profile

600 frames B10, 2400 full searches, 1363 incremental updates after construction. Mean 22.10 movers, 47099 cell entries, 124498 pairs on changed calls. Flags through cell merge, directory and big bodies cost 180.30 µs, query through sort 27.34 µs, pair retain and merge 401.15 µs. Total 608.79 µs, target 121.76 µs. All maintenance 1.3883 ms/frame, broad 5.0501 including filter 2.5457. Whole broad includes one diagnostic write per update. The first build cost 3.227 ms. See baseprof-b10.time and stats.py.

Both global rewrites must go. Keep the existing sorted query output and use cell hash buckets plus symmetric per-body sorted neighbor lists. Emit only larger neighbors in body order when a complete slice is requested. Preserve the original flat path for ungrouped workloads. The cache from fleetpairs is needed to avoid materializing the slice for every filter.

## Filtering control and proposed change

Rebuilt the original fleetpairs patch alone. B10 maintenance still 592.29 µs per incremental update, 1.3511 ms/frame including initial construction. Broad 2.8250, filter 0.3839 ms/frame. G had zero groups in all 2400 calls and 785 changed updates after the initial one, averaging 237 movers for 20248 fat pairs. It already bypasses the compact list. A regression on that path cannot be explained by eligibility maintenance. Prior G +5.9% remains a reason to run interleaved controls.

Combined candidate keeps both optional structures boxed so the ungrouped world carries two pointers. Promote after a previous filter retained at most half of at least 4096 fat pairs. This is a workload heuristic. Start with stock construction. On first qualifying motion, transfer cell records into a BTreeMap and push both directions of each lexicographic edge. Each body's lower neighbors arrive in order before its higher neighbors. Subsequent updates erase each old cell membership, add new ones, query against all final boxes, unlink both ends of each incident edge, then insert the sorted results symmetrically. Query still sorts and deduplicates before replacement. Cell bucket order is unobservable. Oversized boxes still test globally. A OnceLock caches the exact ordered slice for sparse searches, invalidated on every replacement. Rebuilding exclusions uses the same slice. The regular compact filter consumes moved flags and discoveries as before.

Stock clean first pass B 55.9263 ms, F 60.0401, A 4.2287, G 12.0583. Fleetpairs alone F 58.0645, A 4.2423, G 12.0892. F, A and G hashes and counters agree, including G fourth counter 10582. Timings include neither construction nor the final hash. The first three counters are the kn-stress bench gate. The fourth is unsettled contacts per kn-physics world/api.rs.

## B10 maintenance result

**7.39× faster incremental maintenance, 3.02× whole broad.** The combined build promoted on the first changed call (3.105 ms including conversion). All 1363 incremental calls used the grid. Average 346.46 discoveries. Same 6577469 final pairs over 2400 calls, B hash 40f3cfec834b4a0b, zero faults.

|B10 release|Stock|Fleetpairs|Combined|
|---|---:|---:|---:|
|Flags, cells and big, µs/change|180.30|174.16|26.94|
|Query and sort, µs/change|27.34|27.01|33.48|
|Fat edges and delta, µs/change|401.15|391.13|21.93|
|Total µs/change|608.79|592.29|82.35|
|All updates incl. first build, ms/frame|1.3883|1.3511|0.1928|
|Filter incl. eligible delta, ms/frame|2.5457|0.3839|0.3887|
|Whole broad incl. weld, ms/frame|5.0501|2.8250|1.6696|

Against fleetpairs alone, 7.19× incremental maintenance and 1.69× broad. Against stock, 7.20× all updates. Query became 6.14 µs slower. Saving 1.16 ms/frame in whole broad over the filter alone tracks the 1.16 ms saved by maintenance. The 5× whole-broad target is 1.010 ms. The filter timing includes eligible-list work. Profile logs use U for moved, cell entries, fat edges and three ns durations in the first two builds. Combined U replaces the middle counts with found and promoted flag to avoid forcing lazy flattening. W gives whole ns, filter ns, final count, group table length. Each timed update ends before writing U. W includes that write. Separate clean binaries have neither timer nor logging.

## Clean controls at 600 frames, ten configured workers

|Scene|Stock ms|Fleetpairs only ms|Combined ms|Hash|
|---|---:|---:|---:|---|
|B first|55.9263|51.9749|51.0044|40f3cfec834b4a0b|
|F|60.0401|58.0645|58.3476|3bf8cced18c52184|
|A|4.2287|4.2423|4.2270|a1ed42e8c80d0281|
|G first|12.0583|12.0892|12.0472|dc174745da6730e9|
|G second|13.8001| |12.3606|dc174745da6730e9|
|G third|13.8408| |12.8999|dc174745da6730e9|
|G fourth|12.2175| |12.1975|dc174745da6730e9|

First runs used B F A G, then reversed for fleetpairs, then B F A G combined. Adjacent G rounds 2 and 4 ran combined first, round 3 stock first. All G counters [0,0,0,10582], all others [0,0,0,0]. G mean 12.9792 → 12.3763 ms (−4.65%). No repeat of the previous 5.9% loss. G used the flat fallback on every update. Fleetpairs and combined profiled whole broad were 0.9356 and 0.9369 ms. The first and fourth clean comparisons are nearly tied. Large swings in the other two and no grid activity mean there is no evidence of a causal G speedup or proof that boxing fixes the earlier regression. F gained 2.82% vs stock but lost 0.49% vs filtering alone in a single pass. A was flat.

## B paired result

Adjacent rounds 2 and 3 ran combined first then stock first, respectively. Stock → combined 56.1090 → 51.4381 and 54.4326 → 51.4949 ms. Adjacent means 55.2708 → 51.4665 (1.074×). Across all three 55.4893 → 51.3125 ms, **1.081×**. Saving 4.177 ms of 44.391 required for 5× (9.41% of gap). Target 11.098 ms. The lone fleetpairs sample was 51.9749. Its 0.66 ms difference from the combined mean is within run variation. The isolated broad saving is stronger evidence of the grid's contribution. All three builds matched per-call moved and final count sequences on B. The two profiled G builds matched both sequences.

The new grid test passed against the flat implementation for 160 rounds with coincident and face-touching boxes, negative boundaries, oversized transitions, removals, returns, growth, cloning, deferred reads and changing membership and exclusions. The four inherited tests passed including cross-tree collision, weld split and force wake. Forward application of adopt.patch and of pairs.patch followed by grid.patch each yielded byte-identical source. Reverse check passed.

## Next independent target

Try 5× on the weld exclusion pass. The earlier fleetpairs profile counted 6581784 pre-weld edges and 6577469 final. Only 4315 drops, yet world/detect.rs walks parent links through fixed joints on each call to welded_to. Precompute the exact optional (tree, first moving ancestor) per body in parent order at topology rebuild, invalidate on every place change, merge and split, and compare IDs in the same ordered retain, preserving None semantics. Profile the old walk, cache construction and retain separately before adopting. Check chains, edits, and sparse schedule against the walk. This target has a low frame ceiling. Even removing all remaining refresh and weld time would save at most 1.09 ms/frame here. A larger frame project needs the physics solver. The first clean combined split was 43.41 ms physics including detection, 6.38 networks, 0.96 coupling and 0.26 controls per frame (kn-stress/src/bench.rs).

## Verification and reproduction

20 core and stress release library suites 324 passed, four ignored, zero failed. One doctest passed over 20 suites. See tests.log and docs.log. No game or Bevy build. All heavy commands used guard with load below six before launch, 60 s retry, nice 10, local target, offline two-job Cargo, silent scratch HOME and sequential runs. Timings use normal pool policy with global width 10. Reference and audit width 1 and 10 replay runs are untimed for performance purposes.

Recreate in a fresh standalone archive of ec9402e. Copy guard with execute permission, pairs.patch, grid.patch, adopt.patch, the fleet_study.rs example into crates/kn-stress/examples, and reproduce.sh, build.sh, prof.sh, run.sh, replay.sh, second.sh, audit.sh, controls.sh, tests.sh, trace.sh, profile.py, audit.py, stats.py and verify.py at the root. Run bash reproduce.sh. The profile harness temporarily inserts clocks and restores sources. The audit build adds a separate non-promoting flat Broad updated with the same movers. Each change compares the full ordered enlarged-box slice. Every search compares the compact output against the full filter before and after weld rejection. Performance builds omit audit instrumentation.

Each trace line records consecutive step number, FNV over all body pose and velocity bits, World::write_state and DC and AC network write_state, substep count, and detection_print covering contacts, impulses and sleep. Source order follows kn-stress/src/hash.rs and stage.rs. Hash comparison covers serialized simulation state, not derived acceleration structures. Control scenes use endpoint checks only.

    b789a05c6b0fdf9f947db2ceb40a6c8f15512ee568a28731d0af03b81dbf280b  base-1.hash
    b789a05c6b0fdf9f947db2ceb40a6c8f15512ee568a28731d0af03b81dbf280b  base-10.hash
    b789a05c6b0fdf9f947db2ceb40a6c8f15512ee568a28731d0af03b81dbf280b  audit-1.hash
    b789a05c6b0fdf9f947db2ceb40a6c8f15512ee568a28731d0af03b81dbf280b  audit-10.hash

All four traces matched byte for byte at every one of 1200 steps. Final state d3449c7b836ba4f9, detection c646419af7d94c25. One substep throughout. Both candidate audits passed 1200 ordered pre-weld and post-weld comparisons each, with no enlarged-list mismatch on any update. Maximum logged process footprint 313885392 bytes across benchmarks and replays. See verified.txt. No independent build peak measurement.

## Adoption decision

Take the combined implementation to integration review. Apply adopt.patch to stock ec9402e or grid.patch on top of the supplied pairs.patch. Retain the workload gate and all five tests. Re-run the differential suite and paired controls after rebasing. No general 5× frame claim. Promotion is one-way. A world that later loses exclusions, teleports most bodies repeatedly or needs the full slice on every active refresh can pay extra for adjacency and flattening. The threshold is a heuristic, not a measured crossover. Test those transitions for performance before wider rollout. G did not exercise promotion. No repository or other spike changed.
