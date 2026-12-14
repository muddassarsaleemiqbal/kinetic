# Fleet pair filtering at ec9402e

**Filter goal met. Hold general adoption pending G investigation.** B1 40.66× and B10 6.54× filtering, B10 1.75× whole broad and 1.071× frame. All four replay files agree. G slowed 5.9% in adjacent controls.

Standalone archive. Prior fleetrank measured 12.386 ms B1 and 2.442 ms B10 per frame in Broad::pairs. Test this region including collection, then the whole World::broad_phase and the full stress frame separately. Preserve global grid discovery, ordered candidates and sleeping contacts. The earlier detect and gpile work addressed sparse awake piles and sleep policy. Neither changes here.

All runs use the normal pool policy, silent scratch HOME, offline release, nice 10, two build jobs and one heavy command at once with a load check below six and 60 s retries. Seed and scale one. The fleet_study harness comes from fleetrank.

## Stock controls underway

Initial 600-frame B10 56.138 ms (5× target 11.228), F10 60.499 ms. Both 2,400 steps with zero faults. Timings exclude construction and final hashing. Stock and candidate profiles time from the start of World::broad_phase to after the weld retain, with a nested interval around pair filtering. Per-call output and oracle comparisons are outside those intervals. A separate diagnostic compacts after each predicate, so its stage costs include temporary writes and do not add up to the fused release loop.

Stock B1 151.853 ms, A10 4.275 ms, G10 12.074 ms. G has [0, 0, 0, 10582] in Measure.faults. The first three are the gate (kn-stress/src/bench.rs lines 211–215). The fourth counts contact constraints still above tolerance, kn-physics/src/world/api.rs lines 489–493. Require identical fourth counters as well. Other stock rows have all four zero.

## Rejection survey and choice

First 60 B1 frames, 240 calls, 29,341,925 fat pairs. In stock order 4,606,977 failed tight overlap, zero failed tree, 6,360,000 failed jointed, zero ignored, 17,755,748 failed group, 619,200 passed and none failed weld. Independent same-group count 26,423,525 (90.05%). Only 2,515,200 passed all structural tests before tight. The 26,500-entry joint list was queried for every tight hit. Staged serial compaction cost 1.042, 0.647, 12.074, 0.00012 and 0.160 ms/frame respectively. Three updates including initial construction moved 16,021 boxes cumulatively. Structure epoch constant. See survey.time and summarize.py.

Cache a compact ordered subset of fat pairs. Reject groups before looking up edges. Compare the structural inputs by value so callers cannot accidentally reuse stale results after a group or joint change. Keep tree membership, bounds and weld decisions live. Invalidate on every grid update including active refresh. No sleeping tests or island partitioning. Source is the archive's broad.rs (enlarged-box grid), world/active.rs (sparse schedule), detect.rs and now.rs.

## Implementation

The full run changes more often than the opening sample. B1 stock 12.477 ms filter, 17.224 ms whole broad including weld. Late in B the fat count changes almost every step. Instead of rebuilding on each change, hand off the update's existing moved flags and sorted found vector by ownership. During filtering, remove every old edge incident to a moved endpoint, test only found edges for structural eligibility, then merge the two sorted disjoint subsets. This is selection distributed over the stock merge. A second update before consumption discards the cache. A mismatch in any of the three input vectors rebuilds from all current fat pairs. Empty group tables retain the original algorithm to avoid maintaining a second almost-full list on ungrouped workloads. Stock fat pairs, scheduled searches and collision geometry are unchanged. No topology epoch assumptions or hash comparisons. The extra storage is a copy of exclusion tables, eligible edges and at most one pending delta.

Tests include a synthetic 70-body differential with changing tree membership, exact face ties, simultaneous removal and return, ignored edits and two grid changes between reads. Physics tests cover a stationary group toggle, a weld merge and split, and two moving trees approaching from different grid cells. In test builds each full search checks the complete ordered pre-weld vector against stock.

Stock B10 filter 2.550 ms/frame and whole broad 4.967 ms. Both stock profiles counted 296,517,191 fat, 6,581,784 pre-weld and 6,577,469 final pairs over the 2,400 searches. Stock full-state and contact traces match at one and ten workers through step 1,200, ending d3449c7b836ba4f9 and c646419af7d94c25.

## B10 focused result

Filter 2.55012 → 0.38985 ms/frame (6.54×), whole broad 4.96704 → 2.84610 (1.75×). 25,579,538 eligible edges scanned, 8.63% of original. 1,363 incremental updates with 472,225 newly discovered entries. Mean 114.20 µs per delta call vs 75.46 µs without a delta including the initial build. Timing includes comparing exclusions, list maintenance and collection. The complete fat list still updates and merges outside the filter, inside whole broad. All three pair totals match.

## Filtering and scaling

|B wall ms/frame|Stock|Candidate|Gain|
|---|---:|---:|---:|
|1 worker filter|12.47718|0.30690|40.66×|
|10 workers filter|2.55012|0.38985|6.54×|
|1 worker broad|17.22408|5.08500|3.39×|
|10 workers broad|4.96704|2.84610|1.75×|

Stock filtering scales 4.89× going from 1 to 10, candidate 0.79×. Whole broad scales 3.47× and 1.79× respectively. The compact scan has little parallel work and the delta retain and merge are serial. This is a cross-run wall comparison, not a direct measure of worker idle time. B1 initial cache build + scan 785 µs, unchanged 52.57 µs, updated 94.56 µs. B10 704, 74.85 and 114.20 µs. First call included in all frame means. Both widths agree on all counts. No global profiler locks. Profile builds log a line outside each timed interval and candidate logs an extra edge record. Use separate clean binaries for frames.

## Next independent 5× target

Target the global fat-list and cell-directory maintenance on moving steps. See breakdown.py. In the candidate B10, broad minus filter took 879 µs per call on 1,363 updates versus 262 µs on 1,036 unchanged searches, excluding initialization. B1 1,597 versus 657 µs. The B10 difference amounts to about 1.40 ms/frame, an opportunity estimate including differences in motion and weld cost. Only 346 found pairs per incremental update on average versus ~124k pairs rewritten. In broad.rs update the stock implementation filters and merges the full sorted arrays. Profile cell and edge rebuilds separately, then test sorted pages keyed by lower endpoint and cell hash, with reverse incidence to remove old moved-endpoint edges. Replace only dirty pages, preserve deterministic iteration and compare complete fat lists against stock including multiple movers. Target 5× on incremental update itself. Even removing the entire measured difference would be a small frame win.

## Clean 600-frame runs

|Run|Base ms|New ms|Ratio|CPU ms/frame|Scheduled cores|Instructions G/run|Hash|
|---|---:|---:|---:|---:|---:|---:|---|
|b10|56.138|52.448|1.070×|361.12 → 334.55|6.05 → 5.97|1608.9 → 1538.5|40f3cfec834b4a0b|
|b1|151.853|139.551|1.088×|155.15 → 142.80|1.00 → 1.00|1413.8 → 1341.5|40f3cfec834b4a0b|
|f10|60.499|57.878|1.045×|388.72 → 365.80|6.05 → 5.93|1758.0 → 1680.3|3bf8cced18c52184|
|a10|4.275|4.486|0.953×|9.98 → 11.10|2.24 → 2.40|79.7 → 82.0|a1ed42e8c80d0281|
|g10|12.074|13.489|0.895×|52.13 → 57.58|4.08 → 4.06|316.5 → 322.5|dc174745da6730e9|
|repeat|55.969|52.180|1.073×|360.70 → 334.10|6.06 → 6.00|1610.2 → 1538.8|40f3cfec834b4a0b|

B10 paired means 56.054 → 52.314 ms/frame, 1.071×. Saving 3.739 ms of 44.843 required for 5× (8.34% of that gap). Target 11.211 ms. Both B10 pairs save about 4.4% of instructions. The observed frame delta exceeds the isolated 2.12 ms broad saving. Separate samples cannot attribute that excess to this kernel. CPU and scheduled cores are process user+system divided by frame count or elapsed time, including startup, pool spin and final hash. Normal pool selection may use fewer than the configured ten for smaller scenes. Baseline order B10, F10, A10, G10, B1 then reverse candidate order, then adjacent B10 stock and candidate.

## Control repeats

Three additional adjacent 600-frame pairs per control, new first in rounds 2 and 4. A means 4.2110 → 4.2137 ms, effectively flat. G 12.1058 → 12.8198 ms (+5.9%). G slowed in 2 of 3 extra pairs and the initial pair. All-four medians A 4.2152 → 4.2237, G 12.1259 → 13.2582. See controls.txt. G preserves all counters and hash. Its ungrouped bodies should take the old pairs loop (scenes/collapse.rs and composite.rs). The additional field, control flow, code layout and host scheduling are possible factors. There is no causal attribution. Count this as an unresolved regression.

## Checkpoint

20 core and stress library suites 322 passed, zero failed, four pre-existing ignores. One doctest passed. Includes the three new pair tests with ordered-vector oracle enabled in physics unit tests. Added a fourth test-only case after this run for a singleton collision group vs an ungrouped stock twin through sleep, applied force and wake. Production source unchanged. Forward application to archived source copies, byte comparison and reverse check passed.

## Final exactness and reproduction

The additional sleep/wake test passed together with the other two physics pair tests (wake.log). That makes 323 distinct library passes across runs. In each 1,200-step candidate B replay at global widths 1 and 10, every full call checked ordered pairs directly against Broad::pairs before and after weld filtering. Zero mismatches, 1,200 calls per replay. All four trace files matched byte for byte. Each line contains consecutive step number, full FNV hash (body pose and velocity bits, World::write_state and DC and AC network write_state), substep count and detection_print (pair IDs, manifold and impulse data, sleep state). Every step used one substep. Full-state hash d3449c7b836ba4f9 and detection c646419af7d94c25 at step 1,200. Trace SHA-256 b789a05c6b0fdf9f947db2ceb40a6c8f15512ee568a28731d0af03b81dbf280b. These are hash comparisons of serialized state, not direct byte comparisons of entire worlds. The four 600-frame profiles also matched counts at every step. F, A and G checks are endpoints. All clean runs had zero gate faults. G's 10,582 unsettled contacts persisted unchanged. Maximum logged run footprint 310,510,264 bytes. Replay watchdog limit 1,500,000 KiB.

Extract a fresh standalone ec9402e archive. Copy adopt.patch, guard (executable), the top-level shell and Python scripts and crates/kn-stress/examples/fleet_study.rs. Run bash reproduce.sh in that copy, then python3 breakdown.py. The runner builds clean and temporarily instrumented versions and restores both Rust source files after each profile. Results use release thin LTO, 600 cold frames of four steps, scale and seed 1, normal pool. The finished patch includes all four added tests so the reproduced full suite should include the final wake test. Scripts patch.py and implement.py were development helpers only, unnecessary for reproduction. See summary.txt, controls.txt, frames.md and verified.txt.

## Adoption decision

Keep this candidate for review. Hold a general rollout until the repeatable G risk is isolated. First instrument actual cache use on G and run interleaved same-binary dispatch comparisons with equal data layout. For a port, apply adopt.patch to the archived revision, retain the full sorted-list oracle and tests, and repeat the gates on the destination. No behavioral switches, scene-specific assumptions or diagnostics in the production path. Snapshot storage and serial merges may penalize grouped scenes with few exclusions or many edits. No repository changes, commits or pushes.
