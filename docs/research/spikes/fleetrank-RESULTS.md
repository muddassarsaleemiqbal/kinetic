# Fleet rank study at ec9402e

**Adopt as an incremental optimization after review.** B10 frame 1.020×, summed fallback work 1.914×, capped solves 5.663×. Only the capped subset cleared 5×. Small active systems regressed. All four replay traces matched.

Standalone archive. Comparing the whole-block fallback and active-set costs separately from the frame. Prior blocks experiments addressed signed columns and impulse traversal. Reusing only the fleetsimd measurement harness.

## Protocol and stock timing

Fresh release builds of kn-stress fleet_study with default pool policy, scale 1 and seed 1. Each timing includes all 600 frames from rest, four steps per frame. B10 stock 54.699 ms (5× target 10.940 ms), including 46.965 ms physics. All fault counters zero. Individual blocks are built anew in prep.blocks, shared by biased solve, projection and optional relaxation within the substep. The pool already parallelizes preparation and islands. See kn-physics/src/world/pool.rs, kn-constraint/src/substep.rs and block/path.rs.

The detailed diagnostic separates reduction by block size and equality/Schur ranks, then groups active-set iterations by actual system size, free count and retained rank. Times inside iterations exclude subsequent logging. Repeated masks within a solve and recent matrix fingerprints are opportunity estimates only. Profile totals include instrumentation overhead. A separate lightweight paired profile will time the full relevant regions.

## Diagnosis before changes

B1, 600 frames, distribution.log and distribution.txt (python3 summarize.py). All 48,000 48-row blocks failed reduction across the partition, with 12/12 equality pivots and 13/36 Schur pivots. All 288,000 30-row blocks retained reduction with 21/21 and 3/9 pivots. Another 192,000 nine-row blocks have no equality, distinct from cross-partition dependence. No tied velocity solves. Failed reduction took 2.330 worker-ms/frame, including 0.081 for equality setup and 0.506 for W. Whole projection on 48-row blocks uses 14–24 active rows.

Of 2,123,123 active iterations, 1,530,332 worked on nine-row systems and 592,791 on 48-row systems. The latter spent 1.106 ms gathering, 2.595 factoring and 0.564 substituting per frame against 0.170, 0.247 and 0.093 for the small systems. Leading factor bin by cost was 25 free, rank 23 (67,074 calls). Of 96,000 large solves, 39,577 ended at one iteration, 30,931 at two, and 13,752 reached 32 (440,064 iterations). Within a call 401,393 large iterations revisited the same free indices. 456,663 had a recent matching matrix/reference fingerprint, potentially including other machines. A repeated free set alone does not imply identical RHS.

## Selection

Skip deterministic cycles of the full bound state. This can remove gather, factor, substitutions and residual checks together, without persistence across calls. Separately stop building the Schur null basis once the existing crossing test succeeds, retaining the same first-to-last Gram-Schmidt and original pivot tests. No shortcut from mathematical rank alone. Instrument near the active-set entry/exit to distinguish solves reaching the cap, all large solves and the complete fallback cost.

## Implementation details and checks

The two-bit encoding stores free, lower or upper at each position for up to 64 rows. The lookup compares entire u128 keys. Larger systems and inconsistent dimensions retain the loop without tracking. Only successful transitions enter history. The same post-transition state implies the same future outputs because all bound values are assigned from immutable terms and every free coordinate is overwritten by a fresh solve. Even if a state has multiple predecessors, at the second visit the current output is the one produced by the cycle. Removing whole periods leaves it unchanged when the remaining count is divisible by the period. Otherwise the tail runs normally. Tracking stops on the first repeat. Nothing survives a call. No change to the logical 32-iteration limit.

The active gather enumerates bound indices in order and copies only the lower free triangle read by Factor. Schur construction gathers each A_IE row once. Pivots are unchanged. any_null visits directions in original order and stops on the first successful original crossing comparison. Full solves still build the complete basis. All-dropped factors still test original-coordinate unit vectors. Based on the archived block.rs (Nocedal and Wright §16.5), dense.rs (Golub and Van Loan §§4.2.8, 5.5.1), reduce.rs (§3.2.11) and deterministic finite-state repetition.

The new tests include a four-state positive definite cycle with two different all-bound states, five starts and variations of rank reference, regularization and bound width compared bitwise with skipping disabled. Also tested are first/last state bits, rank at either side of DEPENDENT, a later witness, a completely dropped matrix, full rank and nonfinite input. The skipped and unskipped test paths share the gather. The independent archive replays check the whole patch.

## B stock profiles

The standard feature profile reports B1 blk.factor 5.913, blk.dense 6.924 ms/frame. B10 sub.prepare 4.018, sub.biased 4.557, sub.project 2.444 and sub.relax 4.193 wall ms within 61.147 profiled ms. Even deleting these entire enclosing regions gives about 1.33× in that build. Profile locks increase costs, especially at ten workers. Separate focused runs exclude standard feature timers and sum local monotonic intervals before updating padded counters. They include preemption and may overlap between workers.

## Release measurements

All 20 copied core library suites passed (322 passed, four existing ignores, zero failures), including the three new tests. One doctest passed across those crates. Stock one- and ten-worker hashes were identical for all 1,200 steps.

|Run|Base ms|New ms|Ratio|CPU ms/frame|Scheduled cores|Instructions G/run|Hash|
|---|---:|---:|---:|---:|---:|---:|---|
|b10|54.699|53.444|1.023×|355.68 → 348.47|6.11 → 6.12|1611.9 → 1550.6|40f3cfec834b4a0b|
|b1|149.165|147.501|1.011×|152.43 → 150.80|1.00 → 1.00|1413.8 → 1354.5|40f3cfec834b4a0b|
|f10|61.808|60.920|1.015×|393.85 → 389.03|6.01 → 6.01|1756.9 → 1690.9|3bf8cced18c52184|
|a10|4.264|4.192|1.017×|9.90 → 9.73|2.23 → 2.25|79.6 → 78.2|a1ed42e8c80d0281|
|repeat|54.281|53.376|1.017×|355.80 → 349.00|6.16 → 6.14|1611.0 → 1550.5|40f3cfec834b4a0b|

B10 paired mean 54.490 → 53.410 ms (1.020×), saving 1.080 ms of the required 43.592 ms, about 2.5% of the gap to 5×. Absolute target on that mean is 10.898 ms. Both B10 pairs saved about 3.8% of retired instructions. CPU and scheduled cores include startup, hashing and pool spin, normalized by 600 frames and elapsed process time respectively. Shared host, two B pairs and one pair per control. Small deltas are uncertain. All ten uninstrumented runs completed 2,400 steps with zero faults and matched endpoints.

## Focused kernel definitions

In these traces the large active systems (>16 rows) are exactly the 48-row fallback blocks. Cap counts logical iteration 32 even after skipping. Large includes cap plus large_other. Active includes small too. Fallback adds crossed reduction (cross) and large projection gather/solve (project) to large. This excludes block matrix construction, RHS preparation before active_set, applying answers, and reduced systems. Schur_guard is nested in cross. Work counts actual iterations, tested directions for Schur checks, active projection rows, fat pairs entering Broad::pairs and candidates entering the weld filter. Stock builds all directions before testing. No profile feature in this comparison.

### B1 focused profile, summed worker-ms per frame

|Region|Stock|Candidate|Ratio|Calls|Work before → after|
|---|---:|---:|---:|---:|---:|
|cap|3.1548|0.5000|6.310×|13,752|440,064 → 61,559|
|large_other|1.6967|1.5885|1.068×|82,248|152,727 → 152,727|
|small|0.9327|1.0303|0.905×|960,000|1,530,332 → 1,530,332|
|cross|2.2307|1.1648|1.915×|48,000|48,000 → 48,000|
|project|0.3025|0.2972|1.018×|48,000|986,424 → 986,424|
|pairs|12.3863|12.3209|1.005×|2,400|296,517,191 → 296,517,191|
|weld|0.1415|0.1405|1.007×|2,400|6,581,784 → 6,581,784|
|schur_guard|1.0853|0.2637|4.115×|48,000|48,000 → 48,000|
|schur_rest|0.5742|0.6264|0.917×|336,000|1,728,000 → 1,728,000|
|large|4.8515|2.0885|2.323×|96,000|592,791 → 214,286|
|fallback|7.3847|3.5506|2.080×|192,000|—|
|active|5.7842|3.1188|1.855×|1,056,000|2,123,123 → 1,744,618|

### B10 focused profile, summed worker-ms per frame

|Region|Stock|Candidate|Ratio|Calls|Work before → after|
|---|---:|---:|---:|---:|---:|
|cap|4.8598|0.8582|5.663×|13,752|440,064 → 61,559|
|large_other|2.8577|2.7156|1.052×|82,248|152,727 → 152,727|
|small|2.3140|2.5051|0.924×|960,000|1,530,332 → 1,530,332|
|cross|3.6173|2.0965|1.725×|48,000|48,000 → 48,000|
|project|0.5190|0.5220|0.994×|48,000|986,424 → 986,424|
|pairs|2.4417|2.4376|1.002×|2,400|296,517,191 → 296,517,191|
|weld|0.1866|0.1871|0.997×|2,400|6,581,784 → 6,581,784|
|schur_guard|1.8283|0.4948|3.695×|48,000|48,000 → 48,000|
|schur_rest|1.4751|1.5264|0.966×|336,000|1,728,000 → 1,728,000|
|large|7.7175|3.5738|2.159×|96,000|592,791 → 214,286|
|fallback|11.8538|6.1923|1.914×|192,000|—|
|active|10.0315|6.0789|1.650×|1,056,000|2,123,123 → 1,744,618|

## Interpretation

Only the capped subset cleared 5×. It skipped 378,505 iterations, leaving 4.48 actual iterations on average for those 13,752 calls. B1 total fallback target 1.477 ms was missed even by the 1.589 ms of non-cap large solves alone. Large active-set work fell 2.323×, the whole fallback path 2.080×, and all active-set work 1.855×. B10 worker-time ratios were 2.159×, 1.914× and 1.650×. Each cross check stopped at its first witness, saving construction of the remaining 22 null directions per block. Small active systems cost 0.098 ms more at B1 and 0.191 worker-ms more at B10, with unchanged iteration counts. The remaining Schur guards also cost a little more. There is no attribution of that regression to a single individual change. Focused timers include overhead. Pairs and weld measure outer wall intervals, unlike the nested parallel worker regions.

## Next independent 5× experiment

Target Broad::pairs filtering (kn-contact/src/broad.rs, called in kn-physics/src/world/detect.rs). Measured 12.386 ms at B1 and 2.442 wall ms at B10 versus just 0.141 and 0.187 for the subsequent welded_to filter. 296,517,191 fat candidate visits over 2,400 steps produced 6,581,784 pre-weld candidates (2.22%). The timers include collection. Aim for 2.48 / 0.49 ms. First count rejections and time each predicate separately, then cache topological eligibility for sorted fat pairs while jointed, ignored, groups and body placement are unchanged. Recompute on exact invalidation or changed membership. Test dynamic tight overlap on survivors every step, batched by common first body with contiguous second-body bounds and ordered compaction. If tight overlap already eliminates most visits, focus on that batched scan instead of topology caching. Preserve pair order, sleeping pairs and all transitions. Profile rebuilding as well as scanning. Even 5× saves only about 1.95 ms of B10 at this share.

## Secondary phase check and reproduction

Feature-profile B10 wall ms/frame for prepare, biased, project, relax changed from 4.018, 4.557, 2.444, 4.193 to 3.793, 4.227, 2.440, 3.846. Both widths report 48,000 fallback decisions and 1,744,618 executed iterations in the candidate. Region.*.whole in these logs includes nine-row blocks without an equality. Use the focused figures above to isolate cross-partition cases. All 19 bench/profile logs have the corresponding release endpoint and zero fault counters (check.py).

To reproduce, extract a standalone git archive of ec9402e into an empty directory. Overlay adopt.patch, guard (executable), all top-level .sh and .py files and crates/kn-stress/examples/fleet_study.rs. Run bash reproduce.sh then python3 check.py. Reproduction creates original and candidate copies and temporarily adds diagnostics, restoring source after each profile. The experimental patch alone applies with git apply --check adopt.patch then git apply adopt.patch at the archived root. Forward and reverse checks and byte comparison with the candidate sources passed. No test harness, profile edits or other spike changes in the patch.

The archive keeps the normal pool policy. RAYON_NUM_THREADS sets global width, and smaller scenes can use a smaller pool. Cold order B10, F10, A10, B1 for stock, reverse for candidate, then adjacent B10 stock and candidate. Runs used offline release, local target, silent scratch HOME, two build jobs, nice 10 and one heavy command at a time. Load guard requires one-minute load below six at each launch, retrying after 60 s. Replay RSS watchdog at 1,500,000 KiB. No app or Bevy builds.

The B replay compares consecutive step number, full hash, and substep count for all four files. The harness hashes raw body poses and velocities, World::write_state and each DC and AC network's write_state in stage order. Coverage is seed 1 for 1,200 steps. F and A only have endpoint checks. All four files matched byte for byte. SHA-256 f7c607fb7f46ec4d8bd52dc0c7c89ff0303c15bf39aa0b8e2619e52574a1dfee. Final step d3449c7b836ba4f9. Each step used one world substep. Peak recorded benchmark footprint 314,082,000 bytes. See verified.txt.

## Adoption decision

Recommend porting the tested patch as a modest saving. Both B10 pairs improved, F and A moved in the same direction, retired instructions fell and exactness gates passed. Keep the existing rank thresholds, pivot order and cap. Carry the differential tests with the changes and rerun the same gates against the destination revision. Check workloads dominated by small blocks before enabling broadly, given their measured slowdown. No production changes made. The full rank kernel and frame missed 5×. Move the next independent spike to the measured pair scan above.
