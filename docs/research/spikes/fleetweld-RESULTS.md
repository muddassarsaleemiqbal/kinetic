# Fleet weld recovery at ec9402e

**5× missed. Recovery 1.38× stock and 1.47× fleetloads. Clean B mean 1.027× stock and 1.008× fleetloads. All exactness gates passed. Do not adopt.**

Standalone archive. First measure stock weld recovery and scatter on B at both widths. Compare against fleetloads separately. No fleetgrid changes.

## Profile first

Stock B10, 600 release frames, 2400 steps, seed and scale 1. Transmission 0.556 ms/frame, joint collection 1.251, copy 0.331, weld recovery with flatten 1.578, scatter including couplings 0.286. 11080 welds every step among 26500 joints. Loads 4.153 including diagnostic output and finish 6.649. Recovery is substantial, so keep the weld target. No exclusion change. See profile.py and prof-b10.time.

The inherited fleetloads patch combines transmission and recovery. To isolate recovery in all three variants, diagnostic builds will run the original general transmission first, disable the fused transmission and time the weld call and its ordered scatter separately. Include plan preparation and rebuilds. Also time the actual production schedule through finish.loads and finish, then clean frames without any physics clocks.

B1 over 600 frames gives 1.191, 2.650, 0.355, 4.759, 0.248 ms/frame in the same order, loads 9.376 and finish 13.367. Scatter alone is close to one fifth of recovery plus scatter at ten workers. A topology plan must retain parallel tree work and exact arithmetic.

## Design and exactness protocol

Use the world edits counter already used for packing (world/state.rs, step.rs). Merge and explode increment it, as do topology, removal and mass APIs (world/composite.rs, topology.rs, api.rs, edit.rs). Quiet mass change in reload.rs excludes riders and does not change attachment indices. Rebuild the sparse plan lazily before the next weld read. Each composite stores child link/rider pairs in original link order and destination indices in rider order. Keep scratch force, pose and output vectors on the populated trees only. Match plans by increasing tree index, clearing output on sleep or exclusion. Recheck solver membership on every read, retain packed acceleration and run general transmission as in fleetloads. Use poses from this step's balance for the final child frame. Read all physical values live. Keep the original reverse addition order, joint scatter order and unmodified force clearing and breaking. See kn-articulation/src/composite.rs (Featherstone 2008 sections 5.3 and 7.3), world/welded.rs and world/readout.rs.

The study.rs harness hashes every pose and velocity, World::write_state and DC and AC network states in stress hash order, plus detection_print, substep count and a second digest over exposed joint forces and moments and coupling loads. The differential harness uses an independent copy of the original weld_forces, compares ordered weld indices and all six component bits before scatter, then compares every joint slot including broken joints and every coupling after readout. Restore general_trees and index because Lone::clone resets transient solver membership. Additional test on the hinged arm exercises two siblings on the same rider, mass change, clone, toggling composites, split, rejoin and body removal.

## Stock subdivisions and baseline replay

The 100-frame single-worker detail.sh run counts 640 composites per step. Child list and output setup 0.360 ms/frame, balance including force allocation 1.410, child additions 0.123, reverse sum 0.130, child frame conversion including reads and pushes 2.447. These are instrumented intervals with clock overhead on small composites. They exclude gathering, flatten, destruction outside those intervals and scatter. The largest interval motivated caching the fixed child anchor and orientation next to each destination when the weld is live at plan creation. The API changes joint drives separately, and place changes go through edits. The dynamic pose is still composed once each read, with the same two successive products. No reassociation. Even the measured balance alone exceeds a fifth of stock B1 recovery.

Both stock traces compared equal at each step 1–1200, SHA-256 1e7a8e9d09047f6710a18c7bf5c645fa70718fdec09ee9eab2e5925b8e45f5d7.

## Diagnostic kernel, B10

All 2400 calls per build. Wall ms/frame. ks, kl and kw are stock, fleetloads and candidate. Standalone recovery includes gathering, plan creation, output storage and any flatten. Scatter includes destruction of transient output, excludes coupling writes. In stock, ordinary joint work precedes recovery. In both derivatives it separates recovery from scatter. This difference in cache state is part of the schedules. The split adds a separate transmission join in both derivatives, so use only the fused phase runs for the actual production cost.

|Metric|Stock|Fleetloads|Candidate|vs stock|vs fleetloads|
|---|---:|---:|---:|---:|---:|
|Recovery|1.5651|1.6664|1.1335|1.381×|1.470×|
|Scatter|0.2860|0.2666|0.3639|0.786×|0.733×|
|Combined|1.8511|1.9330|1.4974|1.236×|1.291×|

5× missed. Stock recovery target 0.3130 ms, combined target 0.3702. Scatter alone now costs 0.364. Relative to fleetloads the 0.533 recovery saving loses 0.097 to slower scatter. The first recovery call with construction took 1.125 ms vs stock 0.431 and fleetloads 0.445 per step. This includes cold work, not an isolated rebuild timer. A global rebuild can be expensive on edited worlds. The incremental benefit is smaller than comparing the combined patch to stock on finish.loads would imply.

Both patch paths passed check.sh. Differential suite 47 passed, 0 failed, 1 existing ignore, including weld_plan_survives_edits_and_child_attachments (differential.log).

## Production schedule

B10, 600 frames per build. Phase clocks are identical in base, prior and after. finish includes one diagnostic write after break_members. No diagnostic clocks in stock, loads or new. Normal world/pool.rs policy throughout. Kernel order stock → fleetloads → candidate. Phase order candidate → fleetloads → stock.

|ms/frame|Stock|Fleetloads|Candidate|vs stock|vs fleetloads|
|---|---:|---:|---:|---:|---:|
|finish.loads|3.9521|3.2657|2.8378|1.393×|1.151×|
|finish|6.4402|5.7520|5.2839|1.219×|1.089×|
|Instrumented frame|54.3620|55.3314|53.0034|1.026×|1.044×|

Fused load savings vs fleetloads are 0.428 ms/frame, consistent with the standalone 0.436 ms/frame saving. The 2.328 ms instrumented frame difference is far larger and cannot be attributed to the kernel. The first clean comparison with fleetloads flipped sign, so repeat the clean triplet in reverse order.

## Clean frames and controls

Release, normal pool with ten configured workers, 600 frames per entry, four steps per frame, no warmup. B first ran fleetloads, candidate, stock. After the F A G stock/candidate pairs B ran stock, candidate, fleetloads.

|ms/frame|Stock|Fleetloads|Candidate|Endpoint hash|
|---|---:|---:|---:|---|
|B first|54.5787|53.5834|54.6772|40f3cfec834b4a0b|
|B reverse|56.1783|55.0908|53.1267|40f3cfec834b4a0b|
|B mean|55.3785|54.3371|53.9019|40f3cfec834b4a0b|
|F|62.4058| |59.3843|3bf8cced18c52184|
|A|4.2098| |4.1518|a1ed42e8c80d0281|
|G|12.1193| |12.2493|dc174745da6730e9|

Zero integration, failed solve or unconverged solve faults. G recorded 10582 unsettled contacts in both runs, the separate fourth counter excluded by kn-stress/src/bench.rs lines 194 and 214. All other fourth counters zero. B clean means 1.027× over stock, 1.008× over fleetloads. The 0.435 ms incremental mean is close to the load saving but changed from a 1.094 ms loss to a 1.964 ms gain. Neither two pairs nor the single control pairs establish a robust frame speedup. G was 1.07% slower in one pair. Its edit frequency makes global plan rebuilds a concern, but these runs do not isolate the cause.

## Next independent 5× target

Target the incremental cost of weld writeback, 0.364 to at most 0.073 ms/frame. The existing fleetloads parallel joint loop already visits all 26500 slots including 11080 welded slots it skips. Invert the plan once per edit into a joint-indexed map to (plan tree, ordered output position). Let each disjoint joint task pull its load directly during that loop, retaining ordered per-tree output and no write for sleeping or missing output. Check uniqueness before enabling, retaining serial order on duplicates. Keep all load writes complete before break_members reads them in joint order. Measure the extra loop cost against the same loop skipping welded slots, charging all map builds and any cache traffic. Also check the full readout, since deleting a separately timed loop alone proves nothing. Repeat the ordered differential test and measure frequent edits, especially G. Even a perfect writeback saves under 0.7% of a B frame.

## Verification and reproduction

Copied release library tests across 20 core/stress crates passed 320, failed 0, four existing ignores (#43, #59, #90 and circuit reducer). One doctest passed across 20 suites. See tests.log, docs.log and differential.log. No app or Bevy targets.

In a fresh standalone archive of ec9402e copy the root shell and Python scripts, executable guard, clean.rs, study.rs, edits.rs, welded.new and loads.patch from this spike. Run bash reproduce.sh with the normal invoking HOME. The inherited harness is adapted from fleetloads. start.sh saves originals and profiles stock. middle.sh builds the detail and split baselines and applies loads.patch. lastbuild.sh generates the candidate, both patches and the clean, instrumented and split binaries. check.sh applies both routes against stock copies and compares the files bytewise and checks reverse application. diffcheck.sh temporarily injects the stock reference then restores sources. timings.sh and reverse.sh run pairs. tests.sh runs copied tests. trace.sh and verify.py require exact per-step agreement. Run python3 stats.py prof*.time detail.time for subdivisions. Each expensive command uses guard for sequential nice 10 execution, two Cargo jobs, local target, offline locked builds, silent scratch HOME and one-minute load under six with 60 s retries. No independent compiler peak measurement.

For evaluation only, use git apply --check adopt.patch and git apply adopt.patch against stock, or increment.patch against the included fleetloads version. Both contain the additional test. No fleetgrid patch is needed. No repository edits, commits or pushes.

## Final replay and adoption decision

All four B traces were byte-identical over all 1200 steps, with the SHA-256 listed above. Final full-state digest d3449c7b836ba4f9, detection c646419af7d94c25 and load 268b4077a4eeb392. One substep throughout. No multi-split claim. F A G checks cover endpoints only. Maximum recorded benchmark/replay process footprint 309347024 bytes. Local target 473 MiB. See verified.txt.

**Do not adopt for the 5× objective.** The topology plan, reusable storage and shared transforms passed exactness checks and saved about 0.43 ms/frame over fleetloads in readout. Slower scatter, whole-world invalidation and variability in the clean comparisons make the incremental case weak. Keep as an experimental patch. Profile rebuild frequency and cost under frequent edits and repeat interleaved clean comparisons on the integration base before any adoption.
