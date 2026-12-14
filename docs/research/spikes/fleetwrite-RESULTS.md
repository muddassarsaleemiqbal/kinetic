# Fleet writeback and ancestry at ec9402e

**B ancestry 8.53× over fleetgrid, 7.54× over stock. Broad 1.15× over fleetgrid. Clean frame means 1.015× over fleetgrid and 1.076× over stock. All replay and test gates passed. Recommend integration review of the ancestry increment.**

Standalone archive. First measure stock readout and the fleetweld parallel joint pass plus separate writeback under the actual fused schedule. Use 1% of B frame time as the materiality threshold for the *maximum* possible saving. Below this, follow the requested switch to the fleetgrid ancestry exclusion target. The two patch families are independent.

## Writeback profile and switch

Release B, normal 10-worker configuration, 600 frames, 2400 steps, scale and seed one, no warmup. Stock transmission 0.5534, joint collection 1.2867, ordered copy 0.3541, recovery and flatten 1.6046, scatter **including couplings** 0.2944 ms/frame. Stock loads 4.2427 including the diagnostic write, finish 6.7814, instrumented frame 56.4218. 11080 recovered welds per step among 26500 joints. Fleetweld with its production fused schedule took 1.3852 for gathering, rebuilding, transmitting and recovering, 1.1106 for parallel joints including the join, 0.3405 for serial weld scatter alone and 2.8371 total through couplings. Instrumented frame 53.0968. Both endpoint hashes 40f3cfec834b4a0b, faults all zero. See profile.py and write.sh.

Removing scatter for free would save 0.64% of that frame. A 5× writeback would save 0.2724 ms before any staging or synchronization costs. Switch to ancestry as requested. No fused writeback implementation or measured speedup claimed. Revert weld.patch for all subsequent runs. The prior for ancestry is grid.patch, the combined fleetgrid implementation including fleetpairs. Measure the full ordered retain, including any cache setup, and broad_phase independently from clean frames.

## Validation plan

The fleetweld study harness records a line after every B step with step number, FNV-1a of poses, velocities, serialized World and DC/AC states in stress hash order, split count, detection_print and a separate digest of exposed joint force and moment components and coupling loads using f64 bits. The explicit digest covers live joints. The structural candidate changes no load implementation. Compare all 1200 lines at both widths against stock one worker. The candidate audit also compares every ordered pre-weld result with Broad::pairs and every final list with the original walk. These assertions are separate from clean timings. See study.rs, instrument.sh, audit.sh and kn-stress/src/{hash,stage}.rs. In test builds, compare each full filter to the walk and enumerate all ordered body pairs including removed bodies before and after edits to a hinged composite. Exercise the existing active schedule vs full search tests. No change to active_edges or the sparse schedule.

Both stock traces compared byte for byte over all 1200 steps. SHA-256 1e7a8e9d09047f6710a18c7bf5c645fa70718fdec09ee9eab2e5925b8e45f5d7.

## Ancestry baselines and design

B10 2400 calls. Stock 0.18542 ms/frame for the walk and retain within 4.80174 broad. Fleetgrid 0.20976 within 1.69447. Both retained 6577469 of 6581784 candidates, one edit epoch. 5× thresholds 0.03708 and 0.04195 ms respectively. G10 fleetgrid had 2223 epochs in 2400 calls, including 2195 lasting one call. The walk cost 0.05087 within 0.88949 broad.

Use the original walk for the first search after each change of World::edits. Clear labels at that point. Build on the next nonempty full search in the same epoch. Trees store links in parent order. A fixed child of another link takes its parent's label, other links use their unique body ID, and riders inherit their link's label. The representative is one-to-one with the old (tree, ancestor link) among valid links. usize::MAX denotes no link, never excludes two missing labels. Retain in the existing order. No worker staging, extra join or scatter. The kernel interval includes invalidation, walk fallback, allocation, construction, temporary destruction and retain. Broad includes refresh, grid, filtering and exclusion up to return, before printing. No edit to forces, solver ordering, sleeping, mass, member breaks or sparse edge refresh. Source basis in kn-physics/src/world/{detect,state,active,composite,topology,api,edit,reload}.rs. Merge and explosion bump edits as do graft, break and removal. A quiet mass change does not change a body's place. A clone retains both labels and epoch.

## Kernel result

|600 frames, ms/frame|Stock|Fleetgrid|Grid plus ancestry|vs stock|vs grid|
|---|---:|---:|---:|---:|---:|
|B exclusion|0.18542|0.20976|0.02459|7.54×|8.53×|
|B broad|4.80174|1.69447|1.46896|3.27×|1.15×|
|G exclusion| |0.05087|0.05402| |0.94×|
|G broad| |0.88949|0.90817| |0.98×|

B first fallback 41.333 µs, second call including construction and retain 208.917 µs, 2398 later calls averaged 6.049 µs. All included. 0.18517 ms/frame incremental saving in exclusion, 0.22550 in broad. The remaining difference is not attributed to the cache. Most stock-to-candidate broad savings belong to fleetgrid. G shows a 0.00316 ms kernel loss and 0.01867 ms broad loss. A second search after an edit can build an expensive table just before another edit. See kernel.py and ks, kg, kn logs.

Both patch routes rebuilt byte-identical files and passed reverse checks. The replay build alone adds a public study accessor that warns for missing documentation. Clean builds and distributed patches omit it.

## First clean B triplet

Stock 54.1254, grid 52.9167, new 51.5929 ms/frame. The 1.3239 ms apparent gain over grid exceeds the entire original exclusion cost. Wait for the reverse order. Clean network wall alone took 6.3762, 6.6377, 6.3863 ms/frame.

## Next distinct 5× experiment

Target hydraulic component Newton work across solve and commit. B spends about 6.4 ms/frame in networks even with the candidate, over 30 times the old exclusion cost. In ../fleetstep/prof-b10.log the nested Newton worker times sum to 23.560 + 21.290 out of 26.994 + 31.314 worker-ms/frame. Those are historical instrumented worker sums, not wall savings. ../fleetreuse/RESULTS.md reports 1757633 iterations in 79-unknown components. Inspect kn-stress/src/stage.rs, kn-net-core/src/network.rs, network/{component,newton,latency}.rs and kn-sparse/src/lu.rs. First split matrix stamping, numeric refactor misses, substitution and convergence checks by size and by time before/after controls diverge. Count bit-identical Jacobians with matching symbolic order across components after existing local factor reuse, independent of the RHS. If duplicates dominate refactor time, share immutable factors across those exact matches, checking every value after hashing. Retain per-component RHS, iteration, pivot, fallback, store and commit order. Charge comparisons, barriers and copies. Avoid whole-network equivalence assumptions (../inet/RESULTS.md). Require 5× including misses on the selected numeric kernel, then measure enclosing networks and frame. Drop the idea if even free hits cannot reach that threshold.

## Clean controls

Each row ran candidate, grid, stock. Ten configured workers following the unmodified world/pool.rs policy. One 600-frame pass per variant.

|ms/frame|Stock|Fleetgrid|Grid plus ancestry|Endpoint|
|---|---:|---:|---:|---|
|F|59.9766|58.5551|56.5570|3bf8cced18c52184|
|A|4.2220|4.2521|4.2182|a1ed42e8c80d0281|
|G|13.7315|12.8674|11.9901|dc174745da6730e9|

All three gate counters zero in every control. G had 10582 unsettled contacts in all builds, the fourth counter outside the gate in kn-stress/src/bench.rs. Others zero. Controls check endpoints only. No causal claim for the apparent F or G savings. G actually got slightly slower in the isolated exclusion and broad timings.

## Paired whole frames and differential tests

|B10 ms/frame|Stock|Fleetgrid|Grid plus ancestry|
|---|---:|---:|---:|
|First|54.1254|52.9167|51.5929|
|Reverse|56.2355|51.1349|50.9275|
|Mean|55.1805|52.0258|51.2602|

Zero faults, all six endpoints 40f3cfec834b4a0b. Whole-frame means 1.0765× vs stock and 1.0149× vs fleetgrid. Reverse-order incremental saving 0.2074 ms is consistent with the isolated exclusion gain. Mean 0.7656 ms over grid and first triplet are too large to credit to ancestry. Two pairs cannot establish the true frame gain. A 5× stock frame requires 11.0361 ms. Even the combined patch remains over 40 ms above that.

Release focused differential checks 59 passed, 0 failed, two existing ignores. Includes the all-pairs edit test and existing sparse/full lockstep, break, sleep, wake, composite, mass, removal and contact cases. See differential.log. Performance builds omit all oracle comparisons.

## Reproduction

In a fresh standalone archive of ec9402e overlay this directory's root *.sh, *.py, executable guard, clean.rs, study.rs, ancestry.rs, edits.rs, weld.patch and grid.patch. Run bash reproduce.sh from that root with normal shell HOME. Use python3 stats.py prof-b10.time weld-b10.time and python3 kernel.py k?-*.time for the subdivisions. start.sh saves the stock files, write.sh temporarily applies the fleetweld patch and restores stock, before.sh saves fleetgrid, make.py generates the candidate and patches, check.sh verifies both routes. The scripts instrument temporary builds and restore clean sources. See verify.py for endpoint, counter, count-sequence, test and replay checks. Normal pool, nice 10, offline locked release Cargo, two jobs, local target, silent scratch HOME, one heavy command at a time. guard checks one-minute load below six before launches with 60-second retries. No app or Bevy target. No independent compiler peak measurement.

20 release library suites passed 325, failed zero, four existing ignores (issues 43, 59, 90 and circuit reducer). One doctest passed across 20 suites. See tests.log and docs.log.

The one-worker candidate matched stock for 1200 steps. The machine restarted during the ten-worker replay. Interrupted output retained separately (720 lines). Discard that attempt for acceptance and rerun all 1200 steps from the start.

## Final verification and decision

The fresh ten-worker rerun passed. All four complete B traces are byte-identical at every step through 1200, SHA-256 as above. Final state d3449c7b836ba4f9, detection c646419af7d94c25, explicit loads 268b4077a4eeb392. Each candidate audit matched the full filter and original ordered walk 1200 times, 3111317 retained pairs per width. All steps had one substep, so no multi-split evidence. All timing builds had matching endpoints and zero gate faults. Per-call input and output counts and edit epochs matched for B and G. See verified.txt. Maximum logged benchmark/replay footprint 317391568 bytes. Local target 556 MiB.

**Recommend the ancestry increment for integration review on fleetgrid.** It clears the 5× exclusion target including setup and saves about 0.185 ms/frame on B. No 5× broad or frame claim. Before wider rollout, benchmark rapid alternating edits and sparse large worlds with very few pairs. A full table for just one reuse may cost more than walking. Consider a reuse threshold if those workloads regress. Apply increment.patch after the supplied grid.patch, or adopt.patch alone to stock ec9402e, first checking with git apply --check. Both routes passed check.sh again after restart. No weld.patch dependency. Repeat the differential checks and controls after rebasing. No repository or other spike edits, worktrees, commits or pushes.
