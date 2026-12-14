# Combined fleet at ec9402e

**20–30× missed.** The measured four-patch result was 1.197×. All exactness checks passed. Reject the structural-zero proposal because the live block and factor work was dense.

Standalone archive. Cold seed and scale one, 600 frames, normal pool at ten. Outer clock around Scene::step as in activeplan. Stock and four together in both orders. No sum of isolated gains.

B first pair, stock → combined 60.3991 → 48.4014 ms/frame (1.2479×). Equal status and diagnostics. [0, 0, 0, 0], loop_gap: 0.0009348191724628314, folds: [17, 0, 0], hash: "40f3cfec834b4a0b"

B reverse pair, stock → combined 57.1513 → 49.7942 ms/frame (1.1477×). Equal status and diagnostics. [0, 0, 0, 0], loop_gap: 0.0009348191724628314, folds: [17, 0, 0], hash: "40f3cfec834b4a0b"

**B measured mean 58.7752 → 49.0978 ms (1.1971×), saving 9.6774 ms.** Same direction in both orders, appreciable host variation. 20× and 30× require 2.939 and 1.959 ms on this stock mean. Another 46.159 or 47.139 ms must disappear. No attribution of the difference to individual patches.

Applied fleetreuse, fleetwrite (already contains grid and pairs), fleetrank and fleetloads in that order on copies of the original files. Both changes to world/api.rs and state.rs applied without conflict. Generated a single unified diff over 12 unique files. Forward and reverse checks and byte equality against the staged four passed. No fleetweld or activeplan optimization included.

F first pair, stock → combined 66.0339 → 56.6463 ms/frame (1.1657×). Equal status and diagnostics. [0, 0, 0, 0], loop_gap: 0.0009348191724628314, folds: [17, 0, 0], hash: "3bf8cced18c52184"

A first pair, stock → combined 4.4202 → 4.0479 ms/frame (1.0920×). Equal status and diagnostics. [0, 0, 0, 0], loop_gap: 0.00044100051964311823, folds: [0, 0, 0], hash: "a1ed42e8c80d0281"

G first pair, stock → combined 12.4721 → 12.4454 ms/frame (1.0021×). Equal status and diagnostics. [0, 0, 0, 10582], loop_gap: 0.0, folds: [0, 0, 0], hash: "dc174745da6730e9"

F ran stock first, A combined first, G stock first. One pair each. G's fourth counter is unsettled contacts, excluded from the three failure counters by kn-stress/src/bench.rs::verdict. All ten runs completed 2400 steps with zero integration, failed solve and unconverged counts. Stock pool selection with RAYON_NUM_THREADS=10. Only the outer timer in bench.rs changed for primary timing. It covers every call including dispatch. Construction and final hash excluded. See outer.sh, clean.rs, pair.py and *.time.

## Structural zero screening

Separate combined B1 diagnostic, full 600 frames. Based on kn-constraint block/path.rs::respond (Featherstone 2008 §§7.3, 10.2), kn-articulation kinematics.rs::subspace and dynamics.rs::reduce, kn-body spatial.rs, block/reduce.rs::new and dense.rs::pivots (Golub and Van Loan §§3.2.11, 4.2.8). No numerical result or pivot is supplied by the shadow.

shadow.rs propagates six support bits for spatial quantities. A set bit means potentially live. Every body input is arbitrary, every joint input may excite its joint. Addition takes union. The shift cross product at each coordinate takes the other two coordinates with live offsets. Slider motion has zero angular part, hinge and ball may span all six components, fixed motion adds none. A live joint can excite a dense articulated force and a live force can excite a dense free root. Outward parent support includes shifts even on quiet branches. Row reads take any reachable input, union over trees and preserve support on copied columns. This deliberately forgoes accidental geometric and cancellation zeros. Counter checks compare predicted zeros to live magnitudes.

probe.py also counts exact zeros in the real assembled A, Schur matrix, Schur dot products and trailing LDL updates. A second optimistic mask gives every exact lower-triangle input zero for free, follows the actual symmetric pivot swaps, unions fill from the two column supports and stops with the live rank test. This is an opportunity estimate, not proof for subsequent steps. Each update also tests actual zero operands and whether skipping would change the result bits. No zero shortcut is executed. Census atomics, extra storage and comparisons make its elapsed time unsuitable for measuring a candidate.

### Reject after census

|Combined B1 over 2400 steps|Total|Shadow zero|Observed zero|
|---|---:|---:|---:|
|Dirty inward force components|357408000|13248000|54914417|
|Free root response components|56448000|0|20 (all negative zero)|
|Other outward velocity components|1161216000|0|6|
|A entries in 576000 blocks|389232000|0|0|
|Schur dot products, scalar multiplies|1236384000|—|0 with a zero operand|
|Schur entries|85536000|—|0|
|Factor lower inputs|218520824|0 seeded|0|
|Trailing updates|1585944136|0|0 with a zero operand|

See shadow.log counters 0–11 (total, structural, observed, negative zero in each group), 12–15 (outward nonroot, fixed, slider, ball), 16–19 (A), 20–23 (Schur products and entries), 24–29 (updates, shadow skips, actual skips, changed bits on zero skip, nonfinite operands, false skips), 30–31 (support violations and sampled nonfinite values), 32–34 (blocks, zero lower inputs, lower inputs). No violations or sampled nonfinites. Same B endpoint and diagnostics.

There is no matrix payload to omit, even with perfect foreknowledge. A alone has 3113856000 cumulative bytes of f64 slots, none elidable by zero sparsity. A one-bit support map would cost 48654000 cumulative bytes before sign bits or mask reads, and a one-bit map for lower inputs another 27315103. A dynamic lower scan would test 218520824 values to find nothing. A check per update would need 1585944136 decisions with zero hits. Counts are logical storage/work, not measured DRAM traffic or CPU instructions. Inward guaranteed zeros are only 3.71% and include initialized force slots on joint sources. Even removing all their storage would save at most 105984000 logical bytes there. No implication that a whole vector or instruction can be dropped.

Local structural constants still exist, e.g. the three zero angular coefficients of 34560000 slider visits and fixed axes of 60912000 ball visits. These do not make the outward result sparse. A slider's three zero products still depend on q for their sign. For finite q, -0 + (+0) can differ from -0. For infinite q even 0 × q is invalid. A general implementation would need sign reconstruction or the original operations, live finiteness guards including intermediates and original fallback before changing any state, retaining pivot order, tie rules and every live coefficient. Zero observed sign changes inside LDL are vacuous since no product qualified. The 20 real negative root zeros preclude treating all observed zeros as positive. **No incremental implementation or speedup claimed.** Reject propagation through to blocks and factors before code generation. This screen does not rule out isolated joint arithmetic improvements.

## Remaining cost and ceiling

The combined profile (profplan-b-10.log) took 51.481 ms/frame on the standard split clock. The mutex timers perturb performance. Nested block wall intervals summed over workers overlap. At 24.665 worker-ms for matrix construction including 9.165 factor, and 15.492 worker-ms for dense visits, those numbers cannot be subtracted from frame time. Actual enclosing wall phases prepare + biased + project + relax cost 3.773 + 3.802 + 2.428 + 3.285 = 13.287 ms. Deleting all four for free leaves 38.194 ms or only 1.35× over combined under fixed other costs. Real zero propagation has effectively no opportunity in the matrices. Other substep costs include free motion 7.497, islands 2.301, rows 1.198 and momenta 1.802. Outside substeps, networks 7.377 (Newton solve plus commit 45.094 worker-ms), finish 5.841 including loads 3.341, sleep 2.128, broad 1.488, plan 1.329, loops 1.291. Eliminating all 27.741 ms of substeps and all networks still leaves 16.363 ms, just 3.15× even with that unrealistic assumption. These are conditional bounds on the profile, not hardware limits or measured improvements.

Both awake censuses and all four 240-step adversarial traces agree.

Separate feature profiles, B10 600 frames, ms/frame. Use the clean outer pairs for the decision.

|Region|Stock|Combined|
|---|---:|---:|
|Frame (split clock)|62.387|51.481|
|Broad|5.152|1.488|
|Loops|4.886|1.291|
|Substeps|29.738|27.741|
|Free|7.834|7.497|
|Prepare|4.195|3.773|
|Biased|4.209|3.802|
|Project|2.549|2.428|
|Relax|3.706|3.285|
|Finish|6.891|5.841|
|Loads within finish|4.250|3.341|
|Networks|7.675|7.377|

## Validation

Both builds reported (4900, 4900) awake min/max over every one of 2400 B steps at width ten. The edit harness on A seed 7 compares stage hash, detection and joint load bits on every step across both widths and builds, 12 cycles adding a hinged chain with a loop, changing mass, applying force, extending hydraulics with aliases and a reference, removing middle then ends. No faults. See adversary.rs and edit*.log.

tests.sh ran the 20 copied core and stress library suites in release. 328 passed and 4 existing ignores (43, 59, 90 and circuit reducer), zero failures. One doctest passed. Includes the all-pairs welded ancestry oracle around composite edits, deferred grid and eligibility changes without motion, grouped sleep/wake, moving cell contacts, cycle skipping vs all iterations, rank, zero-rank and nonfinite cases. See tests.log and docs.log.

B replay uses activeplan's study.rs and prepare.py in separate builds. Per-step FNV-1a over raw poses, velocities, World::write_state and DC/AC Network::write_state in stress order, world split count, detection_print, separate ordered body loads including application points, rope span tensions, live joint forces and moments, coupling loads, and separate DC/AC network hash. No extra accessor in adopt.patch. Hash equality has collision limits and does not cover unobserved scratch. Stock traces are generated here from the archive.

All four complete 1200-step traces compared byte for byte, SHA-256 2c3cbeaac3dae74497c1708035ceabf751270cbcdb9e5c21e913de07b46a4c0a. Step 1200 state d3449c7b836ba4f9, detection c646419af7d94c25, loads 21e459f8fc50128c, networks b4ebfd62c30ce80b. All steps had one substep, so multi-split behavior remains unverified. The 2400-step timings check endpoints and diagnostics only. The four edit traces had SHA-256 e1f75b019e5539cf7b3e1a3d53f4cf828a483692676ebb7f4c619df03a592ee9. Peak recorded run RSS 326270976 bytes. See verified.txt. Reverse patch check and byte comparison of all 12 files passed again after removing instrumentation.

The clean B process counters averaged 363.17 → 320.41 CPU ms and 2.688 → 2.365 billion retired instructions per frame (12.0% fewer instructions). These include setup, final hashing and pool overhead. The 20× time budget would require 805 billion instructions/s at the combined count, versus about 48 billion/s if normalized by the measured combined frame time. This illustrative ratio includes overhead and is not a peak-throughput measurement.

## Next experiment and adoption limits

First test a persistent dense representation spanning multiple phases, with independent response columns contiguous across lanes. This differs from pairing whole machines for RK (fleetsimd) and from caching responses (fleetreuse). Start with the 389 million nonzero A entries. Tile columns with the same span, advance inward and outward in link order, keeping distinct dirty masks and spatial values per column, then write directly into contiguous block tiles. Respect the current copied-column dependency and ordered tree sums. Reuse storage for the subsequent Schur and trailing updates with a scalar live pivot search, keeping the original arithmetic sequence per element. Measure packing, masked tails, pivots, invalidation and final scatter. Stop if end-to-end preparation and sweeps fail to improve. No transposed reduction order, reassociation, fused rounding changes or cross-frame numerical reuse.

For 20×, screen hardware throughput and memory cost before extending that representation to the entire step. A credible attempt would need a resident, high-throughput f64 backend across free motion, block solves, network stamping, collision, sleep and readout together. Require exact f64 semantics, live split and convergence decisions, ordered loads and fallback on any unsupported operation. Benchmark host synchronization and output traffic first. No demonstrated path to 20–30× on this CPU. Neither a solver-only rewrite nor further scheduling alone has supporting evidence.

Review the combined patch only as a modest improvement. Recheck every structural mutator against World.edits for loop paths and ancestry, retained memory on long paths and large sparse worlds, rapid edits, deferred grid updates and eligibility changes. Stiffness still reads live drives, sleep and poses. Rank cycle history is call-local and bounded, with the original cap and pivot tests. Check small-block regressions and edit-heavy cases. Load recovery uses live per-tree storage and ordered scatter, with no elided readouts. Controls are single endpoint pairs. The edit test does not establish exhaustiveness for other topology, fracture or sleep sequences.

## Reproduce

On a fresh standalone ec9402e archive apply adopt.patch once with git apply --check and git apply. Do not stack it with its four inputs. For the study instead start from untouched stock and overlay the root *.sh, *.py, *.rs, *.patch and executable guard from this spike, then run bash reproduce.sh from the archive root with ordinary login HOME. The recipe stages the original patches for comparison. plan in logs means the four together. The outer clock, profile feature, shadow hooks, awake checks, replay and edit harnesses are separate from the adoption patch. guard runs sequentially at nice 10 with two Cargo jobs, local target and scratch HOME, silent, locked offline release, no app or Bevy, waiting 60 seconds between one-minute load checks when at or above six. No independent compiler peak measurement.
