# Active plans at ec9402e

**Do not adopt for this target.** Full active B averaged 60.545 → 52.218 ms (1.159×). New work over the previous loop plan averaged only 0.795 ms. All four 1200-step B traces were identical. See the complete-step section for the paired runs.

Standalone git archive. B 55 ms → 2.75 or 1.83 ms. No sleeping shortcut. worlddelta stock B reported 4900 awake links of 4900. Seed and scale one, normal pool policy, cold 600 frames per timing. Measure whole frames and nested phases separately. Keep all numerical work live per machine.

## Screening before implementation

Same-revision fleetreuse measured 149.858 ms B1, 153.13 CPU ms including overhead, B10 55.798 and 360.23 CPU ms (spin, setup and scheduling included). Assuming the one-worker throughput, even ten equal cores with perfect overlap need 14.99 ms. Need to remove 81.6% or 87.8% of B1 work even there. At six equivalent cores the estimate is 24.98 ms. Scheduled occupancy near six in fleetstep is not a measurement of six full-speed cores. These are estimates, not hardware lower bounds. At ten workers the actual dependency chain includes global plan → loop stiffness → split → free → prepare → biased → relax → projection → momentum → finish. In fleetstep the serial plan and loops alone were 1.331 + 4.622 ms, and a single tree has four sequential RK stages plus final evaluation, each with outward, reverse and outward passes along its longest path. Network commit also depends on solved velocities. No critical path timer required to reject scheduling alone under the work estimate.

fleetsimd measured B1 free 26.06 ms, prepare plus biased/relax/project 41.44, momentum 6.63, but pairing inertia and acceleration was neutral. fleetreuse saw 95% repeated response layouts across machines yet only 52 identical matrices in 672000. fleethydro measured 30.39 worker-ms of nonlinear stamping vs 6.28 LU at ten workers. Target fusion across RK, kinematics and ABA and a packed stamp program, then include the previous compiled loop support (fleetreuse/adopt.patch) as the larger serial lever. Even deleting all substeps, networks and loops from fleetstep leaves 60.004 − 28.528 − 7.423 − 4.622 = 19.431 ms at unchanged other costs. This is a work-reduction experiment with no credible 20× forecast.

## Implementation

* Tree code follows kn-articulation dynamics/branches.rs, kinematics.rs, rk4.rs and dynamics.rs (Featherstone 2008 table 7.1 and the existing RKMK correction). Each integration compiles inverse child transforms and held-force ranges into a private vector with rate and parent rotation scratch. Replay updates coordinates, FK, subspace, parent orientation and velocity in a single parent-first traversal. Stage zero keeps actual poses. No trajectory reuse across stages. Ball joints skip the overwritten D and one-axis joints set the sole nontrivial entry. Conditioning, root inversion and adaptive stepping are unchanged.
* Constraint path instructions borrow the current articulated factors and resolve parent slots and shifts once per assembly. Their lifetime ends before state changes. Each active-set pivot sequence gets a fresh ordered list of free rows and bound terms. Gather the lower triangle straight into the factor, also for reduced projection. Retain the original symmetric pivots and null-space projection (kn-constraint dense.rs and block/reduce.rs). No approximate rank or frozen active set.
* Component construction compiles a sequential nonlinear program with 16-bit terminal and LU offsets. stamp.py generates straight-line gathers and scatters for 1, 2, 3, 4 and 6 terminals. Use each live element's eval and limiting mode. Reference, limiting, oversized and uncommon stamps retain generic paths. Read the accumulated LU diagonal before adding shunts instead of summing it twice. All terminal aliases contribute in order (kn-net-core element.rs, network/component.rs, kn-sparse lu.rs). Network node/element edits invalidate the component along with symbolic LU. No scene predicates. These plans run independently across the existing machine tasks without SIMD or a new scheduler.
* Included fleetreuse/loop support, keyed by World.edits, with live geometry, sleep and drives. Compilation and all transient allocation remain in the normal path. Test repeated edit invalidation separately on A with an additional three-link loop, force/mass changes, body deletion and network extension including aliased and reference terminals.

Clean bench uses kn-stress bench::measure. Separate profile builds use existing profile features. Replay follows kn-stress hash.rs and examples/audit.rs with body loads, joint force/moment, coupling load and rope tension plus separate detection and network digests and split count. Only replay builds expose a study accessor. Initial interrupted or partial files are replaced by fresh runs starting at step one.

Stock B1 replay completed all 1200 steps, final state d3449c7b836ba4f9, detection c646419af7d94c25, expanded load digest 21e459f8fc50128c and networks b4ebfd62c30ce80b. The larger load stream changes the trace digest relative to fleethydro.

Two timing definitions. Standard frame_ms sums Stage::Split, as in the earlier fleet numbers. Its multi-network timers start inside wide closures and can omit dispatch. For the primary comparison outer.sh times the whole Scene::step externally instead, retaining every other bench check, first frame and phase counter. The only instrumentation is a timer pair per step, no change to physics. Also build a loop-only control to separate the combined new work from earlier gains. Exclude scene construction and audit hash from frame time, report build and first frame separately.

Stock at widths one and ten matched byte for byte across 1200 records. Stock replay wall 356.94 s and 332.84 s including audit overhead.

## Stock measurements

Standard cold 600 frames, ten workers. B 56.099 ms, first 71.704, 356.87 process CPU ms/frame including startup, 5.98 scheduled cores. F 61.182, A 4.231. All four fault counters zero. Profile B 60.313, loops 4.685, free 7.579, prepare 4.044, biased 4.112, relax 3.652, project 2.472, momentum 1.836, network 7.477. Work outside those intervals alone is about 24 ms. See profstock-b-10.log for overlapping worker sums.

## Adversarial edits

adversary.rs runs 12 cycles on A seed 7. Every cycle adds three bodies with hinges and an asserted ball loop, changes tip mass and applies force, extends live oil with hose, volume, alias and reference orifices, removes the middle link and later the ends. All 240 lines match on stock/plan × 1/10 (SHA-256 e1f75b019e5539cf7b3e1a3d53f4cf828a483692676ebb7f4c619df03a592ee9). Zero integration or solve faults. Scene.step mean ms on 180 ordinary and 60 edited steps from edit*.time. At 1 worker ordinary 1.481 → 1.322, edited 1.589 → 1.483. At 10 ordinary 1.187 → 1.229, edited 1.349 → 1.435. Includes recompilation within step, excludes the edit API calls and hash. Mixed events and changed state prevent attribution to compilation alone. One run per case.

After building the measurement binaries the unused row binding in the linear scatter was changed to a wildcard for the copied tests and final patch. No arithmetic changed.

## Standard bench and profile

600 frames each, 2400 steps for B. Stock → plan in ms. B first pair 56.099 → 48.223, reverse 55.968 → 50.061, mean 56.033 → 49.142 (1.140×). Network 6.587 → 5.976. Process CPU ms per frame 355.73 → 337.93 and retired instructions 2.689 → 2.552 billion (approximately 5.1% fewer). A 4.231 → 4.290, F 61.182 → 56.635. Includes start-up within the first frame. Endpoint hashes agree, zero faults. Timings vary with host load.

|B10 profile ms per frame|Stock|Plan|
|---|---:|---:|
|Frame|60.313|55.023|
|Loop design|4.685|1.250|
|Free|7.579|7.126|
|Prepare|4.044|3.939|
|Biased|4.112|4.119|
|Relax|3.652|3.705|
|Project|2.472|2.409|
|Momenta|1.836|1.778|
|Networks|7.477|7.009|
|Broad|4.990|4.887|
|Finish|6.556|6.419|
|Sleep|2.066|1.985|

Worker interval sums overlap and include descheduling. Block matrix 26.738 → 26.399, factor subset 11.149 → 11.061, dense 20.601 → 19.938. Newton solve + commit 44.666 → 41.213. No convincing gain for the sweeps. Loop path compilation dominates the profiled wall gain. Even zero cost for free motion and networks would leave 40.89 profiled ms. Mutex-based profile counters perturb wall time. See prof{stock,plan}-b-10.log.

E hydraulic control 1.667 → 1.486 ms standard (1.122×), networks 1.135 → 1.001 ms, same endpoint 319942980ed32673 and no faults. First outer B comparison 60.052 stock, 50.269 loop-only and 49.330 complete. First stock run had considerably higher wall time than the standard stock pair. Both orders are reported below.

## Complete steps (primary)

Outer elapsed around every Scene::step. Cold 600-frame runs at 10 workers, first B stock → loop → all, reverse B all → loop → stock, with F and A between. See outer*.log and outer*.time. Ratios use means.

|Scene/build|First ms|Reverse ms|Mean ms|Speed vs stock|
|---|---:|---:|---:|---:|
|B stock|60.052|61.038|60.545|1|
|B earlier loop plan only|50.269|55.759|53.014|1.142×|
|B all|49.330|55.107|52.218|1.159×|
|F stock|61.491| |61.491|1|
|F all|56.713| |56.713|1.084×|
|A stock|4.246| |4.246|1|
|A all|4.126| |4.126|1.029×|

B new work beyond loop reuse saves 0.939 and 0.652 ms, mean 0.795 (1.015× over loops). Retired instructions per frame, billions, 2.691 stock → 2.649 loops → 2.556 all. Process CPU ms 361.12 → 349.94 → 343.60. Numbers include startup and final hashing in process counters only. Shared host, two pairs, large shifts even within a build. Do not attribute the whole 8.33 ms difference to code or the stock variation to dispatch. No demonstrated large effect. Standard and outer A disagree on direction. B build times 872/887 stock and 874/867 all, first frame 76.48/71.86 stock and 66.90/59.44 all. Zero faults, same final hash, same loop gap and same 17 recovered short steps on B and F. A and E had no short steps.

**Reject for 20–30×.** Even the fastest full B run (49.33 ms) is 17.94× the 2.75 ms budget. The mean needs a further 49.47 or 50.39 ms removed. This combination already pivots from local kernel tuning to multiple phases and the strongest previous serial support plan. Even free tree, constraint and network solves leave unrelated serial and memory traffic above budget. Additional local tuning cannot bridge this gap at measured costs.

## Tests and reproduction

Copied 20-package release suite, 319 library tests passed and four existing ignores, one doctest passed. See tests.sh, tests.log, docs.log. The 11-file adopt.patch passes forward check on original archived sources and reverse check on the candidate. No apply required outside this directory. For an isolated rerun, extract a fresh ec9402e archive and overlay guard (executable), *.sh, prepare.py, verify.py, loop.patch, adopt.patch, clean.rs, study.rs, adversary.rs and awake.rs from here. Run bash reproduce.sh from normal login HOME. The combined patch already includes loop.patch. Never apply both to the same baseline. Scripts use the latter only for the isolated loop-only build and reverse it. Primary timing uses outer.sh, which restores bench.rs on exit. For just the candidate, apply adopt.patch once to stock. No app or Bevy. Offline locked release builds with two jobs, local target and scratch HOME, nice 10 and KINETIC_SILENT=1. Check 1-minute load below six before each build and run, retry after 60 seconds. No parallel heavy commands.

## Next distinct experiment

Test exact specialization of *structural zeros across the complete computation*, starting with the 576000 live block matrices and their 1151997 dense visits. Track which components of each articulated vector and matrix are provably zero by construction, through shifts, joint projection, Schur updates and the active factorization. Generate code only for provable patterns and preserve every remaining operation in reference order. Signed zero is observable. Even 0 × finite has a sign, addition can change a zero sign, and nonfinite inputs must follow the reference. Represent zero signs explicitly or retain the operation. Pivot choices and nonlinear regimes stay live. Start with a shadow census of eliminable instructions and bytes, including proof and fallback cost. Reject if mostly dense after the first free-root response. This attacks arithmetic rather than just interpretation. No single constraint change could deliver the requested whole-frame result. A credible same-CPU proposal must also show how to remove most collision, readout, and network work independently.


## Final exactness

python3 verify.py passed on every timing and all 4800 B records. Stock and candidate at one and ten workers each produced steps 1–1200, all files identical, SHA-256 2c3cbeaac3dae74497c1708035ceabf751270cbcdb9e5c21e913de07b46a4c0a. Every step had one world substep. This covers seed 1 through the first control changes. The 2400-step runs have endpoint checks only. Digests cover the stress serialization plus the explicit observables described above, not transient scratch. Peak recorded benchmark/replay RSS 345014272 bytes. Build peaks were not independently recorded. Raw outputs are in verified.txt, *.time and *.log.

A separate candidate B census at width ten confirmed exactly 4900 awake links at the end of every one of 2400 steps, zero integration/network faults and the same 600-frame endpoint (awake.log). The target directory was 544 MiB. All work stayed within the standalone archive.
