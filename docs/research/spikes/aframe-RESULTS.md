# Scene A frame investigation

**A saved 1.03 ms per frame (20.2%). The remaining 4.09 ms is 2.09 ms over budget.** Overlapping the network passes with collision detection and readout on one pool helped more than eliminating the entire unreported harness gap could. A-monster saved 1.62 ms (9.4%). These are differences of the median outer times. The change includes both scheduling and pool width, so the speedup cannot be assigned to either in isolation.

| Scene, outer ms/frame | Baseline | Overlap | Difference |
|---|---:|---:|---:|
| A pair 1 | 4.980 | 3.978 | 1.001 |
| A pair 2 | 8.242 | 5.101 | 3.141 |
| A pair 3 | 5.125 | 4.092 | 1.033 |
| A median | 5.125 | 4.092 | 1.033 |
| Monster pair 1 | 17.130 | 15.699 | 1.432 |
| Monster pair 2 | 23.427 | 17.529 | 5.898 |
| Monster pair 3 | 17.321 | 15.428 | 1.893 |
| Monster median | 17.321 | 15.699 | 1.622 |

Three untraced runs of 120 frames per scene and build, seed 1, scale 1, production pool selection with ten available threads. Order baseline/overlap, overlap/baseline, baseline/overlap. Pair 2 slowed markedly during concurrent system activity despite passing the load gate at launch. Kept all samples, report medians to limit its influence. The older summed timer corresponding to the historical 4.80 ms gives 5.045 → 4.092 ms here and 17.241 → 15.698 for monster. The historical figure came from a separate run. This timer excludes some baseline handoffs.

## Replay

For A, all four 1,200-step logs match byte-for-byte across reference and candidate, each on explicit one- and ten-thread pools. Every step includes the existing full scene hash (world and networks), plus independent raw-bit hashes for motion, velocity and loads. SHA-256 dbbac5c928991e63c4482ef2406fa510272e1951be98414f4a6c84a1c3a84799. See verified.txt. The final state is 68e635c74785ccf0. The long window includes baseline integration faults, which this scheduling change does not address. In the shorter timing runs all six A hashes match at step 480 (b8dfa03f6b683125), as do all six monster hashes (7efa66a6b00ab81f). Monster was a timing and end-state check only.


## Baseline timeline

300 frames, 1,200 steps, production policy. 5.18737 ms outer wall, 5.09999 reported by Split. Network solve 0.45181, commit 0.70080, contact detection 0.33974, finish and sleep 0.43541. Selected pools 78.03% inactive. See account.txt and workers.tsv. First choice is to overlap the two network passes with independent work at each end of the world step. A has 167 existing integration faults over this window, so settlement must follow momentum recovery.

### Where the frame went

All values in ms/frame. Exclusive elapsed intervals, four steps per frame. The traced baseline includes first use and one 58.3 ms outlier frame. Do not subtract these numbers from the historical 4.80 ms or mix with the independent untraced pairs.

| Interval | Wall |
|---|---:|
| Harness and untimed caller bookkeeping | 0.00180 |
| Control | 0.01232 |
| Sense / drive and apply / settle | 0.01161 / 0.00486 / 0.01840 |
| Wide pool dispatch, return and unlabelled network wrapper | 0.08792 |
| Network solve / commit | 0.45181 / 0.70080 |
| World pool entry, return and unlabelled world bookkeeping | 0.08947 |
| Merge / broad / narrow | 0.00059 / 0.27243 / 0.06731 |
| Wake incl. forget / plan / loops | 0.04656 / 0.03518 / 0.11836 |
| Free / omega / islands / rows | 0.83098 / 0.17208 / 0.04811 / 0.06976 |
| Prepare / biased / positions / project / relax | 0.47085 / 0.34835 / 0.08677 / 0.32879 / 0.23018 |
| Momenta / other substep work | 0.22260 / 0.02408 |
| Load readout / remaining finish / sleep | 0.27200 / 0.09353 / 0.06988 |
| Outer elapsed | 5.18737 |

The benchmark's summed timers omit 0.08738 ms (1.68%). Gaps between the leaf regions total 0.20327 ms including the harness, both wrappers and substep bookkeeping. These residual buckets include ordinary instructions, dispatch, rescheduling and timer boundaries. Their internal causes are unresolved. No elapsed interval is dropped. The outer clock includes vector pushes and cap checks. Scene construction, final status, loads audit and hashing are outside. Memory allocation inside jobs is charged to the enclosing region.

### Worker timeline

timeline.tsv records nanosecond transitions by pool size and worker index, grouped by thread. 0.0 is the caller. workers.tsv gives every phase × worker in ms of busy, wait and idle per frame. account.txt aggregates by phase. The probe adds safe state transitions to a spike-local copy of the locked Rayon core, recording entry/exit of job execution and cold latch waits. Nested stolen work interrupts a wait. Named regions retain their parent phase during waits. Idle means outside a job, including searching or parked. Busy is outstanding job time outside a wait, including inline scheduling and any OS preemption. These are logical worker intervals, not CPU samples or core residency. No pinning, kn-platform-mac is absent.

For each dispatch count the selected pool only (five world workers, ten network workers). Worker capacity was 21.97% busy, 7.63% waiting, 70.39% idle. Counting all fifteen across the full frame yields 90.91% idle or waiting, including the inactive pool. World worker 0 ran 3.199 ms, waited 0.502 and was idle 0.197. The other four ran 0.408–0.831 ms each. Commit used 0.787 worker-ms over 0.701 wall ms. The total wait is summed across workers and cannot be subtracted from frame time.

### Change

Use one world-pool entry for one real network with ports and no AC networks. Solve alongside broad and narrow detection only when all linked endpoints are awake or static, no merges are queued, detection runs every step and there is an awake nonempty tree. Otherwise solve first. Apply all lines before wake processing and dynamics. Settle after the last momentum check, which can restore a failed tree. Only the joint coordinate enters the mean rate. Overlap commit with load readout, velocity sync and sleep when no member or pending break can change joint topology. Retain late settlement for breakable and inactive steps. Join before control or hashing. Multiple networks and AC retain the old path. No arithmetic, iterations or reductions changed.

Use wall_ms for comparisons. The candidate's additive Split charges overlap to networks and leaves only exposed physics time. The original excludes wide handoffs. Discarded an initial timing attempt where Cargo shared output between two same-named workspaces and selected identical binaries. run.sh separates build directories and candidate.sh rejects equal binaries.

## Reproduction and port

From this directory run ./run.sh. The quiet launcher waits for a one-minute load below 6 before every build or benchmark, uses two build jobs, nice 10, silent mode and local targets. Compare the hashes before interpreting any speedup. The separate reference uses the copied solver with the same outer timer and audit harness. trace.py builds a temporary instrumented workspace from blocks2 under target. The observer does not enter either timing binary.

From a workspace at blocks2, check and apply adopt.patch with git apply --check then git apply. The three production changes are in kn-physics/src/world/step.rs (guarded joins and split at completed substeps), kn-stress/src/couple.rs (enumerate every possible drive endpoint), and kn-stress/src/stage.rs (single-network dispatch). Keep the joint-position-only settlement contract, all fallback guards and the existing pool selection. Omit probe and harness edits. Re-run the per-step comparison after porting. For production telemetry, label exposed physics separately from inclusive network wall.

## Validation

All 20 copied release library suites passed (275 passed, 8 existing ignores, 0 failed), plus one passing doctest. See tests.txt, times.txt and verified.txt. git apply --check passed against blocks2. Highest recorded launch load 5.99, highest recorded resident set 648,331,264 bytes. No original workspace changes.
