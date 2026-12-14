# Detection on a partly sleeping pile

**8.24× faster detection on scene G after the pour, 1.86× faster whole steps.** From 45 to 54 seconds the normal scene still had 18–21 awake links at the sample boundaries and about 12,820 contact points. Including planning, detection went from 0.670 to 0.125 ms, a **5.35×** gain. Across the full 54 seconds detection gained 1.92×. Moving scenes did not reach 5×. In particular, falling boxes still require new manifolds, and the crane still has to read the moving links and riders.

## What was measured

This workspace copies the 20 engine and stress crates, manifests and lockfile of [the pile experiment](../gpile/RESULTS.md), based on core revision `22a9861`. Both modes use its default sticking anchors, window and local sleep rule. That choice lets G reach the state under investigation. The concurrent round 20 checkout was left untouched. The only inputs come from [the scene builders](crates/kn-stress/src/scene.rs), scale 1, seed 1. Each sample steps the complete scene at 240 Hz, including controls and networks. G pours until full. H keeps its four-step search span and early escape checks. A uses the full crane and hydraulic network.

The original [G profile](profile-g.txt), with the diagnostic pour stopped at 3 seconds, shows why the existing incremental grid alone was insufficient. Over 15–18 s it cost 0.137 ms for broad, 0.224 for narrow, 0.149 for wake including wall cleanup and 0.091 for sleep per step. The enlarged boxes almost never changed. The filters, warm-start copies, wake speeds and island searches still ran. [A](profile-a.txt) spent 0.065 ms in broad versus 0.013 in narrow after warm-up. [H](profile-h.txt) spent 0.340 ms in narrow during its first 120 steps, then its mixed wake scans became significant. The initial profiles use the nested profiler. Final timings use outer wall clocks with that profiler off.

## Results

All times are mean milliseconds per simulation step on Apple silicon with the global Rayon pool set to ten. The original [pool policy](crates/kn-physics/src/world/pool.rs) chooses the caller, a half pool or the full pool. One baseline pass and one optimized pass used the same release binary. Search includes the awake tests, tracking, broad, narrow and schedule rebuilds. Detection is search + wake (including impulse cleanup) + sleep. Island time is a **subset** of wake and sleep, including cached link groups. Planning, solving, anchor maintenance and readout are in whole-step time only. Timings exclude construction, comparisons and hashes. Other work ran on the host. Treat small differences in whole-step times with caution.

| Scene and steps | Detection, before → after | Gain | Whole step, before → after | Gain |
|---|---:|---:|---:|---:|
| G collapse, 0–720 | 1.095 → 0.830 | 1.32× | 4.941 → 4.185 | 1.18× |
| G settling, 720–1440 | 0.947 → 0.596 | 1.59× | 5.294 → 4.243 | 1.25× |
| G pouring, 1440–3840 | 0.887 → 0.542 | 1.64× | 3.804 → 3.205 | 1.19× |
| G filling finishes, 3840–10800 | 0.706 → 0.381 | 1.85× | 2.416 → 2.100 | 1.15× |
| **G resting**, 10800–12960 | 0.633 → 0.077 | 8.24× | 1.198 → 0.643 | 1.86× |
| G full run, 0–12960 | 0.762 → 0.397 | 1.92× | 2.770 → 2.297 | 1.21× |
| A warmed, 120–600 | 0.131 → 0.044 | 2.97× | 1.286 → 1.123 | 1.15× |
| H landing, 0–120 | 0.848 → 0.636 | 1.33× | 6.088 → 5.099 | 1.19× |
| H settling, 120–292 | 1.001 → 0.442 | 2.26× | 4.028 → 2.796 | 1.44× |
| H idle, 292–600 | 0.0187 → 0.0002 | idle | 0.0503 → 0.0226 | 2.22× |

Intervals are half-open. The [raw times and hashes](timings.txt) include A's warm-up and the split at 50 s. Values spanning multiple windows are weighted by step count. Both resting windows clear 5× independently, at 8.02× and 8.52×. H's idle row times the empty-world check alone in the detection column. Both versions already do zero collision queries then. That row measures avoiding a tree scan and pool dispatch, and is excluded from the speed-up claim.

### Phase breakdown in ms per step

| Scene and steps | Search | Wake | Sleep | Islands within wake and sleep | Plan |
|---|---:|---:|---:|---:|---:|
| G collapse, 0–720 | 0.8473 → 0.7556 | 0.1361 → 0.0235 | 0.1120 → 0.0511 | 0.0755 → 0.0117 | 0.1239 → 0.1060 |
| G settling, 720–1440 | 0.5490 → 0.4814 | 0.2255 → 0.0486 | 0.1726 → 0.0657 | 0.1347 → 0.0042 | 0.1906 → 0.1479 |
| G pouring, 1440–3840 | 0.5084 → 0.4416 | 0.2158 → 0.0439 | 0.1630 → 0.0566 | 0.1317 → 0.0040 | 0.1313 → 0.0934 |
| G filling finishes, 3840–10800 | 0.4238 → 0.3066 | 0.1671 → 0.0331 | 0.1151 → 0.0410 | 0.0883 → 0.0032 | 0.0620 → 0.0657 |
| **G resting**, 10800–12960 | 0.3917 → 0.0480 | 0.1502 → 0.0092 | 0.0906 → 0.0195 | 0.0720 → 0.0020 | 0.0371 → 0.0484 |
| G full run, 0–12960 | 0.4646 → 0.3232 | 0.1749 → 0.0314 | 0.1229 → 0.0422 | 0.0955 → 0.0037 | 0.0813 → 0.0747 |
| A warmed, 120–600 | 0.0838 → 0.0294 | 0.0131 → 0.0021 | 0.0342 → 0.0126 | 0.0144 → 0.0006 | 0.0063 → 0.0057 |
| H landing, 0–120 | 0.6152 → 0.4801 | 0.0248 → 0.0183 | 0.2077 → 0.1375 | 0.0272 → 0.0015 | 0.2345 → 0.1961 |
| H settling, 120–292 | 0.4603 → 0.2659 | 0.4036 → 0.0854 | 0.1367 → 0.0909 | 0.1277 → 0.0160 | 0.1362 → 0.1092 |
| H idle, 292–600 | 0.0187 → 0.0002 | 0.0000 → 0.0000 | 0.0000 → 0.0000 | 0.0000 → 0.0000 | 0.0000 → 0.0000 |


## Why this preserves the result

1. **Keep the complete contact set.** [The schedule](crates/kn-physics/src/world/incremental.rs) is built after an ordinary full detection. Only a matching sleep mask, movement count and structural edit count permit reuse. A mass change still wakes the tree and invalidates the plan. A composite split still advances the structural count. A wake during the step invalidates the schedule before later wake and sleep passes. Static and sleeping bodies retain exactly the original tight bounds, even if those bounds contain an old velocity pad.
2. **Search just active edges.** [The grid](crates/kn-contact/src/broad.rs) refreshes awake bodies and paths. A fat-box escape uses its original update, then rebuilds the active edge list in canonical order. The structural filters are constant between edits. A sleeping pair with no points would repeat the identical geometry query with no warm start, so it stays empty. A positive sleeping run must first pass the original prediction and relative-motion inequality. Its normal has already been rotated using the unchanged pose. Repeating that rotation gives the same bits and the friction transport returns its input. Warm starts and sticking anchors stay in the original set.
3. **Keep offsets only where valid.** [Narrow phase](crates/kn-contact/src/narrow.rs) invokes the same collision routine on active candidates, with sorted chunks for large lists. [Patch](crates/kn-contact/src/set.rs) updates matching runs in place. A key or length change merges fresh and frozen runs into the spare set. No stale point offsets survive. For multi-step searches, every candidate key and keep condition must pass before an in-place normal and friction update. Otherwise the usual full narrow phase runs.
4. **Preserve the wake order.** [Step](crates/kn-physics/src/world/step.rs) rejects impossible touch directions before point-speed work. Local island propagation needs a disturbed seed. Wall cleanup needs a newly awake former sleeper. A real wake can still traverse the full stored set in the same step. [Sleep](crates/kn-physics/src/world/sleep_local.rs) caches only structural link groups and reuses one contact list for blocking and mass checks. It retains the mass fixed point and the previous fast-tree rule. The fully idle shortcut requires an actual empty step, an unchanged edit count and no force or drive wake since then.

## Exactness and reproduction

[Check mode](crates/kn-stress/examples/detect.rs) steps two independent scenes in lockstep. [The comparison](crates/kn-physics/src/world/incremental.rs) checks sorted pair IDs and ranges, found poses and reach, every manifold field including feature IDs, impulses, radii and anchors, with explicit float bit checks before wake and after the step. It compares per-tree decisions before wake, after touch, after island propagation, after quiet wake and after sleep. At idle it compares the retained set and current tree state. It also checks blocking flags, still times and detection cadence. The stock [scene hash](crates/kn-stress/src/hash.rs) covers the physics and network state at each window boundary. Derived acceleration structures and clocks are outside that hash.

- **14,160 steps compared directly** in the [single-worker audit](audit1.txt), covering G from construction through 54 s (12,960), A (600) and H (600). Zero mismatches. Audit times include both worlds and comparison work and are excluded from the performance tables.
- **All 11 boundary hashes matched** across baseline and optimized at one and ten configured workers. [Cross-check](comparison.txt) produced by [verify.py](verify.py). Final hashes were G `336acbdc9e3a2d28`, H `a0fb8525350e31ed` and A `54d56b0bcdec07ff`.
- [Library tests](tests.txt) across all 20 crates had 264 passes, 0 failures and 5 pre-existing ignores. Includes a new force-wake regression on an idle clone.
- [Pile fuzz](fuzz.txt) passed all 256 seeds from 300001 through 301021 in increments of four, including 300565, 300601 and 300737. Each case ran 240 steps three times, including a one-worker replay. The first attempt was interrupted by a host restart. The complete rerun exited successfully.
- A preliminary ten-worker lockstep run of H peaked at 917 MB RSS, including both worlds and state serialization.

From this directory, [run.sh](run.sh) gates each build and process on one-minute load below 6, uses one build job, local target storage and nice level 10. Run these sequentially.

```sh
./run.sh build --features profile
./run.sh base a 120 600
./run.sh base h 120 360 600
KN_POUR_STOP=3 ./run.sh base g 720 1440 3600 4320
./run.sh build
./measure.sh base fast > timings.txt
RAYON_NUM_THREADS=1 ./measure.sh check > audit1.txt
python3 verify.py
./run.sh tests
./run.sh fuzz 256
```

## Adoption

Port the early wake predicates, structural group cache and idle invalidations first. Keep the no-seed test specific to local sleep. A core using island-wide sleep must still propagate from every awake tree. Next port active refresh, filtered edges, the frozen-run guard and ordered patch together. Keep full detection for edits, sleep changes and large active sets. The spike uses a one-step span, at most 1,024 awake bodies and at most 350 when there are over 1,000 contact pairs for the sparse path. Those are tuning choices. Retain the original path as an oracle. Run the per-step differential harness and pile seeds again after rebasing. Leave the benchmark's global mode switches, snapshots and clocks out of production.

Sources are the local [pile study](../gpile/RESULTS.md), its copied broad phase, manifold and island implementations, and the core performance notes in decisions §§28–35. Geometry remains parry3d-f64 0.31.1 with enhanced determinism. No new dependencies, foreign engine code or unsafe Rust.
