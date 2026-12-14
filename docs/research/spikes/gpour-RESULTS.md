# G pouring experiment

**1.37× pouring at ten threads.** Median frame time fell from 12.51 to 9.15 ms. The 5× target (2.50 ms) and 6 ms budget remain unmet.

Archive 0d744a9. The [G builder](crates/kn-stress/src/scenes/collapse.rs) pours into 80 buckets on a collapsing welded mast. [H](crates/kn-stress/src/scenes/pile.rs) has the 10,000 loose boxes. Used the checked-in scenes unchanged, scale and seed 1. Following [the detection study](../detect/RESULTS.md), measure G steps 1441–3840 (600 frames at 60 Hz), then 10801–12960 for rest.

## Baseline profile

[Driver](crates/kn-stress/examples/gpour.rs) follows [bench::measure](crates/kn-stress/src/bench.rs), summing four Scene::step Split totals per frame. [Pool policy](crates/kn-physics/src/world/pool.rs) unchanged. Rayon widths 1 and 10 in separate processes, so G can use the half pool at 10. Nested feature timings in ms/frame from [1](prof1.txt) and [10](prof10.txt), rows overlap.

| Phase | 1 | 10 |
|---|---:|---:|
| Frame |21.754|17.181|
| Broad |1.346|0.780|
| Narrow including manifold refresh/creation |3.233|1.371|
| Wake including islands |0.628|0.510|
| Wake islands alone |0.021|0.046|
| Plan |0.534|0.592|
| Solver islands |0.039|0.031|
| Substeps |13.821|11.531|
| Finish |1.777|1.536|
| Sleep |0.295|0.526|

At width 10 packed prepare/bias/relax cost 1.103/2.615/4.993. Serial path lacks stage timers. Both widths did 1,627,566 biased and 4,650,928 relaxing bundle sweeps. [Counters](crates/kn-math/src/profile.rs) take a mutex per sweep, so use profile only for attribution. Even deleting all substeps would leave 5.65 ms of this ten-thread profile.

[Colour layout](crates/kn-constraint/src/lone/constraint.rs) gives independent bundles inside each ordinary colour. Two biased passes imply 339 bundles per step across 19.5 colours, just 17.4 per colour on average against blocks of 16. Try finer claims to spread uneven relaxation work without changing any row order on a body.

## First uninstrumented pass

[Width 10 baseline](base-10-g.log) measured 15.285 ms pouring and 3.043 ms resting, different from the supplied machine range. End of pour window had 279 awake links, 12,799 contact points. At 45 s there were 18 awake. Compare local builds only. [H baseline](base-10-h.log) was fully asleep at step 292.

[Baseline 1](base-1-g.log) was 26.741 ms pouring and 2.351 ms resting. The two baseline traces match byte for byte on steps 1441–2640. Each line uses [Scene::hash](crates/kn-stress/src/hash.rs), including serialized world and network state. Separate processes for timing and per-step hashing.

Added a [serial stage timer](crates/kn-constraint/src/lone/stages.rs) and reran the one-thread baseline. [Breakdown](serial.txt) for 600 frames was 1.293 prepare, 3.277 bias, 6.778 relax, inside [19.283 total](serial.log). Parallel profiling already timed these stages.

## Trial

On pools larger than one with 256–1023 total bundles, use ceil(colour bundles / (6 × pool width)), clamped to 1–16. Keep overflow serial. This gives more workers useful claims per barrier. Bounds are tuning choices for the observed medium workload, independent of scene IDs. [First 10-thread result](fine-10-g.log) was 9.074 ms pouring, 2.626 at rest. Repeat in reverse order to check noise.

## Exactness

All four 1,200-line traces ([base 1](base-1-hash.txt), [base 10](base-10-hash.txt), [fine 1](fine-1-hash.txt), [fine 10](fine-10-hash.txt)) passed cmp. SHA-256 of each trace is `364cdd8e53d1c87040191b3ed9f8f94ee69c461b749faf0d22637277638aeb09`. The bit-changing fallback was unnecessary. Peak measured bench RSS under 1.29 GB. No full test suite run.

## Release measurements

Mean ms/frame per window. Width 10 reports the median of three runs per build, ordered base/fine, fine/base, base/fine. Width 1 has one run per build. [Comparison script](compare.py) checked every G and H window-end hash across all trials as well as the step traces.

| Window | 1 base | 1 fine | 10 base | 10 fine |
|---|---:|---:|---:|---:|
| G pouring, 600 frames |26.741|19.096|12.514|9.145|
| G rest, 540 frames |2.351|2.343|3.043|2.637|
| H first 73 frames through sleep |47.430|46.939|14.666|13.329|
| H all 600 frames |5.795|5.735|1.872|1.710|

Ten-thread G pouring ranges were 12.498–15.285 and 9.074–9.172. All three pairs improved. No regression observed on H. The single-thread scheduler is unchanged and G at rest has very little work. Treat those differences as noise. The fivefold target would require improving detection, finish and other work alongside the packed solve. Profiling overhead prevents an exact release bound.

## Adoption recipe

1. In a fresh 0d744a9 archive copy the [driver](crates/kn-stress/examples/gpour.rs), run.sh, suite.sh, repeat.sh and compare.py. Run `bash suite.sh base`.
2. Apply [adopt.patch](adopt.patch) with `git apply` at that root. It changes only Blocks::new in kn-constraint, omitting the optional serial timer. Overflow stays one ordered block and each colour still finishes before the next. The measured fine binary included the timer, which compiles away without profile.
3. Run `bash suite.sh fine && bash repeat.sh && python3 compare.py`. Retain the scheduling change if the pouring gain repeats on the target machine and H stays flat or improves. Run the normal core tests before integration.
