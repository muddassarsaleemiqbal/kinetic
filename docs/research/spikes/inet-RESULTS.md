# Scene I — coalescing duplicate hydraulic solves

Standalone spike on `d4597ca874e17f7768485546481f0a7ef7bdd03d`. The goal is a 5× reduction in the full networks phase. This experiment changes only how often the existing Newton solver runs.

**The 5× target was missed.** Median networks time fell from **9.55 to 7.58 ms/frame** (1.26×) and whole-frame time from **24.81 to 20.64 ms** (1.20×). Do not adopt for the requested target. The useful sharing window closes when the valves diverge, and the 88-component electrical harness remains active throughout. No inexact method was used.

## Timings

Median of three release bench means per build, ordered baseline, candidate, candidate, baseline, baseline, candidate. The [individual runs](data/comparison.txt) show substantial variation. The historical baseline of 7.18 ms networks and 18.5 ms total was faster than this machine's measurements during concurrent work. Use the within-spike comparison. Physics also fell from 10.40 to 8.82 ms without any physics code change, so the full frame difference cannot all be credited to coalescing.

| Scale 1 | Baseline networks ms/frame | Shared networks ms/frame | Baseline frame ms | Shared frame ms |
|---|---:|---:|---:|---:|
| I | 9.548 | 7.579 | 24.807 | 20.635 |
| A | 1.333 | 1.242 | 5.977 | 5.580 |
| C | 1.573 | 1.611 | 1.582 | 1.616 |
| D | 0.380 | 0.394 | 0.406 | 0.421 |
| E | 1.057 | 1.066 | 1.702 | 1.709 |

For I the three networks means were 10.456, 7.679 and 9.548 ms before, then 7.379, 7.579 and 7.756 ms with sharing. The phase speedups by pair were 1.42×, 1.01× and 1.23×. A 5× improvement on this local median would need 1.910 ms. No run approached it. All six end-of-bench hashes matched for each scene, including `625f199e85dee42f` at step 960 for I.

The initial control comparison had higher medians for C, D and E by 2.4%, 3.8% and 0.8% in networks. Their observed ranges overlap. No control scene qualifies for the repeated hydraulic suffix at this scale.

I repeated just A, C, D and E in four separate processes ordered baseline, candidate, candidate, baseline, with two passes per process. Medians of the four samples per build are below. Each final hash matched. D and E again measured slightly slower. The experiment does **not** establish non-regression.

| Control | Networks ms/frame before → after | Whole frame ms before → after | Network step including coupling ms before → after |
|---|---:|---:|---:|
| A | 1.256 → 1.267 | 5.611 → 5.476 | 0.3226 → 0.3256 |
| C | 1.634 → 1.631 | 1.642 → 1.641 | 0.4087 → 0.4078 |
| D | 0.399 → 0.409 | 0.423 → 0.431 | 0.0999 → 0.1025 |
| E | 1.050 → 1.065 | 1.666 → 1.687 | 0.2713 → 0.2743 |

## What the profile showed

- Scene I at scale 1 contains **two** real networks. The first has a motor supply and 64 separate hydraulic components of 160 unknowns each. The second has 88 electrical components. They execute concurrently. The timer in `Stage::step` counts solves and commits, excluding sensing, drive and settling.
- The baseline profile over the first 240 steps counted 81,088 hydraulic Newton iterations, 81,664 element passes and no short steps. That is 5.28 iterations per group per step across solve and commit. Only 576 passes were extra line-search trials. The existing solver already uses trial stamps as the next iterations' evaluations.
- In the same 240-step startup window, [sharing](data/fastprofile.log) cut actual hydraulic Newton calls from [30,720](data/profile.log) to **960**, iterations from 81,088 to **2,534** and element passes from 81,664 to **2,552**. That is **32× fewer passes** during this window. It is a count, not a timing ratio. The profile counters do not include the copies' local factorization of the final matrix. Both step-240 hashes were `de082d57fe157154`.
- In a separate 960-step diagnostic, **0 of 61,376** hydraulic starts with a predecessor repeated its full vector of pressure bits. The existing latency check skipped zero groups. The longest eligible streak was zero. A changed pressure alone rules out exact repetition, irrespective of commands and rates.
- Across groups, the joint key of all starting pressure bits and all port rates and positions had one distinct value for two steps and two values for 478 of the first 480 steps. Over the next 480 steps there were two values twice and **64 distinct values on 478 steps**. This counts candidates only. The implementation also checks commands, internal state and coefficients. The directional valves receive seeded commands from 2 s onward.
- The scheduler already sorts hot and costly solves first, with one component per Rayon task. The mean number of workers executing hydraulic tasks was 8.62 in solve and 9.16 in commit. Median longest task was 148 µs and 97 µs respectively. Median gap between the last two workers' final hydraulic completions was 12.4 µs and 9.3 µs, with p95 of 58.8 µs and 43.3 µs. Worker indices do not identify core type. Timings include diagnostic overhead. See [task statistics](data/tasks.txt).
- Summed component task durations were 5.74 s for hydraulics and 4.83 s for the electrical harness across 960 steps. These are overlapping worker times. Scene C at scale 2 builds I's same seeded harness. In [isolation](data/harness.jsonl), its networks phase alone took **3.154 ms/frame** over 240 frames, versus a 1.436 ms goal from the historical 7.18 ms. This is evidence of a large independent cost, not a mathematical lower bound on concurrent execution.

The concentration of identical inputs made sharing entire solves the strongest opportunity during startup. SIMD batching would still evaluate each lane and contend with different Newton iteration counts. No typed batch, changed initial guess, chord step, reduced solve, tolerance change or approximate skip was tried.

## Implementation and exactness argument

[The coalescing code](crates/kn-net-core/src/network/twins.rs) identifies a suffix of at least 16 components with identical local domains and ordered terminal lists, each without step limiters. It considers the first two as representatives, reflecting the two shafts. This is a performance heuristic. Eligibility always requires the same input bits.

1. Run the representative components through the original scheduler. Keep the network's input vector untouched until all results are ready.
2. For each other candidate, compare all local starting potentials and the concrete element types and evaluation inputs by bits, including stored oil, valve spools, commands and motions. The context is shared. Unknown types opt out. Compare again at the commit after port correction.
3. Reuse a converged answer only on a match with the same solve or commit semantics. Retain a local factorization of the final matrix for port solves. Preserve each component's residual history, port work, individual element commits and ordered tank reduction. Unmatched components run the usual solver. Stop checking once a pass has no matches, until a topology rebuild.
4. Matching components have the same ordered stamps, symbolic pattern, step tests and backtracking inputs. There are no limiter points to transfer. Floating-point operations in the representative are unchanged. The method remains [Newton with backtracking, SIAM §6.3](https://doi.org/10.1137/1.9781611971200.ch6). A comparison hook must be updated if a supported element starts reading new state.

## Replay checks

All six full traces matched byte for byte with `cmp` — baseline, sharing alone and sharing with the independent store fix, each at 1 and 10 Rayon threads. Every one of 1,200 steps includes the world hash and **separate** hashes of the hydraulics with motor supply and of the harness. The driver uses the existing `Hasher::world` and `Hasher::network` full-state serializers. Each trace also ends with `Scene::hash`. The replay spans the valve changes, edit and break. Hash equality is evidence for this workload, not an equivalence proof for arbitrary future elements.

| At step 1,200 | All six runs |
|---|---|
| World | `6c83ace7469952ef` |
| Hydraulic network including supply | `2ec6e7b686c83de3` |
| Harness | `0722752ccf6de985` |
| Combined scene | `f07466ee124e4771` |

SHA-256 of each [baseline 1](data/base1.hash), [baseline 10](data/base10.hash), [candidate 1](data/fast1.hash) [candidate 10](data/fast10.hash), [combined 1](data/fixed1.hash) and [combined 10](data/fixed10.hash) trace is `7430ab170378154aa386e5fbf4b5e9d2509bf64df51758fd6d8cd0e0a4234449`.

## Independent release test failure

The untouched archive and the sharing-only build both failed the existing [two-return tank test](crates/kn-net-fluid/src/tests/hydraulic.rs#L314) in release with exactly the same rise, 0.004995859946461345 m³ instead of 0.005 m³. See [original](data/baseline-fluid.log) and [sharing alone](data/sharing-only-fluid.log). Two components cannot enter the optimization.

The commit compares stamps before tank feedback. Updating the fittings later changes the tank head, but a linear part can still be marked ready to skip, so its pressure goes stale. [A separate correction](store-latency.patch) invalidates the latency decision for every fitting of a store whose final contents changed in bits. The test and tolerance remain unchanged. This corrects an existing behavior outside scene I. The performance comparison above isolates sharing alone.

With the correction applied alongside sharing, **65 release tests passed, zero failed**. All 40 tests in the network crates passed, including [the 23 fluid tests](data/kn_net_fluid-a1247a74e96c275d.log). [Stress](data/kn_stress-ea746efbae312be5.log) passed 25 tests and retained its two pre-existing ignores, the reduction tool and the default-step impact case. No test was edited, filtered or newly ignored.

A [separate ten-thread bench](data/fixed1.jsonl) on the final source with both patches returned 7.175 ms networks and 19.703 ms whole frame in I. The final hashes matched baseline for all five scenes. This is a single verification run outside the timing series. Peak measured replay RSS was 680 MB. While the last replay ran, I edited the shell runner to add reproduction commands. Its shell reported a trailing parse error after the last trace finished. I checked the saved runner with `zsh -n`, verified all six 1,201-line outputs independently by `cmp` and SHA-256, and reran the comparison script successfully.

## Reproduction and adoption

Keep the store correction independent. To evaluate the speed change, port the default-false `Element::same_equations` hook and nine fluid implementations, the topology check, the scheduler branch and the copy routine together. Leave the default scheduler in place on a miss. Recheck every evaluated coefficient when changing an element and rerun the traces after rebasing on any change to Newton. The two patches applied in order to a second archive reproduced the spike's three edited crate trees. No change was made in the source checkout.

Use a clean archive of the stated revision. Copy the [bench driver](crates/kn-stress/examples/inet.rs) and the [guarded runner](verify.zsh) and [comparison script](compare.py) into it at the same relative locations. Set `CARGO_HOME` and `RUSTUP_HOME` to the installed toolchain directories. From the spike root, run `./verify.zsh compile base` before changing any library. Apply [the patch](coalesce.patch) with `git apply --exclude=crates/kn-stress/examples/inet.rs coalesce.patch` and run `./verify.zsh compile fast`. The patch also applies directly to the pristine archive if the driver is absent. To repeat the isolated harness measurement, run `./verify.zsh floor`. The separate [diagnostic patch](diagnostics.patch) is for a baseline copy only. Run `./verify.zsh diagnose` with [the summarizer](summarize.py) present. Keep instrumentation out of timed builds.

Run `./verify.zsh replay base`, `./verify.zsh replay fast`, `./verify.zsh bench base1 fast1 fast2 base2 base3 fast3`, `./verify.zsh controls` and `python3 compare.py` in sequence. For the release test correction, apply `git apply store-latency.patch` before running `./verify.zsh tests`. Verify both changes together with `./verify.zsh compile fixed`, `./verify.zsh bench fixed1` and `./verify.zsh replay fixed`. The runner waits for one-minute load below 5 before each build or executable, uses a scratch home, silent mode, serial low-priority release builds, and a local target directory. Only stress and simulation dependencies are needed. The timings use scale 1, seed 1, ten Rayon threads, no warmup, a 60 s cap, and four 240 Hz steps per frame. The existing bench enforces 240 frames for I and the controls ran for 120 frames. Hash replay is separate from timing.
