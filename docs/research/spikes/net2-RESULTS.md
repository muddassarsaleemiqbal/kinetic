# Spike N2 — hydraulic Schur reduction

**The exact version saved 1.4 µs on the crane (1.01×) and 9.6 µs on E (1.07×).** The crane difference is within sample variation. Reordering for a smaller E border reached 1.17×, with rounding differences. Neither version supports budgeting the projected 2.5–4× CPU gain from these wall times. Keep N on the crane. Consider the ordered version on E only after measuring the coupled workload.

## Measurements

Medians of [six samples](timings.txt) per row. N is Spike N's best path, rerun in the same binary. Its historical medians were 0.126043 ms and 0.171961 ms. The new E control ran faster, so comparing across runs would overstate the benefit. Load was 5.29 at timing start and 5.26 at finish. Peak resident size was under 370 MB during the final build and 14 MB during the runs.

| Rig | Path | ms/step | N / path | Mean nodes per bank | Newton/step | Factor µs/step summed |
|---|---|---:|---:|---:|---:|---:|
| Crane | N | 0.124339 | 1.000× | 70 | 23.366 | 31.46 |
| Crane | Ordered | 0.122950 | 1.011× | 52.90 | 23.643 | 28.68 |
| Crane | Compact | 0.120166 | 1.035× | 56.90 | 23.643 | 27.59 |
| E | N | 0.146771 | 1.000× | 160 | 17.614 | 41.56 |
| E | Ordered | 0.137168 | 1.070× | 72.01 | 17.665 | 31.38 |
| E | Compact | 0.125596 | 1.169× | 59.27 | 17.665 | 22.21 |

Sizes are step-start means over 4,000 component steps. Ordered keeps pump and tank rows eligible for elimination, which helps the crane. Iterations include all four banks, correction and abandoned work. Both variants had identical fallback counts.

| Rig | Crossing fallbacks | First seen at commit | Whole steps with any fallback | Extra Newton iterations per 1,000 steps |
|---|---:|---:|---:|---:|
| Crane | 254/4,000 (6.35%) | 47 | 240/1,000 (24%) | 277 |
| E | 46/4,000 (1.15%) | 9 | 34/1,000 (3.4%) | 51 |

Ordered classified 75.8% and 89.9% of elements respectively outside the changing list. The short crane lines leave few interior nodes. Even on E, the saved factor work covers only part of the step. Regime checks, full residuals, right-hand-side reduction, back-substitution, port sensitivities, commit and scheduling remain. Six ordered crane runs spanned 0.112–0.138 ms against N's 0.117–0.135. E spanned 0.131–0.148 against 0.144–0.152.

## Accuracy

[Two fresh 1,000-step runs per path](verify.txt) repeated each hash. Ordered matched N at every pressure and inventory sample with zero difference. All paths recorded zero unconverged solves, singular retries, other fallbacks or short steps. Hashes are FNV-1a 64 over the network's serialized state after every commit.

| Rig | Pressures checked/run | N and Ordered hash | Compact hash | Peak relative oil drift, N and Ordered |
|---|---:|---|---|---:|
| Crane | 280,000 | `d435cdc322b8ac5e` | `be412fed58f6da06` | 4.4656×10⁻⁹ |
| E | 640,000 | `2422f3576a064be2` | `4493a3b57ea06f0b` | 7.0687×10⁻⁹ |

The stock shunts and stopping tolerance still cause N's small drift. The [separate closed audit](closed.txt) removes shunts and tightens flow tolerance to 10⁻¹² m³/s. N and Ordered matched again, with peak relative inventory drift of 1.0740×10⁻¹³ and 4.7195×10⁻¹⁴. Neither change was used for timing.

Compact's peak absolute pressure errors were 2.5553×10⁻⁵ Pa and 5.7819×10⁻⁶ Pa. E met the strict relative target at 5.40×10⁻¹¹. The crane exceeded 10⁻⁹ on 7,372 samples. The largest ratio, 1.3044×10⁻⁶, came from a 5.50×10⁻⁷ Pa change at 0.42185 Pa gauge. Relative error uses the absolute reference pressure without a floor. Compact's maximum inventory differences relative to initial oil were 3.65×10⁻¹⁶ and 7.51×10⁻¹⁶. Its changed arithmetic prevents exact replay.

## Method

This is a copy of [Spike N](../net/RESULTS.md) with the same four independent banks, controls, prescribed shaft, slider loads, 240 Hz clock and corrected commit. These are network rigs. The full machine and electrical drive are outside the measurement. Scene E here has 640 nodes and separate tank fittings, unlike the single 629-node component in the [research estimate](../../network-solvers.md).

At step start, [the partition](crates/kn-net-core/src/network/component/schur.rs) tests the same laminar branch as [Hose](crates/kn-net-fluid/src/hose.rs), |Δp| / scale / 64 ≤ 2300. It tests each storage pressure against the [cavity knee](crates/kn-net-fluid/src/compress.rs), p > −56,325 Pa gauge. Both halves of a line retain their own histories. [Cylinder](crates/kn-net-fluid/src/cylinder.rs) pressure laws above the knee are affine at fixed rod rate. Their coefficients depend on the end volumes, which change with the corrected rate before commit. Both chamber ports stay on the border to keep the interior factor valid for the whole step. Valves and accumulators always use their full laws.

For interior I and border B the Newton matrix on B is Jᴮᴮ − Jᴮᴵ Jᴵᴵ⁻¹ Jᴵᴮ. The factored interior reduces each right-hand side and back-substitution recovers each interior increment. Both versions keep the two levels together for sparse port sensitivities, full-node step tolerances and trial residuals. Both check the laminar and cavity predicates in either direction at every trial, including the motion correction. A crossing restores the current solve's starting pressures and limiter history, retries with N and disables reduction for that component through commit. A crossing first seen at commit restarts the corrected solve. The mechanical update already made is retained.

- **Ordered** keeps Spike N's pivot order. It [adds ancestors of changing pivots](crates/kn-sparse/src/lu/exact.rs) to the border, so all remaining rows are independent of changing stamps. The first factor computes those rows once. Later factors assemble and factor only border rows, subtracting the interior contributions in their original order. Affine flows and diagonal sums follow N's floating-point operation order, including its pump and tank cache.
- **Compact** [moves interior pivots first](crates/kn-sparse/src/lu/program.rs), retaining relative minimum-degree order within each block. It stores the early factors and Schur base once, then replays only the trailing elimination program. Pump and tank stamps stay on the border. Grouping affine terms and changing pivot order change rounding. This version tests the research proposal directly.

## Adoption recipe

1. Keep N as the default and fallback. Opt in known hydraulic element types only. This spike assumes the two rigs' valid parameters, non-reference terminals and nonempty stores. Derive affine flow kernels and regime tests from the same laws as ordinary evaluation in a production port.
2. For replay compatibility use Ordered. Mark the changing terminals and their elimination-tree ancestors, cache the interior factors through correction, and keep the same accumulation order, limiter, shunt and port paths. Abort on any guard crossing and reclassify next step.
3. Check coupled crane and E traces across worker counts, including tank depletion, rejected trials and short steps. Retain the optimization only where the complete step improves consistently. Compact needs a separate decision on pressure tolerances and replay hashes.

## Reproduction and sources

Use `./build.sh`, then `./build.sh run verify`, `./build.sh run closed` and `./build.sh run` separately. The wrapper checks one-minute load before each process and exits 75 at ≥6. The [harness](src/main.rs) uses four workers, the same fixed-size N stamps for the control, and six fresh 1,000-step samples per path per rig, once in each permutation of all three paths. Times include initial symbolic work, both Newton phases, port linearization, slider motion, fallback and commit. Hashing and inventory checks are separate. In the logs A denotes crane. The split counters give component steps, total border nodes, total elements outside the varying list, mask changes, crossing fallbacks, commit-phase fallbacks, other fallbacks and discarded iterations. Work counters give iterations, stamps, Newton factorizations and cumulative factor nanoseconds. Component timings overlap across workers.

The [lever 1 sources](../../network-solvers.md#2-the-ranked-list) describe compensation in IEEE Trans. PAS 88(4), 1969 and 90(6), 1971, and multilevel Newton with macromodeling in IEEE Trans. Circuits and Systems 26(9), 1979. The [original spike](../net/RESULTS.md) documents the source of the scene and the five local crates. No new dependencies or external code.
