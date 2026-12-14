# Scene C | 8.82× faster at 13,464 cables

The harness took **1.8313 → 0.2077 ms per step** at ×6. Four 240 Hz network steps now take **0.831 ms on average** out of the 8 ms whole-simulation frame budget. The largest measured warm step was 0.3518 ms. All 3,051 fuse events matched over six seconds at ×6, as did all 501 at ×1. Agreement with the general solver is to its electrical tolerances. Replays of the new solver match bit for bit across thread counts.

## Cost

| Scale | Cables | Before, mean ms | After, mean ms | Speed-up | Worst warm ms, before → after | Largest first step ms, before → after |
|---|---:|---:|---:|---:|---:|---:|
| ×1 | 2,244 | 0.4248 | 0.0541 | 7.85× | 1.2364 → 0.1490 | 3.72 → 0.647 |
| ×6 | 13,464 | 1.8313 | 0.2077 | 8.82× | 2.6372 → 0.3518 | 13.24 → 2.785 |

[Raw timings](final-timings.txt) cover four interleaved pairs per scale, alternating order, 240 warm steps and 720 measured per run, seed 1, ten Rayon workers, Apple M4, release with thin LTO. No exclusions. Before is the [prior spike](../elec/RESULTS.md) with its **fast** settings, including its normal phase timers. After is the typed **bus** path, timed around one parallel solve and commit. Both exclude controls, scene creation and verification. The typed conversion is paid during setup. At ×6 setup took 3.55–3.74 ms including construction of the source scene. The first solve is reported separately above. Run means at ×1 varied from 0.3628 to 0.5432 ms before and 0.0526 to 0.0559 after. At ×6 even the fastest before run divided by the slowest after gives 1.7737 / 0.2226 = 7.97×.

## Where the time goes

[Profile](profile.txt) of the prior fast path. Work counts are totals per measured step across all zones. Factor calls and actual numeric LU runs are counted separately. A stamp pass includes the cached matrix multiply on later iterations. A full linear pass evaluates linear elements afresh.

| Per step | ×1 | ×6 |
|---|---:|---:|
| Zones solved | 44 | 264 |
| Newton iterations = factor calls = stamp passes | 137.51 | 819.58 |
| Numeric LU runs after cache hits | 137.45 | 819.43 |
| Full linear element passes, summed over zones | 44.43 | 266.19 |
| Line-search retries / short steps | 0 / 0 | 0 / 0 |
| New path, scalar bus solves across zones | 155.61 | 926.90 |
| New path, sparse factorisations | 0 | 0 |

Each path also commits every element once per step. The extra [profile probes](profile.patch) were removed for timing. Phase times below include warm-up and give means in ms. The prior harness labels some counters as ms and labels the inclusive solve as “rest”. Neither is added to the phase totals.

| Phase | ×1 | ×6 |
|---|---:|---:|
| One worker, stamp / LU / triangular solves | 0.521 / 0.324 / 0.206 | 3.381 / 2.009 / 1.266 |
| One worker, element commits | 0.279 | 1.641 |
| Ten workers, summed zone time / longest zone | 1.939 / 0.120 | 12.445 / 0.177 |
| Ten workers, parallel Newton wall | 0.292 | 1.362 |
| Ten workers, scatter and report / port lines | 0.010 / 0.011 | 0.071 / 0.049 |
| Ten workers, element commits | 0.088 | 0.317 |

At ×6 the parallel Newton pass takes 1.362 ms against 1.245 ms of summed work divided by ten. The average maximum individual zone time is just 0.177 ms. The critical path runs through several zones per worker, a join, serial scatter/report, port processing and a separate commit pass. Another scheduling change would leave almost all that work in place. The zones already share only the reference node. There is no cross-zone bus matrix.

## What changed

[Implementation](bench/src/bus.rs) uses scalar Schur elimination inside each zone. The [scene constructor](bench/src/scenes.rs) supplies the actual elements and initial switch states. Each zone owns its state. A single parallel pass solves, back-substitutes and commits it in a fixed order.

For a parent at voltage V feeding a child at U, write the branch current as g(V − U) + b and the child demand as G U + B. Equating them gives

    U = [g V + b − B] / (g + G)
    I = [g G V + G b + g B] / (g + G)

Store the first affine map for back-substitution and send the second up the tree. The product form avoids subtracting nearly equal conductances. Include the [electric shunt](crates/kn-net-core/src/element.rs) at each node using its original diagonal, including the current diode slope. The two relay paths couple through committed state. They reduce separately within a step.

1. Reduce the supply and linear branches once per step. Solve each thermal row directly from the preceding cable heat and temperature using the [backward-Euler heat law](crates/kn-net-heat/src/elements.rs). Cable resistance still uses its previous temperature.
2. Recompute only live rectifier branches at each Newton iteration using the [original diode law](crates/kn-net-dc/src/diode.rs). Sum the affine currents in fixed order and solve one scalar bus equation. Disconnected passive diode loads have the zero solution. Use the previous drop or a 0.85 V starting point, cap the next linearisation point at 1 V and require every drop correction ≤ 1 nV. The largest measured count was eight iterations per zone. The timed path uses no latency, multirate updates or lamp approximation.
3. Recover every node, then use the [original element commits](crates/kn-net-dc/src), including lamp substeps, relay timing, motor history and fuse protection. Only the scalar maps and active diode list are temporary.

## Accuracy and conservation

[Audit code](bench/src/bus/audit.rs) and [every-step results](verify.txt). Each scale ran 1,440 steps against the original default solver at 240 Hz. The audit checks all terminal identities, all nodes, every device current including both relay paths, fuse state and trip duration, relay state and switch state. The baseline can stop with 1 µA KCL error and a 0.1 µV plus relative Newton correction. Comparison limits are 1 µA and 0.12 µV, allowing the relative term at nominal battery voltage. The current limit is 0.2 parts per million of the smallest 5 A fuse rating. Discrete events must agree exactly.

| Maximum absolute difference or event count | ×1 | ×6 |
|---|---:|---:|
| Nodes checked per step | 10,623 | 63,751 |
| Voltage | 0.09994 µV | 0.09998 µV |
| Current | 0.99656 µA | 0.99646 µA |
| Cable temperature | 5.91e−11 K | 9.02e−11 K |
| Filament temperature | 1.75e−6 K | 2.63e−6 K |
| Battery charge | 1.40e−9 C | 2.22e−9 C |
| Fuse events, identical devices, steps and trip durations | 501 / 501 | 3,051 / 3,051 |

Before commit the audit restamps each original element at the recovered potentials. Worst KCL residual across both scales was **1.52e−11 A or less** including shunts. The worst thermal residual was 2.01e−9 W or less. Each audit below uses the discrete model's own accounting.

| Relative error over six seconds | ×1 | ×6 |
|---|---:|---:|
| Sum of absolute battery charge errors divided by gross charge drawn | 7.52e−11 | 7.57e−11 |
| Sum of absolute zone energy errors divided by gross source work | 7.81e−15 | 8.03e−15 |
| Net cable heat balance error divided by supplied heat | 9.04e−15 | 2.03e−15 |

Battery charge change is checked against I Δt. Source EMF work pays for internal I²R, every other electrical terminal's signed V I work and numerical shunt losses. The heat audit checks C ΔT against Δt times prior I²R less convection at the new temperature. These are electrical and cable energy balances. The lamp's internal thermal integrator and the coil's substep energy are outside that boundary.

The new solver's every-step binary state hash includes node potentials, element history, hidden timers and RNG state in fixed order. Two runs each at one and ten threads produced **dff6f9c6aa78d8cd** at ×1 and **9bbcbdfa2ea0c950** at ×6. Hash equality is a replay requirement within the new solver. Its arithmetic order differs from sparse LU.

## Fuzzer and tests

- [Copied tests](tests-default.txt) and [tests with the fallback change](tests.txt) passed, 34 each including the 33 copied tests and a new radial comparison over seeds 7, 42 and 101.
- The [copied circuit fuzzer](bench/src/fuzz.rs) generates arbitrary graphs. It exercises the general fallback. [Results](fuzz-results.txt) are **300/300** passing for the opt-in `fresh` fallback over 240 steps each. All 299 successful baseline runs finished bit-identically. Baseline seed 200082 fails at step zero. Its stopped state compared with a completed 240-step run accounts for the large maxima in the raw log.
- The [separate fallback fix](crates/kn-net-core/src/network/component.rs) keeps restamping linear elements after a cached stamp passes the residual test but fails the step test in the last fifth of the iteration budget. This prevents alternating cached and fresh rounding on the failing circuit. No tolerance or iteration limit changed. The harness benchmark does not enable this fix.

## Adoption recipe

1. Put an opt-in typed zone behind the DC harness builder. Validate the actual radial graph, element parameters, 240 Hz step, fixed motor motion and isolated heat nodes. Use typed accessors for conductances. The spike trusts the scene's construction order and constants.
2. Keep one authoritative zone state with stable handle-to-slot mappings. Rebuild on topology changes and route unsupported graphs to the general solver. The spike reads a fresh scene once and owns its outputs thereafter. Generic handle synchronization is outside the measured cost.
3. Run the scalar reduction and commit per zone with fixed summation order. Before adoption, route nonfinite results or exhausted Newton budgets to the existing solver before committing the affected zone. The spike fails loudly on nonconvergence.
4. Gate the change on the above every-step tolerances, protection log, replay hashes and timing. Review the general fallback fix independently.

## Reproduce

From this directory, run each command separately. The wrapper sets silent mode, local target, one build job, nice 10 and refuses 1-minute load ≥ 6. The optional profile script temporarily applies and reverses the probes. Build again after profiling to restore the timing binary.

```sh
./profile.sh
./build.sh
./measure.sh
./verify.sh
ELEC_FAILS=1 RAYON_NUM_THREADS=2 ./build.sh run fuzz - fresh 200000 300
./build.sh test --workspace
KN_SPIKE=fresh ./build.sh test --workspace
```

Source basis is the copied electrical spike and its [general Newton solver](crates/kn-net-core/src/network/component.rs). The elimination above follows directly from current balance. No new dependencies or external implementation code.
