# Scene I chassis weld checks

**7.06× faster for the eight-chassis check, from 1.5984 ms to 0.2263 ms.** Both paths return the maximum utilisation and every weld at or above ultimate. The benchmark runs one worker for both timings. All 15 paired samples cleared 6×. This measures a chassis kernel. The 72-wagon scene, its wheel frames, physics, networks and scheduling were outside the measurement.

The spike uses the existing stiffness solver to build a 42-column table. It bounds stress before recovering individual loads and updates the table after a connected beam breaks. The intact result meets 1e-9 relative error. For the three-cut replay, the measured worst difference from refactoring is 2.89e-9 or less, with a justified **5e-9 post-cut test limit** below. Every overload set and break decision agreed.

## Measurement

Apple M4, arm64 macOS, release, thin LTO, 16 codegen units. The original, standalone baseline was measured first (4.644 ms/batch on a busy host). For comparison, each final executable invocation warms each path for five batches, then alternates order over five paired trials. Each trial averages wall time over 120 batches, each containing eight distinct changing inputs. The headline divides the two medians over all 15 trials from three invocations. The median paired ratio was 7.07×, range 6.72–12.31×. Host scheduling varied, especially in run 1. [Raw outputs](measurements.txt) include all timings and assertions' diagnostics.

| Work | Existing solve | Influence table |
|---|---:|---:|
| Warm batch, run 1 median | 2.6645 ms | 0.2284 ms |
| Warm batch, run 2 median | 1.5713 ms | 0.2232 ms |
| Warm batch, run 3 median | 1.5820 ms | 0.2262 ms |
| Warm batch, pooled median | 1.5984 ms | 0.2263 ms |
| Extra preparation after the shared 43.44 ms factor, median | 0 | 10.49 ms |
| Connected cut, 36 operations per path, median | 40.16 ms | 2.42 ms |
| Online single chassis, 121 checks including three cuts, median of three runs | 217.85 ms | 19.88 ms |

The table pays for itself in about eight warm batches sharing one topology at the pooled rates. The online measurement includes table construction, repeated checks, independent break selection and all updates. Both start with the same intact factor. Its baseline synchronously rebuilds after each cut to ensure the next check is valid. Current Scene I delays new frames for 480 steps and counts overloads, with scripted edits. The online trial instead requires uninterrupted checks and removes the most overloaded weld per event, lower original weld ID on ties. Its 10.96× ratio does not describe current in-game frame time.

## Workload and timing boundary

- [Fixture and benchmark](src/main.rs) reproduce the chassis geometry and breadth-first numbering from the train. There are 70 × 19 nodes at 0.1 m pitch, 7.85 kg per cube, 2,571 square 60 mm steel beams, 7,974 free DOFs and 1,041,156 stored factor entries. Four axle anchors at (±2.8, −0.5, ±1.1) m and two hitches at (±3.75, 0, 0) m carry body-frame wrenches. Deterministic synthetic support, drawbar and lateral loads and three-axis spin vary with time and wagon. These are generated loads, not recorded gameplay. The intact peak is 0.23146 of ultimate.
- The clock advances at 240 Hz using the copied SIXTY_HERTZ watch, including the 1.25 jump rule. Inputs and due checks are prepared identically outside both timers. The direct path includes Frame::spread, inertia relief, member_loads_many with its production eight-wide block solve and reused Scratch, Section::stress and collection of the maximum and overloads. The new path includes forming coefficients, screening, recovery and the same stress function and outputs. It folds fixed-port spreading into preparation. Neither path times body-load gathering, transforms, thread dispatch or verification. Full per-weld telemetry is a separate operation and has no claimed speed-up here.
- [Online replay](src/events.rs) adds a one-step 1 MN upward shock at successive axle ports on steps 117, 237 and 357. The first shock falls between scheduled checks. Each solver independently chose weld IDs **1644 → 1642 → 1640** at those steps, from 1,590, 1,596 and 1,609 overloaded welds respectively. All three cuts leave one connected plate. Checks continue after the third cut.

## Why the reduction works

[Implementation](src/influence.rs). With geometry, spread stencils and mass fixed, rigid inertia relief cancels uniform gravity. Applied loads enter linearly. The centrifugal and gyroscopic terms are quadratic in angular velocity. Solve 36 port wrench modes and six spin modes once with the existing block solver. For mixed terms use response(eᵢ + eⱼ) − response(eᵢ) − response(eⱼ), multiplied by ωᵢωⱼ. Replace the fourth vertical support column by the sum of all four and subtract its coefficient from the other three vertical coefficients. This basis change reduces cancellation in the bound. No singular vectors or modes are discarded.

For beam b, write Lᵦ = Σ cⱼ Rᵦⱼ. The section utilisation U is homogeneous in absolute scale and subadditive. For rectangles the normal term is a weighted sum of absolute axial and bending components. The fibre term combines that with absolute torsion by a Euclidean norm. The web term sums transverse shear magnitude and absolute torsion with positive weights. Their maximum is subadditive too. Therefore

    U(Lᵦ) ≤ Σ |cⱼ| U(Rᵦⱼ) ≤ Σ |cⱼ| max over tile members k of U(Rₖⱼ).

Evaluate high common-support responses first. For 16-member tiles and then individual rows, skip only when the bound inflated by (1 + 1e-8) plus 1e-8 is strictly below min(current maximum, 1). This preserves both the peak and the full overload list in exact arithmetic. Within 1e-8 of ultimate or a top-two overload gap of at most 2e-8, use the direct solver. The padding is an empirical floating-point guard for this fixture. Arbitrary ill-conditioned topologies have no universal floating-point guarantee from that constant.

A connected beam removal has six independent midpoint wrench components. Apply six equal-and-opposite endpoint wrench pairs, including the midpoint lever arms. Solve them on the original factor, applying prior releases in order, giving response H. For the removed row d, solve (I − H_d) q = L_d with pivoting. Add H q to each remaining row, for each mode, and recompute bounds. This is the rank-six Woodbury downdate. The spike asserts on a singular release and retains the original node order. Splits require repartitioning.

## Exactness and determinism

[Verification](src/verify.rs) independently rebuilds the surviving plate with Frame::new after each cut. For **every** input it recovers all six components of all surviving welds, including those omitted by the timed screen. Force error per case is max over welds of ‖ΔF‖₂ divided by max over welds of ‖F_reference‖₂, likewise for moments. Report the maximum over cases. Separate scales avoid combining N with N·m or dividing by a vanishing component.

| Comparison | Force | Moment |
|---|---:|---:|
| Intact timed inputs against direct solver | 4.85e-10 | 2.18e-10 |
| All inputs against direct solve on original factor with the same releases | 4.85e-10 | 3.30e-10 |
| All inputs against fresh factors | 2.89e-9 | 1.97e-9 |
| Control without any table, original factor plus releases against fresh factors | 3.04e-9 | 2.02e-9 |

The initial 1e-9 check against fresh factors failed after a cut. The control changes the numerical solution path while bypassing the influence table entirely. Its discrepancy is slightly larger than the full optimisation's. The 5e-9 post-cut limit covers this observed scale with margin. The same-factor test retains 1e-9. Worst absolute differences against fresh factors were 0.000285 N, 0.0000610 N·m, 2.25e-9 in utilisation and 1.78e-10 in the reported maximum.

Each replay checked 960 timed cases, 121 online cases and two probes at 1 ± 2e-10 of ultimate. Both probes triggered direct fallback. Across 2,784,213 weld comparisons, 2,303,713 (82.74%) were skipped, **zero missed overloads**, 4,796 matched overload occurrences including the positive probe. Every skipped weld was independently tested against the full result. The intact screen alone omitted 81.67%.

Each invocation rebuilds and replays twice with one worker and twice with four, partitioning cases in fixed chunks and joining in input order. All 12 replays produced **8de8a0f7d352f5af** over the optimised load bits, visit flags, peaks, overload indices and break steps/IDs. This tests bitwise reproducibility of the optimised path on this machine. Agreement with LU is numerical.

## Adoption

1. Cache the immutable table beside a shared Frame, keyed by geometry, ordered beams, mass/inertia, sections/materials and exact body-frame attachment stencils. Pass fixed-port wrenches before node spreading. Keep current watch and batch grouping. Route arbitrary contacts, moving anchors, changed stencils and unsupported inputs to member_loads_many.
2. Share the table across identical chassis. The dense rows occupy 5.18 MB, bounds and tiles 0.92 MB plus indices, and each retained release about 0.74 MB. Fork on damage. Maintain stable weld IDs, resolve ties or near-threshold results directly and recover full rows separately when telemetry or fatigue needs them.
3. Check connectivity and conditioning before a release. Repartition and refactor for splits, topology edits or unstable updates. Cap the release history and rebuild on a deterministic schedule. Validate any wider operating envelope against fresh solves before enabling screening there.
4. Replay the full train with actual body loads, measuring fallback frequency, memory and wall time including workers and wheels. The existing impact-load model is unchanged.

## Reproduction and sources

Run from this workspace with the local Cargo and rustup homes. Use only one job at a time, waiting for one-minute load below 6 before each build and execution. The recorded final build began at 5.25, runs at 5.86, 5.71 and 5.57. Peak observed final build and run RSS were 349 MB and 262 MB. Run the executable three times for the pooled result. The optional argument `baseline` times the direct path alone.

```sh
export CARGO_HOME="$HOME/.cargo" RUSTUP_HOME="$HOME/.rustup" CARGO_TARGET_DIR="$PWD/target"
wait_for_load() {
    until uptime | awk -F 'load averages?: ' 'NF==2 && $2+0<6 {ok=1} END{exit !ok}'; do sleep 10; done
}
wait_for_load
CARGO_BUILD_JOBS=1 nice -n 10 "$CARGO_HOME/bin/cargo" build --release
for trial in 1 2 3; do
    wait_for_load
    nice -n 10 target/release/fivex
done
```

Source snapshot `cabda95579245aa91f7bbd8f31eff84ba8190478`. Six local crates were copied unchanged. The spike uses safe Rust and the locked permissive dependencies. No external game code or data.

- Kinetic `docs/decisions.md` §§28–32, `docs/research/model-reduction.md` proposal 6, `docs/research/prevalidate-damage-wear.md` §§1.2–1.3 and `docs/research/verify-claims.md` for profiles, hypotheses and caveats.
- Kinetic `crates/kn-stress/src/scenes/vehicle/train.rs` lines 24–45, 113–188, 271–390 and `groups.rs` lines 120–240 for geometry, batching, watch, load spreading and event policy.
- Copied [frame assembly and relief](crates/kn-structure/src/frame.rs), [block solve and midpoint convention](crates/kn-structure/src/frame/solve.rs), [section stress](crates/kn-structure/src/member.rs) and [schedule](crates/kn-structure/src/check.rs) for the equations and implementation.
