# Spike N — exact hydraulic stamps

**The crane saved 24.4 µs per step (1.19×), E saved 7.3 µs (1.04×).** Fixed-size element kernels produced the same complete state as the generic solver in these runs. This is a modest gain within the 500 µs whole-machine step budget. The standalone crane has fewer actuators and different loads from the game. Its timing cannot be subtracted directly from the round 10 figure of 380 µs.

## One change

I chose lever 4 from [Network solvers](../../network-solvers.md#4-typed-structure-of-arrays-element-kernels-and-sparse-stamp-patterns). The crane's two-segment working lines leave only one interior hose node between nonlinear ports. Its open-centre sections and cross-piloted valves still need their nonlinear laws. A guarded Schur split would need to detect every regime crossing, preserve line-search residuals and support full port sensitivities. Typed stamping can cut work even at those boundary nodes and preserve the arithmetic order. This spike measures one lever, without claiming an upper bound on other methods.

The optional [fixed stamp](crates/kn-net-core/src/stamp.rs) specializes the existing element evaluation for 1, 2, 3, 4 or 6 terminals. Stack arrays replace dynamic scratch-vector preparation. The kernel scatters in the original row-major order, skipping zero matrix contributions for larger elements. It keeps repeated terminals, limiting, the true residual at the unlimited point, trial history, and the generic fallback for reference nodes. The linear cache, symbolic order, factor, step control, port sensitivities and commit are unchanged. All hose segments and both half-volumes remain. [Model reduction, proposal 2](../../model-reduction.md) changes transient storage when it lumps segments. Merging volumes can also change the number of independent cavity terms in [compress.rs](crates/kn-net-fluid/src/compress.rs).

## Measurements

Apple M4, four Rayon workers, release with thin LTO. Each entry is the median of six fresh 1,000-step runs at 240 Hz with alternating A/B order. Timing includes control, initial symbolic analysis, solve, mechanical-port linearization, slider update and corrected commit. Verification and hashing run separately. Iterations, element passes (stamps, including line-search trials) and numerical LU timings sum across components per step. Parallel factor times overlap and cannot be subtracted from wall time. Both paths use the same instrumentation.

| Hydraulic rig | Generic ms | Fixed ms | Speedup | Newton / step, both | Passes / step, both | LU µs generic → fixed |
|---|---:|---:|---:|---:|---:|---:|
| Crane | 0.150404 | 0.126043 | 1.193× | 23.366 | 26.549 | 32.16 → 32.41 |
| E | 0.179227 | 0.171961 | 1.042× | 17.614 | 19.548 | 42.93 → 46.50 |

[Final timing samples](final-timings.txt) started at one-minute load 5.91 and ended at 5.99. Crane ranges were 0.146–0.185 and 0.121–0.138 ms. E ranges overlapped at 0.168–0.201 and 0.144–0.187 ms, so its small median gain is uncertain. An [earlier run](pre-audit.csv) at starting load 3.54, before adding the separate closed-circuit diagnostic, gave 1.21× and 1.13×. An [intervening run](contention.txt) started at 4.83 and ended near 9, with some crane samples over 2 ms. It is excluded as a whole because of contention.

## Scope and evidence

The five crates were copied from the rebuild checkout at HEAD `cb97fbf`. Sources for the [bench](src/main.rs) are the rebuild's `kn-stress/src/scenes/hydraulics.rs`, `machine/oil.rs`, `parts.rs`, `kn-stress/src/rng.rs` and `docs/decisions.md` §25. Each line has its own tank fitting on the shared store.

- **E** has four 160-node groups, 1,680 hydraulic elements, 40 cylinders with 4 t slider loads, 504 hose segments, 104 valves, eight accumulators and four pumps. The directional schedules use seed zero and begin after two seconds.
- **Crane** has four 70-node banks, 508 elements, 28 working cylinders, 28 open-centre sections, 56 cross-piloted counterbalance valves and four pumps. Alternating 100/60 mm bores lift 4/1.2 t loads. Each bank selects a section every 0.55 s, with neutral intervals and reversal near the end.
- Both use a prescribed two-second shaft ramp to 160 rad/s and implicit vertical sliders with stops. They omit electrical drive dynamics, the multibody mechanism, winches and suspension. The measured peak absolute rod speeds were 0.644 m/s and 0.189 m/s for crane and E respectively.

## Accuracy

The [stock verification](verify.txt) and [closed-circuit verification](closed.txt) record each run. Every committed pressure was checked against the generic path with a 0.01 Pa absolute limit. Both paths completed without an unconverged step or short step. The hash is FNV-1a 64 over the concatenated outputs of `Network::write_state` after each of 1,000 commits. Each value repeated on two fresh runs of each path.

| Rig | Pressure samples | Max Δp | Max relative oil difference vs generic | State hash, both paths |
|---|---:|---:|---:|---|
| Crane | 280,000 | 0 Pa | 0 | `d435cdc322b8ac5e` |
| E | 640,000 | 0 Pa | 0 | `2422f3576a064be2` |

**The stock baseline itself misses 10⁻¹² absolute conservation.** Inventory includes the shared store once, compressed and cavitated hose volumes, both chambers of every cylinder and accumulator oil. Relative errors use initial inventory. The core adds a small flow to reference at every node for pivot stability and accepts residuals up to 10⁻¹⁰ m³/s per node. Integrated reference flows were 4.0670×10⁻⁹ m³ and 1.2534×10⁻⁸ m³ respectively. No correction was applied to the timed runs.

| Maximum relative drift over 1,000 steps, same for both paths | Crane | E |
|---|---:|---:|
| Stock inventory | 4.466×10⁻⁹ | 7.069×10⁻⁹ |
| Stock inventory plus integrated reference outflow | 1.011×10⁻¹¹ | 2.330×10⁻¹² |
| Separate closed-circuit audit | 1.074×10⁻¹³ | 4.720×10⁻¹⁴ |

The separate audit switches off the numerical reference shunts and tightens the flow tolerance to 10⁻¹² m³/s for both paths. It meets the absolute oil target with zero pressure difference between those paths and zero failures. This diagnostic changes the equations and stopping rule. Keep the core's pivot protection in production.

## Adoption and reproduction

1. Add the default opt-out hook in [Element](crates/kn-net-core/src/element.rs), the fixed-size destination helper and the dispatch before the generic nonlinear loop in [Component](crates/kn-net-core/src/network/component.rs).
2. Opt in Volume, Hose, Cylinder, Accumulator, Check, Relief, DirectionalValve, SectionalValve and Counterbalance. Keep each existing `eval` as the sole physics implementation. Leave the timers, inventory accessors and closed-audit switch in the bench.
3. Gate on full coupled A/E replay, pressure and oil comparisons, limiter and repeated-terminal cases, short-step recovery, and deterministic hashes across worker counts. Measure the actual coupled crane before assigning a budget saving.

From this directory run `./build.sh`, then `./build.sh run`, `./build.sh run verify` and `./build.sh run closed` separately. The wrapper checks load before each invocation, exits 75 at load ≥6 and keeps the release target local. The first command builds only this workspace.
