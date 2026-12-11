# Spike A-1000 on Apple M4

**The best mean was 1.224 ms per 240 Hz step on one thread and 1.273 ms with a 10-thread pool.** Four steps cost 4.896 and 5.092 ms respectively. The fastest run took **4.90 times** the 0.25 ms budget. Even eliminating all free motion and Ω work would leave about 0.638 ms. The two measured loop-block phases alone took 0.255 ms.

The 10-thread best used the serial solver inside the pool. Actually splitting the articulated-body passes across workers took **1.707 ms**. I kept the specialised serial path as the default. The 0.012 ms advantage for partitioning on one thread is too small to count on.

## What ran

One anchored tree, one island, 994 dynamic bodies. The fixed base supports a sliding steel head on a passive spring and damper (1.8 × 1 × 1 m, 10⁸ N/m, 5 × 10⁶ N·s/m). Both the first arm pin and the first cylinder attach to this moving head. This puts all the hydraulic loops in the same tree.

- The vertical boom uses the 30 steel sections, 30 pinned cylinder and rod pairs and 5,000 kg ball-jointed load from S2. All 30 prismatic drives use 10⁷ N/m and 10⁵ N·s/m. The alternating mounts and 1.2 m pin separation follow Spike R.
- Each section carries 21 hinged links with three short forks of three links each. These 900 passive steel links measure 0.025 × 0.13 × 0.025 m. They start slightly inclined and swing under gravity. The deepest path has 52 moving bodies.
- Two 0.12 × 10 × 0.12 m steel legs slide at the tip and settle against the plane at y = 0, initially moving down at 0.1 m/s. Only the legs have collision geometry. Eight ground points were present per step, with positive total ground reaction on all 1,200 steps. Peak penetration was 0.174 mm at 1 + 1 sweeps.
- Steel density 7,850 kg/m³, gravity 9.81 m/s², Coulomb friction 0.8. Box and cylinder inertias follow the geometry. All bodies are integrated every step. There is no self-collision, sleeping, rope solver, fluid network or rendering. The hinge rigging represents a particular mostly planar workload.

The benchmark holds for 480 steps, ramps all cylinder targets by +5% over 480 and holds for another 240. It times every World::step call, including collision detection, island setup and write-back. Scene construction, target setting, energy measurements and hashing are outside the timers. All runs use one 240 Hz substep, the inherited adaptive RK4 microstep bound, Ω batching, exact dense loop blocks, position projection and Gauss-Seidel contacts at 60 Hz with damping ratio 4.

## Profile and three experiments

Before optimisation the first single-thread run took 1.619 ms. Free motion and Ω consumed 0.763 ms, loop solves 0.259 ms and loop assembly 0.147 ms. The subsequent comparisons below use one final release binary with the same timers across variants. Entries are mean ms per step over a full run, with the worst single step in parentheses.

| Cumulative change | 1 thread | 10 threads | Effect |
|---|---:|---:|---|
| Generic, 4 biased + 1 relaxing | 1.552 (14.970) | 1.510 (4.577) | Control |
| 1. Reduce to 1 biased + 1 relaxing | 1.377 (8.491) | 1.432 (2.219) | 0.175 ms saved on one thread, 11.3% |
| 2. Specialise hinge and slider kinematics | 1.236 (1.609) | 1.273 (3.025) | Another 0.141 ms saved on one thread, 10.2% |
| 3. Partition the ABA passes | 1.224 (1.896) | 1.707 (7.612) | 1.0% faster on one thread, 34.1% slower on ten than the best serial run in that pool |

The specialised serial path had a repeat of 1.246 ms on one thread. Its three 10-thread means were 1.451, 1.276 and 1.273 ms. The first included an 18.846 ms step. The table shows the best complete-run mean for each configuration. The earlier implementation of the split also lost on ten threads (1.611 ms against 1.284 ms). Scheduling noise affects individual runs. There was no core pinning.

1. The original profile charged almost all sweep time to exact loop solves. Reducing the biased sweep count reduced repeated solves. An intermediate 2 + 1 run took 1.512 ms against the initial 1.619. S3 passed at both reduced settings. The 1 + 1 stack has 1.8 mm of margin to the 10 mm limit.
2. Forward kinematics records the one-column motion subspace for a hinge or slider. The free-motion and momentum passes reuse it. Only ball joints need the parent rotation for the rotation-vector update. The solver retains its previous subspace through position projection. The trajectory matches generic 1 + 1 exactly.
3. The topology planner finds a 92-link trunk and 16 disjoint jobs of up to 60 links by validating parent indices. It uses the same cuts at both thread counts. Each job computes outward velocities and inward inertias, then the trunk receives every boundary contribution in original reverse link order. A second parallel pass propagates accelerations. There are two parallel dispatches per ABA evaluation. The 10-thread slowdown falls mainly in free motion and momentum projection. Scheduling and synchronisation are plausible costs given the small jobs and 5.23 s of system CPU time over 2.15 s elapsed. No further optimisations were tried.

### Profile in ms per step

| Phase | Control 1 | Best 1 | Best 10 | Split 10 |
|---|---:|---:|---:|---:|
| Detection, drives and islands | .015 | .014 | .015 | .016 |
| Free motion, held forces and Ω | .712 | .586 | .611 | .952 |
| Row preparation including blocks | .246 | .237 | .245 | .245 |
| Warm start | .004 | .004 | .004 | .006 |
| Biased sweeps | .232 | .085 | .088 | .091 |
| Positions and projection | .097 | .097 | .101 | .102 |
| Relaxing sweep | .056 | .056 | .058 | .058 |
| Momentum, velocity sync and store | .189 | .146 | .151 | .237 |
| Write-back | <.001 | <.001 | <.001 | <.001 |
| **Step wall time** | **1.552** | **1.224** | **1.273** | **1.707** |

Nested timers below are included above. Sweep totals also include final tree flushes. Projection stays in the positions phase. Rounding and timer overhead account for small differences.

| Included work | Control 1 | Best 1 | Best 10 | Split 10 |
|---|---:|---:|---:|---:|
| Contact detection | .008 | .008 | .008 | .009 |
| Loop block assembly | .146 | .140 | .145 | .145 |
| Loop block velocity solves | .258 | .115 | .119 | .122 |
| Contact sweeps | .007 | .002 | .002 | .003 |

## Accuracy and determinism

Max pin gap across all 30 loops and all steps was **6.814 × 10⁻¹¹ m** against the 10⁻⁶ m limit. The final tip was 0.1634 m from the rigid kinematic target, including head deflection. The largest residual actuator length error was 0.0244 m and the tip was still moving at 0.0898 m/s. Finite PD compliance allows tracking error even with closed pins.

Kinetic plus gravitational plus spring energy never exceeded its starting value in either constant-target hold. Peak gains were **0 J and 0 J**, with net changes of −9,715 J and −285.1 J. This checks energy against the start of each hold, as in S2. During the ramp the actuators supply work.

For 1 + 1, the final state hash was `06aec978d1b41c86` and the digest of all 1,200 per-step hashes was `c186a921bbd3098c` for generic, specialised and split runs on both thread counts. The 4 + 1 control matched across threads too, with `c3020b29cea2f797` and `6b23de56169860ef` respectively. The state hash covers body poses, linear and angular velocities, joint coordinates and rates, and joint, coupling and contact impulses. The sweep change changes the physical trajectory slightly.

All S3 tests passed at 1 + 1 on both thread counts, with matching hashes, including a rerun with splitting enabled. The small S3 trees take the serial fallback. The large machine exercises the parallel path.

| S3 test | Measured error or response | ms, 1 / 10 | Final hash |
|---|---|---:|---|
| Pendulum | 2.010311 s, 0.0212% error | .0012 / .0012 | `0235898ae31c7378` |
| Locked gears | 270.0000 N·m, 0.000000% error | .0072 / .0073 | `a2d11c546e019c71` |
| Whipping chain | 0.001044% peak rise within 0.1% tolerance, 8.882 × 10⁻¹⁶ m gap | .0934 / .0958 | `b8a0d3de1bac443d` |
| 10,000 mass ratio | 0 J gain, 0 m gap | .0568 / .0575 | `1a03e8542f637368` |
| Swinging mass ratio, extra | 0% gain, 4.578 × 10⁻¹⁶ m gap | .0561 / .0564 | `f77ea2e83247e349` |
| Stack | 8.2 mm drift, lateral below printed precision | .0182 / .0186 | `e8e397b38f6ea980` |

## Reproduction

Apple M4, four performance and six efficiency cores. Safe Rust, f64, Rayon, release with thin LTO and one codegen unit. A scan of the release disassembly found no fused multiply-add instructions. Peak benchmark RSS was 10,551,296 bytes (10.06 MiB). The scripts check the one-minute uptime load before each build and run, below 6 for builds and single-thread runs and below 4 for ten threads. They set silent mode and run one process at a time.

From this directory, run `./bench.sh build` then `./measure.sh`. The latter writes the comparison and S3 logs under `bench/` and checks hashes. For an individual run use `./bench.sh 1` or `./bench.sh 10`. Add `--split` for parallel ABA, `--generic` for the unspecialised solver or `--generic --biased 4` for the control. Use `--scene s3` for accuracy. The final comparison logs use the .log extension. The initial profiling runs use .txt.
