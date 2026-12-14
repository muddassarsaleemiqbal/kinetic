# Scene A joint blocks

**The axle equality solve for the Schur complement cleared 5×. The full joint-block phase reached 1.56×.** In the coupled crane, solving the seven right-hand sides of each axle's equality system took 18.03 → 2.60 µs per physics step across all six axles (6.94×, one worker). All block work together took 502.40 → 322.83 µs. With phase timers enabled, whole physics took 1.225 → 1.030 ms. [With profiling compiled out](unprofiled.txt), four paired trials measured **1.166 → 0.999 ms** (1.17×). The 5× target for all blocks would require 100.48 µs. Even the two optimized velocity sweeps alone took 124.86 µs.

## Measurement

Apple M4, arm64, release, thin LTO, 16 codegen units, safe Rust. [The harness](crates/kn-stress/src/bin/blocks.rs) builds the real coupled `Kind::Machine` from the copied core at `101b352898ab75d7cb7adf24020a17da101e958f` (scale 1, seed 1). This revision reports **245 moving parts** and 290 non-weld joints. This exceeds the supplied 224 by 21. The copied revision includes the cylinder and strut crosses added in `94198dd`. The scene still has 238 joint rows in 12 blocks. See the core's decisions §§31–32, the [machine](crates/kn-stress/src/scenes/machine.rs), [axle builder](crates/kn-stress/src/scenes/machine/axles.rs) and [counting rule](crates/kn-physics/src/world/readout.rs).

Each sample starts a fresh crane and averages 480 steps at 240 Hz, including the first step. Timing excludes construction and hashing. Dense and optimized modes share one binary, phase instrumentation and scene. Both group contiguous runs of 28-row blocks for timer attribution. The dense path retains the original serial arithmetic. Four pairs per invocation alternate order. The table divides independent medians over [12 pairs on one worker](measurements.txt). No outliers were removed. The paired axle solve ratio ranged from 4.99× to 7.12×, median 6.92×. One pair ran slower overall on the optimized path. Independent medians need not sum exactly.

| Work, µs per step | Dense | Optimized | Speed-up |
|---|---:|---:|---:|
| Prepare blocks | 218.86 | 127.93 | 1.71× |
| Both block sweeps | 180.55 | 124.86 | 1.45× |
| Project blocks | 100.87 | 69.91 | 1.44× |
| **Sum per sample** | **502.40** | **322.83** | **1.56×** |
| **Whole physics** | **1,224.74** | **1,030.30** | **1.19×** |

The following timers are nested. Adding them to the totals would double count work.

| Included work, µs per step | Dense | Optimized | Speed-up |
|---|---:|---:|---:|
| Six axle matrices including reduction | 125.45 | 64.02 | 1.96× |
| Reduction across all blocks, including factorization | 66.64 | 32.13 | 2.07× |
| Six axle solves for W only | 18.03 | 2.60 | 6.94× |
| Sweep velocity terms | 47.52 | 14.97 | 3.17× |
| Sweep dense solves and active sets | 56.15 | 41.34 | 1.36× |
| Projection displacement, excluding final refresh | 73.44 | 39.50 | 1.86× |

[Four more pairs with six workers](measurements-6.txt) gave 509.75 → 316.67 µs across blocks (1.61×) and 1.127 → 0.909 ms for physics (1.24×). Six axle preparations took 125.63 → 42.95 µs wall time. Only independent preparation runs concurrently within these blocks. Per-block timers inside parallel preparation sum worker times. The outer preparation, sweep and projection timers include scheduling and the final pose refresh. Physics uses the scene's own split, excluding networks, coupling and control.

## Structure and exactness

[The matrix dump](pattern.txt) lists each block, its support size, row owners and links. Four blocks have 6 rows, one has 9, one has 37 and six have 28. The 37-row block retains the whole-block fallback for dependencies across the partition. Each axle has 19 links on its paths, seven three-row closures and seven scalar stop/friction rows. The loops share a moving carrier. After articulated elimination every axle has **784/784 nonzeros**, including all 441 equality entries. Half-bandwidth is 27 under any symmetric permutation. Treating the wheel stations as independent or discarding small off-band entries changes the equations.

The useful structure is repeated signed columns. Each strut has a lower stop and friction on the same slider. Steering has a lower stop, upper stop and friction. The seven columns against the equalities are `[a,a,b,b,c,−c,c]`. There are 24 distinct full response columns up to sign. [The reduction](crates/kn-constraint/src/block/reduce.rs) checks the actual columns and [solves three right-hand sides together](crates/kn-constraint/src/dense.rs) for `W = A_EE⁺ A_EI`, using the substep's current regularized factor. Each triangular dot product retains its summation order. The three-column result represents all seven columns. A mismatched layout, rank loss or zero in the negated solution falls back to separate solves. The seven bounds, diagonal regularization, rank checks, minimum-norm projection and active-set order stay separate. `axle.W` includes checking, gathering, both triangular substitutions, diagonal division and storing W. Factorization and multiplication into the Schur complement are outside this timer.

[Validation](validation.txt) used a separate dense and optimized run, comparing raw float bits at every step. All 3,446,400 entries of the block matrices and expanded axle W matrices matched. All 309,000 scalar impulses and projection corrections in 16,335 calls matched, so relative error for every nonzero impulse was zero and zeros matched exactly. All 4,992,000 pose and velocity scalars and 480 [world and network hashes](crates/kn-stress/src/stage.rs) matched, with no physics faults. The original unmodified probe, both paths, and every repeated one- and six-worker trial ended at `7779edaa448383f8`. Evidence covers this trajectory and machine. No bitwise guarantee across architectures is inferred.

[Release tests](tests.txt) passed across all 20 crates with the optimized path enabled by default. All 227 enabled library tests and the units doctest passed. The existing three ignored cases stayed ignored (two known failures marked #43 and #59, and a manual reduction tool). No assertions were relaxed. Three rope test fixtures initialize the added path field.

## Adoption

1. Port the signed-column check, compact W storage and three-column substitution together. Use the general solve on any failed guard. The 6.94× kernel saves about 15 µs of the original 502 µs. Keep numerical factors local to one substep because the moving geometry changes A.
2. Use [per-block scratch and sorted ancestor paths](crates/kn-constraint/src/block/path.rs) for matrix assembly. Skip untouched inward paths, propagate out to every observed link, reuse signed slider responses and accumulate tree contributions in source order. Keep the compact pivoted LDLᵀ's first-tie policy, dependence thresholds and null basis. Collect independent blocks in original order. Cache pending velocities only until the block applies impulses.
3. Port [projection](crates/kn-constraint/src/project.rs) with [the articulation update](crates/kn-articulation/src/rk4.rs) and [path refresh](crates/kn-articulation/src/kinematics.rs). On large trees the inward pass visits only the support. Refresh ball-joint parent frames after each displacement, then the next block's read paths on demand. Run full forward kinematics once before contact projection. **A whole-tree outward response remains** because each impulse changes the free root, every branch can change its coordinates, and the next block reads the resulting pose. Combining impulses would change sequential projection and quaternion updates.
4. Keep the comparison hooks in the spike. In the core, validate the same trace and rank-deficient and rope tests before enabling these paths. The copied workspace contains the 20 transitive local crates from the pinned revision under [Apache-2.0](LICENSE-APACHE). No external solver code was added. Algorithm sources are the copied [articulated impulse response](crates/kn-articulation/src/sparse.rs), [pivoted factor](crates/kn-constraint/src/dense.rs) and [Schur reduction](crates/kn-constraint/src/block/reduce.rs), including their references to rigid-body dynamics §§7.3 and 10.2 and matrix computations §§3.2.11 and 4.2.8.

## Reproduction

Run from this directory on the benchmark host. [The launcher](run.sh) checks one-minute load before launch, uses one build job, keeps the target directory local and defaults to one worker.

```sh
./run.sh build --features profile
./run.sh pattern 1
./run.sh check 480
for trial in 1 2 3; do ./run.sh pair 480; done
RAYON_NUM_THREADS=6 ./run.sh pair 480
./run.sh tests
./run.sh docs
./run.sh build
./run.sh pair 480
```
