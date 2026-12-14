# Scene I's train: subtree clusters, the chain cursor and re-rooting

**5× was not reached.** Spike R's two missing pieces are now in a copy of the real core, plus a third piece the spike found. On scene I's train they cut the contact sweeps about 9× and the train's whole physics **2.68×** (3.263 → 1.217 ms a step, one worker). Scene I's physics as the bench runs it, with 10 workers, went **1.95×** faster (4.299 → 2.209 ms a step, 17.2 → 8.8 ms a frame). The result is exact to rounding: no contact ever changed, and every library test passed with the change off and on. Hashes were bit-identical across repeats and on 1 and 10 workers.

Two things stand in the way of 5×, both measured below:
- **Scene I's physics is not only the train.** Its 16 hydraulic rigs alone take 1.03 ms a step on 10 workers (640 one-row joint blocks), which is more than the 0.86 ms that 5× allows for the whole scene.
- **The train's own serial floor.** What is left of the train is free motion (0.35 ms), collision (0.28), two sweeps (0.39), Ω and momenta (0.16) and small phases. That sets the floor near 1.2 ms on one island.

**Re-rooting at the centre fails the exactness bar.** Even with no Ω at all (plain mode), it changes the motion by 0.6 % of scale after one step. The cause is that position integration in joint coordinates depends on the coordinates chosen, an O(h²ω²) truncation term. Re-rooting is also unnecessary: the **chain cursor** (below) gives the same speed on the front-rooted tree (1.217 against 1.233 ms) and stays exact.

## Measurement

The workspace is a copy of the core at `fe56aa2` (20 crates via `git archive`, untouched core). The machine is an Apple M4 (4 performance + 6 efficiency cores) running release builds with thin LTO and 16 codegen units, in safe Rust with no new dependencies. Settings are the core's: 240 Hz, one substep, 1 biased and 1 relaxing sweep. Each run is 480 steps (2 s) from a fresh build of the scene; "physics" is the world step's own split (`Split::physics`), averaged per step. Every run waited for a 1-minute load under 6 (`run.sh`). Peak resident memory stayed about 150 MB for scene I. Other agents were using the machine, so the table gives medians over 4 alternating rounds ([timing.txt](timing.txt)). The bench is [examples/train.rs](crates/kn-stress/examples/train.rs); scene `i` is scene I as built, `t` its train alone, and `r` scene I without its train.

| Physics, ms a step (median of 4 medians) | Baseline (mode 0) | Clusters + batched warm start (3) | + chain cursor (7) | 7 + centre root | Speed-up (7) |
|---|---:|---:|---:|---:|---:|
| Train alone, 1 worker | 3.263 | 1.440 | **1.217** | 1.233 | **2.68×** |
| Scene I, 10 workers | 4.299 | 2.418 | **2.209** | 2.217 | **1.95×** |
| Scene I, 1 worker | 5.242 | — | 3.242 | — | 1.62× |
| Scene I without the train, 10 workers (one run) | 1.045 | — | 1.033 | — | 1.0× |

As a reference only, from one run on a loaded machine: plain mode, with no Ω at all (the core before decisions §26), runs the train at 11.65 ms a step. The core's Ω batching was therefore already worth about 3.5×, and these pieces take the total to about 9.5×. That is in line with Spike R's 13× from batching on its simpler train.

### Where the time goes

Profiled build, ms a step ([join.py](join.py) over the `prof*.txt` files). The 10-worker columns were run with the per-island and per-network timers off, because their lock serialised the threads.

| Phase | Train, 1 worker, base | Train, 1 worker, mode 7 | Scene I, 10 workers, base | Scene I, 10 workers, mode 7 | Rigs alone, 10 workers |
|---|---:|---:|---:|---:|---:|
| Free motion (RK4 ABA) | 0.339 | 0.349 | 0.549 | 0.375 | 0.203 |
| Ω | 0.081 | 0.082 | 0.143 | 0.083 | 0.026 |
| Rows, prepare | 0.073 | 0.079 | 0.943 | 0.577 | 0.517 |
| **Warm start + biased sweep** | **1.840** | **0.217** | 2.007 | 0.475 | 0.402 |
| Projection | 0.010 | 0.011 | 0.313 | 0.180 | 0.161 |
| **Relaxing sweep** | **0.524** | **0.170** | 0.588 | 0.198 | 0.090 |
| Positions, momenta | 0.089 | 0.085 | 0.285 | 0.109 | 0.079 |
| Broad + narrow phase | 0.265 | 0.281 | 0.368 | 0.230 | 0.043 |
| Substeps total | 2.982 | 1.021 | 4.916 | 2.041 | 1.502 |

The chain counters ([prof-t-7-0.txt](prof-t-7-0.txt)) show that on the front-rooted train each sweep pays one fresh read, at the root (1 link), then 71 one-step moves down the train. Rooted at the middle, each sweep pays one 37-link walk to wagon 0, then 36 moves up and 35 moves down. In scene I at 10 workers, the remaining prepare (0.52 ms), projection (0.18) and much of the biased pass are the rigs' joint blocks. They run beside the train's serial island.

## What was built

All changes are in the copied crates, behind a process-wide switch ([spike.rs](crates/kn-constraint/src/spike.rs): bits 1 warm, 2 cluster, 4 chain, 8 plain; `KN_SPIKE_MODE` sets the default). With every bit off, the solver runs the copied code path unchanged, and its scene I hash `14e9a48b1dc98325` matches an independent copy's.

1. **Subtree clusters** ([kn-articulation cluster.rs](crates/kn-articulation/src/cluster.rs), [kn-constraint solve/cluster.rs](crates/kn-constraint/src/solve/cluster.rs)). A run of consecutive single-link rows whose links are a handle `h` and children of it (a wagon's chassis and its four wheels; up to 8 links) is one cluster. There is one read at `h`, and each member's velocity starts one outward step from it.
   - An impulse `f` on child `c` reaches `h` as `X P_c f`, with `P_c = 1 − U_c D_c⁻¹ S_cᵀ`, and moves `h` by `Ω_h X P_c f`.
   - Member `c` then reads `Q_c Xᵀ Δv_h + S_c D_c⁻¹ S_cᵀ F_c`, where `F_c` is its own summed impulse.
   - When the cluster ends, its members' sums go up in one multi-source push.
   - These are the impulse response's own passes (Mirtich 1996, ch. 4; Featherstone 2008, §§7.3, 10.2) and the Ω recursion already in the core (Kreutz-Delgado, Jain and Rodriguez 1992). The rows keep their order: this is the same Gauss-Seidel.
2. **The chain cursor** ([solve/chain.rs](crates/kn-constraint/src/solve/chain.rs)) is new, not in Spike R. A cluster's pushes are deferred, so the tree's pending sums stay fixed while the sweep moves along the train.
   - **Down** (the next handle `k` is a child of the cursor `c`, with nothing deferred in `k`'s subtree): `k`'s whole change is one outward step from `c`'s.
   - **Up** (the next handle `p` is the cursor's parent, with everything deferred inside the cursor's subtree): `p` reads its pending change from the path walked once, plus `Ω_p X P_c F`, where `F` is the deferred impulses expressed as one impulse at the cursor.
   - Anything else commits first, in one push: a handle elsewhere, the same handle again, a row on the general path, the blocks, or the flush.
   - A chain of wagons therefore costs O(1) per wagon in either direction. This removes the walk that re-rooting only halves, without changing the tree.
3. **Batched warm start**: every tree's warm-start impulses go up in one push. There are no reads between them, so linearity holds.
4. **Re-rooting** ([train.rs](crates/kn-stress/src/scenes/vehicle/train.rs), `CENTRE_ROOT`, `ROOTAT`) is done at scene level. The hitches ahead of the middle wagon hang each wagon from the one behind it, and those behind hang from the one ahead. This gives the same tree a general re-root would.

Tests: [cluster/tests.rs](crates/kn-articulation/src/cluster/tests.rs) checks member velocities against push-and-read on a branched tree to 1e-12, impulse by impulse, then the summed push. [vehicle/tests.rs](crates/kn-stress/src/scenes/vehicle/tests.rs) checks one step of the real train from step 30's state with modes 1, 3 and 7 against mode 0, to 1e-10 of each kind's scale.

## Exactness ([validation.txt](validation.txt), regenerated by [validate.sh](validate.sh))

Every value of the motion and impulses is compared for each step: body poses and velocities, each contact point's normal and friction impulses, and joint impulses. "Scale-relative" is the largest difference over the kind's largest magnitude. "Entrywise" covers entries at least 1e-6 of that scale. The contact sets (pairs and point counts) were identical in every comparison below.

| Comparison | Velocity | Normal impulse | Friction impulse |
|---|---|---|---|
| **One step from a shared state** (7 states each: train front-rooted, train rooted at the middle, scene I), mode 7 vs 0, scale-relative | 3.8e-14 | 7.7e-13 | 9.6e-13 |
| Same, entrywise | 4.3e-10 | 1.6e-11 | 2.4e-11 |
| Trajectory, 480 steps, mode 7 vs 0, scale-relative | 1.8e-9 | 2.0e-9 | 7.1e-9 |
| Control: baseline with the train built 1e-16 m higher | 7.4e-10 | 2.5e-9 | 9.1e-9 |
| Control: 2e-16 m higher | 6.9e-9 | 6.6e-9 | 1.3e-8 |
| Control: Ω (mode 0) vs plain (mode 8), the core's own last change | 5.6e-9 | 5.8e-9 | 1.0e-8 |

- **One step from the same state meets 1e-9 relative**, every value of every kind (entrywise max 4.3e-10, on a wheel spin near zero, in the middle-rooted train where the chain goes up and down).
- **Over 2 s, no single run of this scene stays within 1e-9**, whatever changes. The train's first steps are violent (see the last section), so a one-ulp change to the starting height diverges to 1e-8. Mode 7's drift is within that control, and within the drift of the core's own accepted Ω change. Poses stay within 1.5e-14 of scale throughout.
- In scene I the hydraulic rigs and harness stay bit-identical. Their joint impulses (2.9 M values) differ in no bit; the modes touch only the train's single-link contact rows.
- **Determinism** ([determinism.txt](determinism.txt)): train and scene I, modes 0 and 7, 1 and 10 workers, each twice, 480 steps. Every group of four has one final hash and one 60-step trace. Mode 7 on scene I gives `cf85d03667f161e4` and on the train `60261eb5ceff3969`.
- **Tests** ([tests-mode0.txt](tests-mode0.txt), [tests-mode7.txt](tests-mode7.txt)): all library tests of the 20 copied crates, release, one test thread. Both modes gave **235 passed, 0 failed**, plus the same 3 ignored: #43, #59 and a reduction tool. No assertion was relaxed.

### Re-rooting is not exact in this core

Rooted at the middle wagon, the train's motion differs from the front-rooted one by **6.2e-3 of scale after one step**: 2.2e-2 rad/s on a wheel's spin and 2.3e-5 m on the last wagon. After 2 s the difference is 7 % of scale, with impulses at 17–49 %. The cause was isolated in four steps:
- The start states are bit-identical, and the armature is zero in both trees (`spike_armature`).
- **Plain mode with no Ω shows exactly the same difference**, so it is not Ω.
- Rooting at wagon 1 (one reversed hitch) already changes a spin by 1.2e-5 in one step. That is 10⁷ times the rounding control.
- The aggregate physics agrees: kinetic energy at step 1 is 44,733 J against 44,730 J, and 1,451.9 against 1,452.2 J at 2 s. Rooted at wagon 71, the values are 44,989 and 1,420.8 J.

This is how a reduced-coordinate step behaves. Positions are integrated per joint, and composing per-joint rotation updates differs from updating the root's rotation by O(h²[ω_a, ω_b]). That is about 2e-4 here, with spins up to 3.7 rad/s. The scene's sensitivity amplifies it. So any change of root is a change of discretisation, and it cannot meet 1e-9.

## Why not 5×, and what would get there

- **Scene I is two workloads.** The hydraulic rigs (scene E ×16: 1,284 bodies and 640 one-row joint blocks a step) take 1.03 ms a step alone on 10 workers. Their prepare (0.49), block sweeps and projection (0.16) are block machinery: maps, spans and a dense solve for each one-row block. A one-row fast path, with the mass from Ω (joint-space: `D⁻¹ + D⁻¹ Uᵀ Xᵀ Ω_p X U D⁻¹`) and a scalar clamp, is the next exact piece. It is the blocks spike's territory.
- **The train's island is serial.** Its free motion (0.35 ms), narrow phase for 288 cylinders (0.21) and two sweeps at about 100 ns a row (0.39) are what is left. Spike R's sweeps ran at about 55 ns a row. Splitting the train's free motion across cores needs a deterministic parallel ABA, which is rank 4 of [one-huge-island.md](../../../kinetic-rebuild/docs/research/one-huge-island.md) and not exact by its own account.
- With both done, the estimate is the train's ~0.9 ms beside rigs of ~0.5 ms, plus collision. That is about 3–4× on scene I's physics, not 5×, unless the narrow phase and free motion also halve.

## Found on the way: scene I's train is not at rest when it starts

This is pre-existing and appears in every mode and rooting. After the first step from rest, wagon 70's wheels move up at 1.8 m/s and spin at 3.6 rad/s. The train carries 44.7 kJ, which decays to 1.45 kJ by 2 s. A train placed on flat ground should barely move. This is likely the "sideways load not yet explained" behind #59 (the rims pass ultimate in the first steps). It also makes the scene's trajectories knife-edge: a 1e-15 m lift already changes the contact set at step 0.

## Adoption recipe

1. Port [kn-articulation cluster.rs](crates/kn-articulation/src/cluster.rs) and its test.
2. Port [solve/cluster.rs](crates/kn-constraint/src/solve/cluster.rs), [solve/chain.rs](crates/kn-constraint/src/solve/chain.rs), the `Part::chain` field and the sweep and warm-start changes in [solve.rs](crates/kn-constraint/src/solve.rs). Make them unconditional: delete `spike.rs`, the single-link `Run` (a one-member cluster), the PLAIN switch and the `kn-physics` spike readouts.
3. Keep the commit rule: commit the chain before any general-path read or push (a row that is not single-link), before the joint blocks, and before the flush. Keep one chain per island pass.
4. **Do not re-root.** It changes the discretisation and gains nothing over the chain.
5. Accept one hash change from rounding. Validate with the one-step branch check (≤ 1e-9 entrywise) and a trajectory check against a one-ulp control, not against a fixed tolerance.
6. Next pieces: the one-row block fast path for the hydraulics, the train's sweep inner loop, and #59's start transient.

## Reproduction

```sh
./run.sh build && cp target/release/examples/train target/train-fast        # the bench (BIN= picks a binary)
RAYON_NUM_THREADS=1 ./run.sh t 480 7 0                                       # train, mode 7, front root
RAYON_NUM_THREADS=10 ./run.sh i 480 0 0                                      # scene I baseline
./validate.sh                                                                # validation.txt
KN_SPIKE_MODE=7 ./run.sh tests                                               # all library tests, switches on
./run.sh build --features profile && cp target/release/examples/train target/train-prof
```

Arguments: `train <i|t|r> <steps> <mode> <centre 0|1> [save F | check F | branch MODE]`. The environment variables are `SHIFT` (start-height control), `ROOTAT`, `KE`, `DIAG`, `INIT` and `ARM`. Every run is silent (`KINETIC_SILENT=1` in `run.sh`).

**Workspace note.** `spikes/train` held another agent's partial copy, with no results and untouched for over an hour. It was moved, not deleted, to `spikes/train-partial-gpt`.
