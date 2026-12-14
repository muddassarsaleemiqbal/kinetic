# Scene A chain investigation

**Not 2×. A's frame went from 4.30 to 3.88 ms (median of six interleaved pairs; every pair faster, mean −0.41 ms,
−9.5 %). A-monster is not slower (median 16.74 → 15.55 ms over three pairs; noisy). Results are bit-identical.**
Worker 0's "chain" is not one serial computation that a better split could halve. It is about twenty short
parallel loops a step, each handed over and waited on. On this Mac, more world threads made A *slower*: 1 thread
5.1 ms, 2 threads 3.9, 10 threads 4.3. The adopted lever cuts the hand-overs and narrows the pool. The remaining
work has a floor near 2.2 ms even with ideal parallelism (below), so 2 ms is not reachable by scheduling alone.

All timings come from a Mac shared with round 21 and a soil spike (1-minute load 3.3–5.4 at launch, gate < 6).
Treat single numbers as ±0.3 ms; only interleaved pairs are compared.

## Workspace

This folder is a copy of `aframe` with its `adopt.patch` applied:
- `git apply --check -R` of aframe's patch passes;
- `diff -rq` of the crates against aframe is empty;
- `target/base` reproduces aframe's candidate audits byte for byte.

A local git repo here holds the start (`b922ec7`), c3 and c4 (HEAD). `quiet.sh` now keeps an exported `CARGO_HOME`
(the agent env sets `HOME` to a scratch dir).

## A's shape

- **Tree 0:** free root, 164 links. 55 root children: one of 25 links, the rest 1–4 (wheel and strut corners).
- **Tree 708:** free root, 80 links, one 78-link chain.
- **About 600 lone bodies** go to the packed solver.
- **Blocks per step:** 6 × 28 rows, 1 × 37, 1 × 9 and 4 × 6, in two parts.

## Worker 0's 3.20 ms by phase

From aframe's traced baseline, `inherited/workers.tsv`: world worker 0's busy ms per frame, then the other four.

| Phase | Worker 0 | Others (each) | What it is |
|---|---:|---|---|
| sub.free | 0.771 | 0.03–0.25 | RK4 free motion. Tree 0 on worker 0, tree 708 on another |
| sub.prepare | 0.327 | 0.14–0.17 | block matrices (`path::assemble`), factorisation (`Reduced::new`), `prepare_row` |
| sub.biased | 0.323 | ≈0.01 | Gauss–Seidel sweep: block active-set solves (`blk.dense`), `pending_at`/`push_impulse` |
| sub.project | 0.297 | ≈0.01 | per-block projection: `propagate`, `displace_joints` of the whole tree |
| sub.relax | 0.217 | ≈0.003 | second sweep |
| finish.loads | 0.202 | 0.03–0.04 | joint-load readout (`transmitted_forces`, per-joint loads) |
| broad | 0.191 | 0.12–0.16 | broad phase (parallel) |
| sub.momenta | 0.189 | 0.01–0.10 | `keep_momenta` |
| sub.omega | 0.152 | 0.01–0.06 | `compute_omega` |
| loops | 0.110 | ≈0 | loop-joint held forces (`loops.forces`) |
| finish | 0.067 | ≈0.01 | |
| sub.rows | 0.063 | ≈0 | |
| narrow | 0.057 | ≈0 | |
| sub.islands | 0.045 | ≈0 | |
| sleep | 0.042 | ≈0 | |
| sub.positions | 0.038 | ≈0.01 | |
| plan / wake / substeps / gap | 0.027 / 0.024 / 0.022 / 0.032 | ≈0 | |

### By function

From the profile counters (`profile-base.txt`, ms per frame summed over threads) and a 6 s `sample` of the world
step (`sample-base.txt`, analysed by `chain.py` / `alloc.py`).

- **Free motion:**
  - `aba.inertia` 0.48, `aba.velocity` 0.31, `aba.acceleration` 0.08 and forward kinematics 0.12, both trees;
  - tree 0 alone: free 0.548, omega 0.159, momenta 0.189, positions 0.023;
  - tree 708: 0.371 / 0.081 / 0.127 / 0.014.
- **Prepare:**
  - `blk.matrix` 0.97 (the 37-row block ≈ 44 µs a step; each 28-row block ≈ 24 µs);
  - `blk.factor` 0.36.
- **Sweeps:** `sweep.blocks` 0.49, of which `blk.dense` 0.23 and `blk.terms` 0.05; the rest is the impulse
  pushes and reads along the trees.
- **Projection:** `proj.blocks` 0.37.
- **Readout:** `finish.loads` 0.50 on 10 threads against 0.25 on 1.
- **Overlapped network work:**
  - since aframe, the network solve runs inline on the world chain, beside detection: `solve_at`, `stamp_any`,
    `newton`;
  - it is about 16 % of the chain's samples;
  - allocation is 14 % of chain samples (274 of 1,979), most of it inside that network solve.
- **Waits:** 55 % of the world-step samples on the stepping thread were nested waits or stolen work, not its own
  chain.

### Serial work against hand-overs

Profile build, ms per frame, 1 thread against 10:

- **Faster on 10 threads:**
  - free 0.96 → 0.64;
  - prepare 0.68 → 0.52;
  - broad 0.53 → 0.36;
  - momenta 0.30 → 0.21.
- **Slower on 10 threads:**
  - positions 0.034 → 0.083;
  - lone finish 0.017 → 0.089;
  - loads 0.25 → 0.38;
  - wake 0.020 → 0.057;
  - sleep 0.046 → 0.073;
  - narrow 0.050 → 0.075.
- **Serial by design (Gauss–Seidel):** biased 0.36, project 0.30 and relax 0.24, together 0.93. All three got
  5–9 % slower on more threads.

## Levers tried

Each row is a paired comparison with identical hashes, A, ms per frame.

| Lever | Result |
|---|---|
| Branch-parallel free motion at A's size (`BRANCH_LINKS` 512 → 128; tree 0 in 6 batches) | no gain: base 4.29/4.38/4.19, b128 4.44/4.39/4.23. Five joins a substep for ≈ 7 µs batches; tree 708's serial chain (68 % of tree 0's cost) bounds it anyway. At most ≈ 0.3 ms even if free. |
| Projection replay at A's size (≥ 4 blocks, ≥ 128 links) | worse: 4.31/4.46/4.50 against 4.26/4.19/4.20 |
| One block per task in prepare (`with_max_len(1)`) | no measurable change on its own (kept: harmless, balances larger worlds) |
| **c3: compact per-tree passes** (free motion and omega fused, positions, momenta, readout, velocity sync, weld loads over the awake general trees only); cheap flag and sleep passes unsplit below 1,024 trees; joint loads 1,024 a task | −0.21 ms mean over 6 pairs (base median 4.54, c3 4.30) |
| World pool width on c3 (spike env override) | A: 2 threads 3.80–4.10, 3 threads 3.84–4.25 (3.89 typical), 5 threads 4.12–4.41. A-monster: 2 threads 16.3–16.9, 3 threads 15.1–15.4, 5 threads 15.2–15.4 |
| **c4 = c3 + a third of the threads (at least 2) below 1,000 awake links** | **base 4.41/4.28/4.19/4.31/4.41/4.25, c4 3.91/4.03/3.85/3.84/3.95/3.82. Median 4.30 → 3.88, every pair faster** |

A-monster check, c4 against base (3 pairs, 120 frames): base 15.74/16.74/17.29, c4 16.00/15.55/15.51; hash
7efa66a6b00ab81f in all.

## Why not 2×

A on one thread is 5.1 ms of work, 4.2 ms of it physics.
- **Serial by its algorithm** (Gauss–Seidel; reordering changes the bits): the biased, projection and relaxing
  sweeps, 0.93 ms.
- **Per-tree work** is bounded below by tree 708's 78-link chain, about 0.6 ms (ABA is serial along a chain).
- **The largest block** takes about 0.18 ms.
- **Small serial pieces** (rows, islands, plan, loops, finish) take about 0.4 ms.

With perfect parallelism elsewhere that is about 2.2 ms. On this Mac every hand-over costs 5–20 µs, and a thread
woken onto an efficiency core puts its speed on the chain. Getting under 2 ms needs less serial work, not a better
split. Candidates, none bit-identical by scheduling alone:
- a parallel or Jacobi-blocked sweep (changes results);
- a cheaper dense active-set solve;
- the chain tree solved by a divide-and-conquer method (changes rounding).

## Exactness

Per-step full-state hashes plus independent motion, velocity and load hashes, 1,200 steps (300 frames), files
`c4-1.audit`, `c4-10.audit` and `c4-pool.audit`:
- **1 thread and 10 threads (global pool), c4:** byte-identical to `base-1.audit`. SHA-256
  dbbac5c928991e63c4482ef2406fa510272e1951be98414f4a6c84a1c3a84799, the same as aframe's `verified.txt`. Final
  state 68e635c74785ccf0.
- **The production pool on 10 threads** (`AUDIT=pool`, which runs the new third-of-threads pool): identical too.
- **Every timing run** (A 480 steps, A-monster): b8dfa03f6b683125, 6c1dce9eb001cb6b (960 steps) and
  7efa66a6b00ab81f, the same for base and every candidate.
- **No reduction was changed:**
  - fused tasks keep each tree's own order;
  - the integer fault sums and boolean any/or are unaffected by the split;
  - ordered `collect`s keep their order;
  - `general_trees` is sorted, so the gathered lists are in index order.

## Tests

- **The 20 copied library suites** in release (`test.sh`, `tests.txt`): 276 passed, 0 failed, 8 ignored (the same
  as aframe), including the doctest.
- **`cargo clippy -D warnings`** on kn-physics and kn-constraint: clean for the changed files. The inherited
  monster `project/replay.rs` already fails `indexing_slicing` and `unwrap_used` (29 errors, not from this spike);
  those two lints were allowed for the run.
- **rustfmt:** the changed files are formatted.
- **The patch** passes `git apply --check` against aframe.
- **Highest launch load:** 5.89 (`starts.txt`).
- **Builds:** two jobs, nice 10. Peak resident set 649 MB, in the test build.

## Adoption recipe

Apply on top of blocks2's `adopt.patch` and then aframe's `adopt.patch`:
`git apply --check adopt.patch`, then `git apply adopt.patch`. It touches six files (+107/−65), with no other crates
and no API changes:

1. `kn-constraint/src/substep.rs`:
   - `general_awake` gathers the awake general trees in index order;
   - `integrate_trees` runs the free motion and then `omega(t)` per tree in one pass (`sub.omega` disappears);
   - `integrate_positions` and `keep_momenta` run over the gathered list;
   - `compute_omega` is removed.
2. `kn-physics/src/world/readout.rs`:
   - `general_awake` (crate-visible);
   - `read_loads` takes `transmitted_forces` over it;
   - `JOINTS_A_TASK` 256 → 1024;
   - `TREES_A_TASK` is removed.
3. `kn-physics/src/world/step.rs`:
   - `TREE_CHUNK` 64 → 1024, its `* 4` dropped (the flag, sleep, wake and substep-count passes);
   - rider reset at `TREE_CHUNK`;
   - `sync_velocities` over `general_awake`.
4. `kn-physics/src/world/welded.rs`: the welded trees gathered, then split.
5. `kn-constraint/src/block/path.rs`: `with_max_len(1)` in `prepare_all`.
6. `kn-physics/src/world/pool.rs`: `LITTLE = 1_000` awake links, giving a `THIRD` pool of `(threads / 3).max(2)`
   before the half pool.

The pool size is a policy measured only on A and A-monster on a loaded Mac. Before committing:
- re-measure the core gate scenes (the 1,000-box pile is exactly at the threshold, so it stays on half);
- re-measure on an idle machine;
- run the full per-step comparison after porting.

The profile-only shape counters and the `KN_WORLD_THREADS` override were spike-only and are not in the patch.

## Files

| File | Contents |
|---|---|
| `ab.sh` | paired timing |
| `ab-c3.txt`, `ab-c4.txt`, `ab-monster.txt`, `width-c3.txt`, `width-monster.txt` | timing results |
| `profile-*.txt` | profile-feature phase timings |
| `sample-base.txt`, `chain.py`, `chain-base.txt`, `alloc.py`, `tree.py` | function-level sampling |
| `verify.sh`, `*.audit`, `verified.txt` | exactness |
| `test.sh`, `tests.txt` | tests |
| `inherited/` | aframe's measurements |
