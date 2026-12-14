# Scene A sweep and dense-solve spike (asweep)

**Verdict: 2 ms is not reachable for A by cutting sweep and dense-solve work.**

- **The levers the brief suggested don't fit A.** A's general solve is one island, and every block on tree 0 shares
  its free root. A colouring by shared links therefore has 11 colours for 12 blocks.
- **The lever chosen by profile works but is small.** It is cheaper serial block work in the same Gauss–Seidel order.
  - It cuts the serial passes (biased sweep, projection, relaxing sweep) by about a fifth: 0.95 → 0.77 ms a frame at
    10 threads (light profile, the one clean round), and 0.84 → 0.65 ms on one thread.
  - Net of the prefactor moved into prepare, A's physics drops about 0.12 ms a frame. Instructions retired drop 1.0 %.
  - That is below the run-to-run noise of wall time on this shared Mac.
- **The evidence puts A's floor at about 1.95 ms with perfect parallelism and free hand-overs, and about 2.4–3.5 ms
  realistically.**
- **The run found a bigger problem than the budget.** Long runs of A fail at about 4.3 s of simulated time:
  - with the old solver, A faults from step ≈1,040 (167 faults by step 1,200, 1,367 by step 2,400) and its trees
    freeze;
  - with this spike's solver it doesn't fault, but tree 0 then turns fast enough that every step is split about
    3 ways, and A costs about 13 ms a frame;
  - the 120-frame bench that the 2 ms budget is measured on ends before this happens.

Nothing here is bit-identical to the old solver except the factorisation cache. Every copied suite passes unchanged.
Results are identical on 1 thread, 10 threads and the production pool.

## Workspace

- A copy of `achain` (its c4 + rustfmt HEAD), without its `target/`.
- A local git repo: `master` holds the levers with spike instrumentation and the `KN_OFF` switches; `adopt` is the
  clean version (HEAD).
- `adopt.patch` is `adopt` against the start (`b3ef6b8`).
- `NOTES.md` is the running log.

Builds used two jobs at nice 10, with a load gate below 6 (`starts.txt`). Many timed runs started near load 5–6 with
round 21 and a soil spike alongside, so treat any single wall time as ±0.3 ms for A.

## 1. What the profile said

The brief expected A's solve to run as two parts (tree 0 and tree 708) in parallel. **It does not: A's general solve
is one island of 245 links.** A rope joins tree 0 (carrier and crane, 164 links), tree 708 (80 links, the 78-link
chain) and body 796, so every Gauss–Seidel pass is one task on one thread.

The blocks, per substep (`prof1`, heavy profile):

| Blocks | Rows | Trees | Path links | Equality / limit / friction / rope | Solved |
|---|---:|---|---:|---|---|
| 4 | 6 | 0 | 4 | 0 / 3 / 3 / 0 (slider stops, seal friction) | whole |
| 1 | 9 | 708 | 79 | 9 / 0 / 0 / 0 | reduced |
| 6 | 28 | 0 | 19 | 21 / 4 / 3 / 0 (wheel stations) | reduced |
| 1 | 37 | 0, 708, 796 | 29 | 12 / 11 / 9 / 5 | whole (dependent across the reduction), about 6 active-set factorisations a substep |

### Why not colouring or Jacobi

**Colouring.** Colouring by shared links (Erleben 2004, chapter 6) puts two blocks together only if they share no
link. Every tree-0 block has the free root on its path, and tree 708 has one block. So 12 blocks need 11 colours: at
most the 9-row block could run beside one tree-0 block, about 7 µs a pass.

**Block-Jacobi or mass splitting.** These would break the root coupling: each block takes 1/k of the root's
articulated inertia, solves in parallel, then the root's velocities are averaged (Tonge et al. 2012). They change
convergence, and the grain is wrong for this Mac:
- each A block costs 2–25 µs a pass, against a measured 5–20 µs a hand-over (achain);
- the most a 3-wide pool could save is about 45 µs a step on the block part of the three passes, before the extra
  sweeps lost convergence would cost.

So I took the lever the profile pointed at: cheaper serial work in the same order. Jacobi was not implemented. Its
convergence cost is therefore not measured, and no relaxation factor was tuned.

### The profile misled first

The first profile build's own counters (a `format!` and a mutex for every block, part and active-set iteration)
inflated block work and made the levers look three times better than they are. What corrected that:
- instructions retired on one thread (`instr.sh`, `/usr/bin/time -l`, independent of load);
- a "light" profile with phase timers only (`KN_HEAVY` unset).

The numbers below are from these.

## 2. The lever (`adopt.patch`, 12 files, +457/−73)

Three parts, each switchable in the spike build (`KN_OFF=batch,cache,defer`, master only).

1. **Batched block pushes** (`block.rs`, `push_batch`). A block's solved impulse changes go up each tree in one push,
   not one per row. Nothing reads between them, so by linearity the pending sums are the same to rounding: the same
   argument `warm_start` already uses (Featherstone 2008, §7.3 and §10.2). This changes rounding.
2. **A per-substep factorisation cache** (`dense.rs` `Cache`, `block.rs` `active_set_cached`, `path.rs` `prefactor`).
   - Within a substep a block's matrix is fixed except for the rope compliance on its diagonal. The cache keys each
     factorisation by the free set and the bits of its diagonals.
   - So the biased pass, the projection and the relaxing pass reuse the active-set factorisations they revisit
     (Nocedal & Wright, §16.5).
   - The biased pass's first free set is known from the rows' kinds and impulses, so it is factorised in the
     parallel prepare.
   - **Bit-exact:** motion, velocity and load hashes equal to base (`target/audit-*-60.txt`).
3. **Summed projection displacements** (`kn-articulation/src/deferred.rs`, `project.rs`).
   - The response is linear in the impulses and built from the substep's articulated inertias, which no
     displacement changes. So each block's position impulse is carried inward along its own paths into per-link sums,
     as `push_impulse` does for velocities.
   - A block reads its links' poses by one outward pass along their paths from the root, at the start pose moved by
     the sum so far. Every joint is moved once at the end.
   - It replaces two passes over the whole tree for every block: propagate and displace joints, 164 links × 12
     blocks.
   - It differs from one-at-a-time application at second order: ball joints' and the free root's rotations add
     instead of composing, and a ball's rotation vector is taken at the start frames. Projection corrections are
     millimetres and milliradians.
   - The sums live beside the trees, not in `Tree`, so the world's state format is unchanged.

### What each part is worth

Instructions retired a frame, one thread, 240 frames (`instr-1t.txt`, `instr-adopt.txt`):

| Config | M instr / frame |
|---|---:|
| base | 93.08 / 93.16 / 93.24 |
| **adopt (all three)** | **92.24 / 92.31** (−1.0 %) |
| spike, summing off | 96.62 (summing saves about 4.4 M) |
| spike, cache off | 92.68 |
| spike, batching off | 91.94 (batching saves nothing measurable) |

Light profile, ms a frame (`light-10t.txt`; one-thread figures in `NOTES.md`):

| Phase | 1 thread: off → on | 10 threads, clean round: off → on |
|---|---|---|
| biased sweep | 0.321 → 0.258 | 0.354 → 0.286 |
| projection | 0.302 → 0.215 | 0.340 → 0.264 |
| relaxing sweep | 0.216 → 0.176 | 0.261 → 0.225 |
| **three serial passes** | **0.839 → 0.649 (−23 %)** | **0.955 → 0.774 (−19 %)** |
| prepare | 0.615 → 0.673 (prefactor, serial on 1 thread) | 0.431 → 0.477 |
| substeps total | 2.97 → 2.86 | 2.51 → 2.39 |

The other two 10-thread rounds were hit by load (one A run took 11 ms). With the prefactor off, the 10-thread
substeps are 2.41: the prefactor nets about 0.02 ms.

## 3. Times, A, G, H and A-monster (bench, 10 threads)

| Scene | Base | After | Note |
|---|---|---|---|
| A, 120 frames | 3.82–3.99 typical (8 pairs; loaded outliers 4.3–8.6) | 3.82–4.10 typical (outliers 4.5–5.6) | no difference measurable in wall time; the phases above show −0.12 ms |
| A, 300 / 600 frames | 3.89 / 3.18, **167 / 1,367 faults** (frozen) | 5.98 / 12.95, 0 faults, steps split | see §5 |
| A-monster, 120 frames | 15.0, 15.3 (and one at 65.6, loaded) | 15.2, 17.2, 23.4 | too loaded to call; hashes differ |
| A-monster, 300 frames | 17.4, **9 faults** | 15.0, 0 faults | single runs |
| G (collapse), 120 frames | 24.4, 20.0 | identical results | no joint blocks |
| H (pile), 120 frames | 10.4, 9.5 | identical results | no joint blocks |

In the final form G and H are **bit-identical to base**: the same state hashes (`ad1851ecc3dd6521`,
`0a176644232cd3ef`) and the same determinism hashes. They have no joint blocks: G's 1,940 joints are all welds, H has
none. So nothing in them reaches the changed code, and their times are base's.

The brief's "G's pile settling" is the pile, H. Stack settling and sleep are checked by the copied suites' stack and
crate tests, which pass. Lone bodies go to the packed solver, which this lever doesn't touch.

## 4. Accuracy

The **copied suites** (`test.sh`, release) give 276 passed, 0 failed, 8 ignored, including the doctest. The results
are identical, binary by binary, to achain's.

**Measured checks**, base against after, from the same instrumented test copies. `metrics.py` adds prints only and
changes no assertion. Each copy was built in its own target dir: a first run that shared one was void, see `NOTES.md`.

| Check (reference) | Base | After |
|---|---|---|
| Gear train 27:1, ratio error | 1.76e-10 | 1.76e-10 |
| Gear train, held torque vs 270 N·m | 1.8e-15 | 1.8e-15 |
| Boom on pinned cylinder: lowest travel / top-stop error / swing error vs 28.1675° | −9.584e-6 m / 7.4e-14 m / 1.030e-6° | −9.584e-6 m / 7.4e-14 m / 1.030e-6° |
| Planar linkage, out-of-plane pin load / in-plane | 1.2078e-4 | 1.2078e-4 |
| 50-link chain: max gap / max step energy rise / max above start | 1.8e-15 m / 8.3e-6 / 1.5e-5 | same |
| Light chain, 9,400 mass ratio, energy gained / fall | −7.5e-9 | −7.5e-9 |
| Rope stretch vs m g L / (E A), error | −1.2024e-5 | −1.2024e-5 |
| Hydropneumatic strut, mean cylinder force (last 1 s) vs block weight 4,903 N | 5,118.7 N (+4.39 %, still bouncing), energy −0.012 J | same |
| Wheel station on strut, energy above start (limit 15 J) | 3.334 J | 3.334 J |
| **Branch blocks**, see-saw split vs exact (limit 1e-6 m) | 2.4511457e-7 m | 2.4511459e-7 m |
| **Branch blocks**, arms on a beam split vs exact (limit 5e-5 m) | 1.2292e-5 m | 1.2292e-5 m |

The small rigs agree to rounding (the last 4–6 digits). They have one block per tree in projection, where summing is
exact, or the impulse changes reach at most two sources. The two branch tests are the multi-block case the lever
changes, and they move by about 1e-14 m.

**Convergence per sweep did not get worse.** The lever keeps the same Gauss–Seidel order and exact block solves.
Projection summing changes only second-order terms.

**Scene A over 1,200 steps** (`trace-a-*.txt`, an example stepping A and reading every loop joint's anchor gap,
kinetic energy and rope tension):

| | Base | After |
|---|---|---|
| Steps 60–1,020: kinetic energy | 802 → 183,850 J | 807 → 183,847 J (within 0.1 % throughout) |
| Steps 60–1,020: loop-joint gap, max | 3.4e-5 m | 3.4e-5 m |
| Steps 60–1,020: hook / boom | 3.825–3.831 m / 34.95–34.98° | same to 2 mm / 0.01° |
| Step 1,080 on | **faults every step, loop gap 0.205 m, kinetic energy 1.7 J (frozen)** | 0 faults, loop gap 1.1–1.6e-6 m, kinetic energy 182–185 kJ |
| Final hook / boom | 3.822 m / 34.86° | 3.816 m / 34.89° |

## 5. Determinism

The production pool on 10 threads runs a third of the threads below 1,000 awake links.

- **A, adopt, AUDIT mode, 300 frames (1,200 steps):** `adopt-1.audit`, `adopt-10.audit` and `adopt-pool.audit` are
  byte-identical. They hold the per-step state hash plus independent motion, velocity and load hashes; SHA-256
  `ec01180b7d6df9b13012208bd7810835e6e6a38e445bcffdbb7ed7e89590d8db`, final state `b834f52d6163989b`.
- **G and H:** the bench's 10-thread and 1-thread hashes are equal, and equal to base.
- **The cache alone, and every lever switched off:** motion, velocity and load hashes are identical to base.

## 6. The failure at 4.3 s (found, not fixed)

At about step 1,040 a link of tree 0 starts to turn fast. `substeps_needed` then splits the step: 3.28 substeps a step
on average over 600 frames, "split by tree 0 (164 links)" in `profile-600-new.txt`.

- **Old solver:** at that point it leaves a loop joint 0.2 m open, and tree 0's free motion goes non-finite every step.
  It is restored and slept, which counts a fault each step, so A freezes.
- **This spike's solver:** it keeps the loops closed to about 1 µm and survives. But with split steps A then costs
  about 13 ms a frame (free motion 6.2 ms a frame).
- **A-monster:** it also faults on the old solver by 300 frames (9 faults); with this spike's solver it doesn't.

I haven't found what turns or why, and it is outside this spike. It matters more than A's 120-frame budget: the
budget's window ends before it. Next step: trace tree 0's fastest link from step 1,000 (`probe BODY=… FROM=1000` or
`TOP`) on base and on adopt.

## 7. Is 2 ms reachable for A?

No, not by this route, and not by scheduling.

A frame of A at 10 threads in the clean light round:
- wall 3.71 ms, of which substeps 2.39;
- the serial passes 0.77 (from 0.95);
- prepare 0.48, throughput-bound on three threads;
- free motion about 0.77, momenta about 0.2;
- outside the substep: broad phase 0.39 (parallel), loads 0.23, loops 0.1, the network about 0.24 overlapped.

Updating achain's floor with this spike's numbers:

| Serial piece | ms a frame |
|---|---:|
| Gauss–Seidel passes (now) | 0.77 |
| Tree 708's 78-link chain in ABA | ≈ 0.6 |
| Largest block's matrix in prepare | ≈ 0.18 |
| Small serial pieces | ≈ 0.4 |
| **Floor with perfect parallelism and free hand-overs** | **≈ 1.95** |

About 20 hand-overs a step at the measured 5–20 µs add 0.4–1.6 ms a frame, so **the evidence supports a floor of
about 2.4–3.5 ms** for A at 4 steps, 240 Hz and one substep. Reaching 2 ms needs less work, not a different split.
Each of these is a model or architecture decision beyond this spike:
- fewer passes a step (dropping the relaxing sweep or the projection where nothing is active);
- a cheaper model of the 78-link chain;
- or an O(depth) closed form for block matrices (Chang & Khatib 2000's operational-space recursion) to shrink
  prepare.

The bigger issue for A is §6: past 4.3 s the old solver freezes A and the new one costs 13 ms a frame.

## Adoption recipe

1. Apply blocks2's, aframe's and achain's `adopt.patch` in that order, then this folder's `adopt.patch`:
   `git apply --check adopt.patch`, then `git apply`.
2. Files touched: `kn-articulation` (`deferred.rs` new; `Deferred` re-exported; `pose_from_parent`,
   `parent_rotations` and `inward` made `pub(crate)`) and `kn-constraint` (`block.rs`, `block/path.rs`, `dense.rs`,
   `part/split.rs`, `project.rs`, `solve.rs`, `substep.rs`).
3. **API changes:**
   - `Part::sweep` and `Part::project` take the blocks' caches;
   - `joint_blocks` returns `(blocks, caches)`;
   - `Islands` gains `caches`.
   The test sources need no change.
4. `Tree` and the world's state format are unchanged. G, H and any world without two joint blocks on one tree stay
   bit-identical.
5. Before committing:
   - re-measure on an idle machine;
   - run the core gate scenes;
   - run §6's long A run;
   - get a review of `deferred.rs`, the one non-exact part.

`clippy -D warnings` is clean on the changed files. Strict clippy fails only the inherited `project/replay.rs`, as in
achain. The changed files are rustfmt-formatted.

## Files

| File | Contents |
|---|---|
| `adopt.patch` | the clean lever against the start |
| `NOTES.md` | running log, including the pitfalls hit |
| `profile-sweep-*.txt` | heavy-profile runs (inflated; kept for the per-block structure) |
| `light-10t.txt`, `instr-1t.txt`, `instr-adopt.txt`, `instr.sh`, `tog.sh` | the trustworthy cost measurements |
| `ab-*.txt`, `scenes-gh.txt` | bench timings; `scenes-gh.txt`'s adopt hashes are from a draft that kept the sums in `Tree` |
| `adopt-*.audit`, `verified-adopt.txt` | determinism |
| `metrics.py`, `metrics-base.txt`, `metrics-adopt.txt` | accuracy checks |
| `trace-a-*.txt`, `positions-*.txt`, `profile-600-new.txt` | the A long run and the failure at 4.3 s |
