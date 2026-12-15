# Spike: scene G's settled pile (branch `spike/g-settled`, from a6a96a0)

Written as the spike goes (the Mac can lose power). M4, owner's load 3–8; counts exact, times indicative unless
alternated.

## Baseline (a6a96a0)

- `stress g 1 600`: 14.41 ms a frame, worst 42.2, 0 faults, hash `1a381e623db5682d`, 1 and 10 threads the same.
- `probe g 1 2400` (profile), settled phase = steps 1,200–2,400 by differencing a 1,200 and a 2,400 run:
  ~4.4–4.7 ms a step on 10 threads (8.1 on one). Substeps 3.16 ms wall (thread time: relax 6.06, bias 3.42,
  prepare 1.01 ms); narrow 0.34, finish 0.57, broad 0.16, plan 0.16, sleep 0.14, wake 0.08.
- Thread scaling over the first 1,200 steps: 1 thread 8.09 ms a step, 4 threads 4.91, 10 threads 4.11.
- Awake reasons a step (settled): moving 4, group 158, held 75, counting 128, resting on awake 193, lighter 80.

## Finding 1: G's "settled" phase is not settled — every bucket is still being filled

`collapse.rs` pours each bucket at its rate (50–250 N/s) until full (2,260 N): 9 to 45 s after the pour starts at
1 s. So over the whole 600-frame run (10 s) **all 80 buckets are still being poured**. Each `set_mass` pokes its
tree, every step: diag counts 80 poked trees a step in the settled phase, 79 of them not moving. Of the 158 trees
"in a link group with a mover", only about 6 block by motion; ~152 block because a bucket in their group is being
filled. (§49's "no bucket is still pouring" was wrong.)

## Finding 2: where the settled pile's contact points are

Contact points a step (settled), by the more active side's awake reason: moving 105, group 2,389, held 1,590,
counting 3,854, resting on awake 3,805, lighter 1,058. Points between two "quiet" sides (counting / resting /
lighter / asleep / static): 8,718 of 12,800 (68 %); between two *awake* quiet trees: 6,498 (51 %); quiet against
the ground 1,440. Pairs: ~2,640 with an awake side; most have 4 points, ~520 have 5–8 (the 8-wide path).

## Experiment A: the floor of any sleep-model lever (unsafe, measurement only)

`KN_FLOOR=1`: every awake tree that is not held counts as ready and the mass rule is off — everything except movers,
their groups and their held neighbours sleeps at once. Settled phase: 224 trees awake (vs 640), step ≈ 3.0–3.2 ms
(vs ≈ 4.4 in the same build): **only about 1.45× on the settled step**, with substeps 2.02 ms. So no sleep model,
however permissive, gets G's settled phase to 2×: the active core (poured buckets, their groups and supports) and
the per-step fixed costs remain.

## Experiment B: adaptive merging of the pile (cargo merging in a pile mode)

Coevoet, Benchekroun & Kry, "Adaptive merging for rigid body simulation", ACM TOG 36(4), 2017 — already in the
engine as cargo merging (off by default, loose bodies on machines only). Pile mode: any awake moving body may carry
a loose body; a merge keeps the support's still time (it moves nothing); contacts inside one packed composite are
not solved. Result over 2,400 steps: **937 merges, 929 cuts, 8 merged at the end**; welds lasted 5.4 steps on
average. Cut reasons: rocking 783, blow 95, margin 46, pull 5. A member lying across two or more others is welded to
one patch, whose half-width cannot hold the member's tipping moment, so it is cut at once. Slower (5.6 ms a step,
profile). The one-weld-per-body abstraction does not fit a crossed pile of members; a real Coevoet collection checks
every internal contact, which needs the internal contact solve it was meant to save. **Not a lever for G.**

## Experiment C: a pour loads its supports instead of blocking

A tree whose only action is a change of its own mass (a pour) and that does not move: it no longer blocks (holds
every neighbour, its group blocking); instead it and its link group cannot sleep, the trees it rests on are held, and
a sleeper it rests on or that is lighter than it is woken quietly (the mass rule's invariant kept). Group moving
158 → 1.5, but held 75 → 128 (the fragments under the buckets), counting 128 → 215 (the buckets themselves),
group-not-ready 28; **awake unchanged at ~640**. The buckets' supports, and the mass rule's cascade on them, are
the same trees. Not a lever.
