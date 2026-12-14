# Constraint block spike

**Missed 5×.** Fusing the impulse traversal sped up preparation plus both sweeps by 1.13× in A and 1.16× in A-monster. The sweeps alone improved 1.16× and 1.21×. Both frame budgets remain unmet.

| ms/frame | A base | A fused | Monster base | Monster fused |
|---|---:|---:|---:|---:|
| sub.prepare | 0.5129 | 0.4700 | 2.1057 | 1.9390 |
| prep.rows | 0.0608 | 0.0627 | 0.3340 | 0.3337 |
| prep.blocks | 0.4279 | 0.3880 | 1.6860 | 1.5302 |
| sub.biased | 0.4730 | 0.4096 | 1.7556 | 1.4729 |
| sub.relax | 0.3271 | 0.2806 | 1.3920 | 1.1186 |
| Sweeps | 0.8001 | 0.6902 | 3.1476 | 2.5916 |
| sweep.blocks | 0.5834 | 0.4810 | 2.3036 | 1.7703 |
| blk.terms | 0.0487 | 0.0489 | 0.2347 | 0.2301 |
| blk.dense | 0.2495 | 0.2457 | 0.7020 | 0.6920 |
| Combined | 1.3130 | 1.1602 | 5.2533 | 4.5306 |
| Frame | 4.9680 | 4.7955 | 16.6710 | 16.2787 |

Three 60-frame profiles per mode and scene for phases, three separate 120-frame uninstrumented runs for whole frames, arithmetic means. Production pool policy (5 workers from 10 available). The first profile pair was separated by builds and audits. The next two ran in reverse then forward order. Frame pairs ran base/fused, fused/base, base/fused. Reproduce with ./run.sh and python3 summary.py. Nested rows overlap their parent timers. Combined is sub.prepare + sub.biased + sub.relax, excluding row generation and projection.

The sweep saving repeated in every pair (0.102–0.120 ms in A and 0.515–0.588 ms in monster). Most of it lies in sweep.blocks outside term gathering and dense solving. Preparation code was unchanged, so treat its apparent improvement as noise. Whole frames regressed slightly in the second pair in both scenes. Budget conservatively from sweeps alone. This is a small independent port, not a route to 5× on its own.

Copied the freemotion source workspace and harness. Both builds use its parallel free motion and projection. The reference is the original solver selected by kn-articulation/baseline_push. Build and run starts are recorded in starts.txt, with peak resident memory in target/resources.log.

## Selection

The inherited freemotion profile put matrix construction and factorisation inside an existing Rayon pass. It measured 0.57 / 2.33 ms in sweep.blocks, of which 0.23 / 0.71 ms was dense solving and 0.05 / 0.25 ms terms (A / monster). The remaining time includes impulse application. Branch keys split a single free tree, so each block reads the root left by its predecessors. Solving siblings simultaneously would change those reads. Test one change to the serial path instead, fusing path discovery, inward propagation and accumulation for one or two sources. Leave the matrix and number of sweeps alone. Even eliminating sweep.blocks entirely would fall short of 5× combined.

## Adoption and references

Port the one/two-source dispatch and push_pair in crates/kn-articulation/src/sparse.rs, plus merged_paths_preserve_pending_bits in sparse/tests.rs. Drop the baseline_push comparison switch. Keep the lone-body shortcut and the general path for larger sets and invalid source indices. Sources on the same link are seeded in input order. Process the higher link index first, accumulating into the other cursor when the paths meet. This keeps the exact inward arithmetic, including the initial zero addition and the order of siblings. Keep the scratch writes and reverse the visited path into ascending order for the state writer. No changes to tolerances, iteration count, threading, or contact order.

References: Featherstone, *Rigid Body Dynamics Algorithms* (2008), §§7.3, 10.2 on articulated impulse response. Erleben, *Stable, Robust, and Versatile Multibody Dynamics Animation* (2004), ch. 6, and Catto, *Iterative Dynamics with Temporal Coherence* (2005) and *Solver2D* (2024), for the sequential impulse and relaxation context.

## Baseline

Fresh 60-frame profile (four 240 Hz steps per frame) counts 12 / 54 blocks, 238 / 1,414 joint rows and 155.8 / 659.8 contact rows per step. Every block is solved in both passes. The first measured baseline is 1.2985 / 5.3122 ms combined. A 5× result would need 0.260 / 1.062 ms, less than preparation alone. Matrix tasks overlap, so blk.matrix and blk.factor are worker times and cannot be added to wall times.

## Audit finding

The first implementation matched all 2,400 per-step pose, velocity and load triples on one thread but differed at all ten extra state checkpoints. World::write_state prints whole trees, including scratch. Restored sp, su and the path buffer in the candidate and discarded the earlier timings. The audit still compares the complete logs without exclusions.

**Corrected build passed.** All six logs (baseline and candidate each on 1 and 10 explicit Rayon threads and the production pool) match byte for byte. Each has 1,200 consecutive steps per scene with separate raw-bit hashes of pose, velocity and loads, plus five full-state checkpoints per scene every 240 steps. SHA-256 for every log in verified.txt is c76ea22b6fc40d69a38e8ce0fa2a22d63c916490e32a57c4b2c2cc3832f2b543. See verify.sh and crates/kn-stress/src/main.rs.

## Validation and handoff

Release tests across 20 libraries passed (275 passed including the new differential test, 8 existing ignores, 0 failed). One doctest passed. See tests.txt. The original monster replay's loads and checkpoints also matched. Highest recorded one-minute load at launch was 5.91. Largest recorded resident set was 481,460,224 bytes.

adopt.patch contains just the dispatch, traversal and differential test without the comparison feature. git apply --check passed against the freemotion source. Check and apply it at the destination workspace root, then repeat the replay there. No production checkout was changed.
