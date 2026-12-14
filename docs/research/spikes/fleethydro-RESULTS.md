# Hydraulic Newton LU experiment

Standalone ec9402e4c9e29f71f95835802fe0dccd251334fc. The archived kn-sparse/src/lu/program.rs already records elimination once. Lu::factor also reuses the whole last factor on scalar equality. Measure the remaining refactors and their dependencies before selecting a change. No cross-component sharing. Prior work reviewed in fleetwrite, inet, net and net2 and the fleet brief.

## Measurement protocol

Use release kn-stress bench::measure, seed and scale 1, 600 frames from cold, no cap. The second split_ms field is network wall. An optimistic fixed-other-work bound removes that entire field, including any overlap charged there by Stage::step. Worker timings overlap and do not give wall savings. Normal pool policy with RAYON_NUM_THREADS=10. Separate trace builds use fleetwrite's study driver with an added network digest and read-only coupling accessor.

Profile mode uses per-thread bins by unknown count. M columns in order are Newton ns, iterations, hydraulic-first-node calls, all calls, stamp ns, stamp calls, substitution ns, LU calls, complete LU ns, misses, sampled rows, changed raw rows, dependency closure rows, sampled multiply-subtracts, closure multiply-subtracts and reserved. One in 128 calls per thread and size is considered for dependency sampling, only changed matrices with prior factors. Sample walks occur outside LU timing but inside Newton. Timings include ordinary cache checks, initial schedule recording, copies and error handling. A miss counter inside LU adds overhead. Clean wall runs omit instrumentation.

B profile 53.3763 ms/frame, 6.4749 network, 1.1381× even eliminating all network time under that model. The 79-variable banks took 33.9662 summed worker-ms/frame in Newton, 25.1915 stamping, 5.1735 LU, 2.7107 substitution. 1,757,633 LU calls with 1,756,605 misses. 61-variable banks made 373,901 calls with 373,897 misses. The 3-variable suspension systems made 2,644,110 with 2,457,738 misses. Aggregate hydraulic worker LU 6.2844 of 42.0587 ms/frame. Sampled changed matrices retained 87.52%, 85.22% and 99.84% respectively of elimination updates after marking changed rows and their dependencies. Whole-row reuse alone has poor leverage even with free discovery.

I profile 19.0103 ms/frame, 6.8129 network, optimistic 1.5586× ceiling. 307200 hydraulic Newton calls, all 160 unknowns, 754440 iterations and LU calls, zero hits, 824307 stamps. Newton 24.8741 worker-ms/frame including stamp 17.7673, LU 4.1634 (16.74%) and substitution 2.2508. 27.51% of raw rows changed, 32.33% after dependency propagation, carrying 71.50% of updates. The existing static ordering has no dynamic pivot search. Try compact replay for small factors, with the first update embedded in each lower instruction, addressing the remaining work on every refactor. Retain the generic recorded and gather paths. Source basis is the archived lu.rs, lu/program.rs and lu/pattern.rs. No tolerance, physics or cross-rig changes.

## Candidate

The numeric program records (entry, pivot row, first target, first source, tail end) as five u16 values, plus a u16 per further target. The upper sources are consecutive by construction. Symmetric fill guarantees the first update because the pivot's upper entries include the current row. Recording rejects missing first updates or out-of-range offsets. For 16–1024 stored slots with representable offsets, resize the numeric buffer to 1024, operate on a checked fixed-size slice with bounded slots, then truncate even on failure. All decoded slots were originally below 1024. Sequential updates, reciprocal, finite checks and cache semantics are identical. No comparisons across rigs. Topology changes rebuild components and their Lu instances. Unrepresentable programs retain stock replay, and oversized elimination keeps the original gather fallback. The patch retains both encodings for eligible patterns and padding costs memory. All setup and padding are timed. See adopt.patch, which passed git apply --check against stock.

Baseline B complete. Both widths agree over all 1200 lines including world, network, detection and joint/coupling digest. SHA-256 a8c2e44bc00da241040be949c36c84c41df79caf2dac81c1d9d6e3a88e13523b. Final full d3449c7b836ba4f9, detection c646419af7d94c25, loads 268b4077a4eeb392, network b4ebfd62c30ce80b.

Baseline I both widths also identical over 1200 lines. SHA-256 890225d4edb180ccb56a87907e83805267c247e9f917c85eb16b2c0799fbc2a0, final full bcfbfe61eac30fb5, detection 9c447a15a2c17f4a, loads 909f3df56e786792, network f1adf2782e0de9b1. Trace hashes include separate network digest so file hashes differ from prior studies.

## Paired hydraulic factorization

All hydraulic sizes combined. Two 600-frame runs each, first stock then compact, reversed on repeat. Sums of worker-ms/frame including hits, startup and validation. B stock 6.28449 and 6.62544 vs compact 5.49074 and 5.70268. Means 6.45497 and 5.59671, **1.153×**. I stock 4.1634 and 4.3333 vs compact 3.0659 and 3.1449. Means 4.24835 and 3.1054, **1.368×**. The 5× limits were 1.2910 and 0.8497. These improvements fall short in both pairs. Hydraulic work counts, misses, endpoints and zero faults agreed. B had 17 short steps in each profile with no singular or refused steps. I had none. Do not adopt for this target.

The next distinct target is nonlinear stamping. In the first profiles stamps took 30.39 worker-ms/frame on B and 17.77 on I, about 72% and 71% of hydraulic Newton. The existing fixed.rs already specializes terminal count. Profile by concrete type, evaluation versus scatter, and accepted versus rejected trials. Test a compiled stamp plan that evaluates homogeneous hose and storage elements in lane batches within each component, then reduces contributions by destination in original element and terminal order. Include setup, scratch, residuals, shunt scaling, and generic fallback for limiting or unknown elements. Preserve all stateful trial operations. First check the eligible share exceeds 80% of stamp time before claiming any possibility of 5× stamping. If smaller, scope the kernel explicitly or stop. Even free stamps cannot deliver 5× whole frames.

## Clean wall results

| Scene and metric, ms/frame | Stock first | Compact first | Stock reverse | Compact reverse | Stock mean | Compact mean | Ratio |
|---|---:|---:|---:|---:|---:|---:|---:|
| B network |6.6680|6.5839|6.4950|6.2264|6.5815|6.4051|1.028×|
| B frame |56.9879|56.7492|55.0019|53.6727|55.9949|55.2109|1.014×|
| I network |7.4471|7.1277|7.5786|7.4950|7.5129|7.3114|1.028×|
| I frame |20.7754|20.2864|21.0060|21.2392|20.8907|20.7628|1.006×|

The B mean frame delta exceeds the network delta by 0.61 ms. Other phases varied and I reversed direction on the repeat. Two pairs do not resolve the true frame effect. Endpoints 40f3cfec834b4a0b and c6e46462f62bfbfa matched. On these clean means even removing all network time would give only 1.133× and 1.562× with everything else fixed.

## Controls and differential checks

One clean 600-frame pair per control. F network 7.8543 → 7.8741 and frame 59.5644 → 61.2212 ms, hash 3bf8cced18c52184. A 0.9749 → 0.9429 and 4.2557 → 4.2094, a1ed42e8c80d0281. E hydraulics 1.1075 → 1.0329 and 1.6162 → 1.5602, 319942980ed32673. All four fault counters zero and hashes identical within each pair. F had 17 short steps on each build, zero singular and refused. F's 2.8% frame slowdown deserves a repeat before any integration. The network difference accounts for little of it.

checks.sh passed. In the existing pump, hose, relief, valve and cylinder circuit, apply six command intervals including reversal and add a hose and volume twice. Three symbolic builds including the initial one. All 360 post-commit states, rod motions, reports and residual bits matched, SHA-256 035adf06741b4132d7510b4348acfb5b4797e76f200609cde65b73c38c56761c. The sparse differential compared gather against the candidate across five sizes and three chord patterns with changing unsymmetric coefficients, repeat hits, zero, nonfinite, inverse-overflow and negative pivots followed by recovery. Exact factors, inverse pivots, error status and solutions matched. The separate valve test compares stock recorded replay to candidate. Original tests restored before the copied suites.

Copied tests on clean compact passed 319 library tests across 20 packages, four existing ignores, zero failures. One doctest passed. See tests.sh, tests.log and docs.log.

## Reproduction

Start in an empty directory populated by git archive ec9402e from kinetic-rebuild. Copy this study's root guard, *.sh, *.py, *.orig and *.rs files, plus adopt.patch. Run bash reproduce.sh with normal login HOME. Stock and candidate Rust snapshots are supplied, with candidate.program.rs generated by python3 generate.py then rustfmt --edition 2024 candidate.program.rs. prepare.py installs each build mode from the snapshots. The sole production diff is crates/kn-sparse/src/lu/program.rs. The timing and trace drivers adapt fleetwrite clean.rs and study.rs. The transient instrumentation in prepare.py and meter.rs is excluded from the patch. To try the patch only, use git apply --check adopt.patch then git apply adopt.patch in a fresh archive. Re-run all gates after rebasing. For detailed timing breakdowns run python3 stats.py *prof-*.log and python3 verify.py timing. verify.py with no arguments also checks all trace bytes, steps, counts, hashes and fault fields.

guard uses the installed Cargo and Rustup homes, a local target and scratch HOME, offline locked release builds with two jobs, nice 10, KINETIC_SILENT=1, one command at a time. One-minute load must be below 6 before launch, retry 60 s. No game app, Bevy, external dependencies added, repository edits, commits, worktrees or pushes. Timing logs retain uptime and process resource reports. Build peaks were not separately measured.

## Final acceptance

All eight files completed. For B and I separately, stock and compact at one and ten workers matched byte for byte on every step 1–1200, including combined state, substeps, detection, joint/coupling loads and separate network digest. SHA-256 values are the baseline values above. All replay fault assertions passed. Peak reported benchmark/replay footprint 626738160 bytes, local target 477 MiB. verified.txt reproduced. Reverse application restored program.orig byte for byte and forward application reproduced candidate.program.rs. All other instrumented library and test files were checked against their originals.

**Reject for the 5× goal.** Compact replay improved LU consistently but had limited effect on the enclosing phase. The next experiment should establish the typed stamping breakdown before implementing lane batches.
