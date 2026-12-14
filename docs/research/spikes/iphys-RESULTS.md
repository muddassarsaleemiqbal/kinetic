# Scene I physics

Isolated git archive of 0d744a9. Scale 1, seed 1. The target is one fifth of measured physics wall time. Networks run unchanged and count toward the frame. No changes to the source checkout.

## Decision

**5× missed. Keep this as a spike.** Fusing each island's passes gave 1.50× on a forced 10-worker pool but only 1.01× with the normal pool selection. The latter frame median increased by 1.07 ms. There is no convincing production win on this machine.

|Scene and pool|Frames × samples per build|Physics before → after|Gain|Frame before → after|Gain|
|---|---:|---:|---:|---:|---:|
|I, 10|600 × 3/3|12.173 → 8.111|1.501×|27.767 → 21.198|1.310×|
|I, auto (10 available)|600 × 3/3|9.064 → 8.949|1.013×|22.858 → 23.931|0.955×|
|I, 1|600 × 1/1|16.679 → 14.479|1.152×|62.505 → 57.423|1.089×|
|A, 10|600 × 3/3|5.231 → 5.085|1.029×|6.242 → 6.090|1.025×|
|A, 10 short|120 × 3/3|4.942 → 4.920|1.004×|6.030 → 6.044|0.998×|

Times are ms per 60 Hz frame. Each entry is the median of sample means, with counts shown before/after. All samples retained. The 10-worker I series alternated baseline and fused. Auto and A used fused/base, base/fused, fused/base. Short A reversed those orders. See base-*.txt and fused-*.txt. The explicit pool wraps the entire run, while auto calls from outside a pool, as the normal bench does. Compare only within a row.

The automatic scheduler normally halves the worker count below 4,000 awake links when at least 128 trees are present. Its baseline physics samples ranged from 8.29 to 16.62 ms. Even network medians changed from 8.88 to 9.55 ms under auto. The load gate only controls starting conditions. A takes the staged path because of its coupling and loops. Its short-window physics difference was 0.022 ms and frame difference 0.014 ms in opposite directions. No clear regression there.

## Measurement log

Release kn-stress example, thin LTO, 16 codegen units, one process per sample. Every timed run uses a fresh scratch home.

The driver in `crates/kn-stress/examples/iphys.rs` uses the bench's scene builder, step, Split and Scene::hash. Runs start cold and include the edit and fracture. The explicit widths use [Rayon install](https://docs.rs/rayon/latest/rayon/struct.ThreadPool.html#method.install) because world/pool.rs can otherwise select a smaller pool. The optional auto argument leaves selection to the world. Times are arithmetic means, including all four physics steps per I frame. No hashes in timed loops.

`sh profile.sh` instruments a disposable target copy. It suppresses inner mutex timers on tiny parallel tasks and counts aggregate executing job time in the locked Rayon scheduler. Entering a wait stops the clock, stolen work during a wait restarts it for that job only. Snapshots bracket World::step on the caller worker. Idle = 1 − busy_ns / (threads × physics_ns), including scheduler searches, spin and sleep, with OS preemption inside a job counted as busy. These are occupancy estimates. The normal binaries have no scheduler instrumentation.

## Profile in ms per frame

Dotted labels are nested. All sub.* rows belong to substeps. Free timers are within sub.free, and loops.drives is within loops.forces. Do not sum parents with children. Profile builds retain some diagnostic work including block size formatting. Raw files include call counts.

|Phase|1 thread|10 threads|
|---|---:|---:|
|merge|0.00036|0.00072|
|reload|0.00028|0.00025|
|broad.cells|0.00232|0.00119|
|broad.query|0.00354|0.00644|
|broad.update|0.00233|0.00085|
|broad.bounds|0.00523|0.00185|
|broad|0.34210|0.56912|
|narrow|1.29693|1.21368|
|wake.touched|0.04429|0.06843|
|wake.islands|0.00884|0.06222|
|wake.quiet|0.00473|0.01098|
|wake|0.05872|0.14347|
|plan.colour|0.00061|0.00151|
|plan.lone|0.06079|0.19575|
|plan.gather|0.00137|0.00241|
|plan|0.06292|0.19919|
|loops.clear|0.00198|0.00366|
|loops.shares|0.00006|0.00001|
|loops.drives|0.03049|0.05805|
|loops.forces|0.03778|0.06936|
|loops|0.04112|0.07580|
|free.hold|0.09763|0.14971|
|free.drives|0.01920|0.03642|
|sub.free|4.04924|2.58396|
|sub.omega|0.70450|0.94518|
|sub.islands|0.08714|0.15935|
|sub.rows|0.44330|0.77814|
|sub.prepare|1.38495|1.69178|
|sub.biased|2.27352|1.91035|
|sub.positions|0.23651|0.71867|
|sub.project|1.20033|1.46343|
|sub.relax|1.86475|1.58476|
|sub.momenta|1.27515|1.12316|
|sub.record|0.09945|0.22704|
|sub.store|0.02091|0.03685|
|substeps|13.65200|13.25497|
|finish.store|0.00421|0.03522|
|finish.lone|0.03230|0.09511|
|finish.anchors|0.03875|0.08333|
|finish.loads|0.28069|0.71276|
|finish|0.47442|1.31771|
|sleep.local|0.06388|0.23957|
|sleep|0.16926|0.51253|
|broad.schedule|0.00008|0.00020|
|other substeps|0.01225|0.03230|
|other world|0.22798|0.63804|
|physics|16.32608|17.92547|
|busy worker ms|16.32610|39.23416|
|idle %|-0.00009|78.11262|

The single-thread idle estimate is zero within timer resolution (the raw estimate is −0.00009%). At 10 threads, substeps occupy 13.255 of 17.925 ms. Even deleting that work leaves 4.671 ms versus a 3.585 ms target under these conditions. The profile was slower than the brief. Use only uninstrumented runs for adoption decisions.

### Inner solver timers

A separate 600-frame baseline profile per width (`sh inner.sh`, inner1.txt and inner10.txt) used thread-local accumulators. These are inclusive **worker-ms per frame**. They overlap across workers and nest inside the wall phases above. Sweep blocks include both sweeps. The matrix timer had no calls. Other uncalled phases such as tracking and packed colour solves also contributed zero. The second 10-thread profile measured 9.917 ms physics and 63.7% idle, illustrating the sensitivity to background work.

|Inner phase|1 thread|10 threads|
|---|---:|---:|
|prep.rows|0.192240|0.302714|
|prep.blocks|0.876026|3.801576|
|blk.factor|0.088330|0.158999|
|inner.warm|0.263433|0.481657|
|sweep.blocks|1.942770|5.031511|
|inner.biased|1.905709|3.718649|
|blk.terms|0.153286|0.516825|
|blk.dense|0.995908|2.356546|
|proj.blocks|0.857218|2.892538|

## Lever

Fuse independent island passes. One worker can keep a train moving through the solve while other workers finish many short slider solves. This targets the recurring wait and repeated partitioning across phases. The arithmetic remains the existing [Rigid Body Dynamics Algorithms (2008)](https://link.springer.com/book/10.1007/978-1-4899-7560-7), Ω and ordered constraint solver. No change to contact selection, solver tolerances, network algorithms or time step.

The spike uses a conservative dispatch threshold of 128 general trees, no packed constraints, ropes, couplings or loop rows, every packed body shared with a general island, and coverage of every general tree. Held forces and drives are gathered globally. The independent path integrates each island through free motion, Ω, row building, preparation, both sweeps, positions, projection and momenta in one visit. Global recording and storage retain their order. The first prototype fell back at the fracture after step 720. A loose body then belongs to both solvers. Its island now performs the same four handoffs and displacement calculation, using the original packed state methods. The final profile check in coverage.txt counted 2,400 fused calls in 600 frames. Other scenes retain staged passes. The cutoff is a heuristic.

First unprofiled 10-thread baseline, 600 frames, 14.421616 ms physics and 30.378372 ms frame. This host was busy even with the pre-run gate. Raw samples are saved by scene, binary and thread count.

## Exactness

All four 1,200-line trajectories match byte for byte by cmp, including the edit and fracture. Each line contains the step and kn-stress Scene::hash (FNV-1a over World::write_state and all DC and AC network states). Zero differing step hashes across baseline and fused, 1 and 10 workers. Final step 1,200 hash `5ac34fee2f688f9a`. See [hashes.txt](hashes.txt) and the four .hash files. The separate 2,400-step coverage check also ended at `2b67e31bc414f097`. This tests the bench's definition of full state, with the usual limits of a 64-bit digest.

## Reproduction and adoption

* Run from this archive on the matching Rust toolchain. `sh baseline.sh` reconstructs the unmodified library under target using the reverse patch, builds the baseline driver and records the two original trajectories. `sh profile.sh` profiles that baseline. `sh check.sh` checks fused coverage. `sh verify.sh` builds the fused driver and compares the trajectories. `sh samples.sh fused base` times a pair and appends to the raw files. `sh tests.sh` runs the bench dependency libraries. Run sequentially. Each heavy invocation passes through run.sh with a fresh load check, a 60 s retry, nice 10 and silent mode.
* Apply [islands.patch](islands.patch) with `git apply --check` then `git apply` in a separate checkout of 0d744a9. Only kn-constraint changes. Reversing this patch here reproduced all eight archived library files byte for byte. Keep the phase order, packed handoffs and shared-body guards together. Recheck against a fresh baseline for any later revision. No profile code, bench driver or scheduler changes are required in production.

## Validation notes

Single worker, 600 I frames each, baseline → fused, 16.679 → 14.479 ms physics (1.15×) and 62.505 → 57.423 ms frame. Zero world faults.

Copied tests in [tests.txt](tests.txt), release library suites across the 20 kn-stress dependency crates including kn-stress itself. **295 passed, zero failed, four already ignored** (three open issues and one reduction tool). No app or Bevy build. Scene A at 600 frames reports 2,453 integration faults in both builds and ends at `740e3fc2dc968fc5`. The 120-frame control ends at `3a0ecf694d6d890b` with zero faults. This spike does not repair A's existing failures.

Three 600-frame runs per build with 10 explicit workers are complete. Median physics 12.173 → 8.111 ms (1.50×), frame 27.767 → 21.198 ms (1.31×). Physics ranges 11.510–14.422 and 7.852–9.897 ms respectively. **5× missed**, which would require 2.435 ms. The independent train still traverses its own ordered dynamics and contact sweeps on one worker. Frame gains include a change in network timing despite identical network code, so the full difference cannot be credited to the patch.
