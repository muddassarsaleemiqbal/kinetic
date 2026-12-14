# Fleet load readout at ec9402e

**5× missed. B10 loads 1.255×, finish 1.156×, clean frame 1.016×. All replay and corrected differential checks passed.**

Standalone archive. Goal 5× on finish.loads including welded readout and coupling writes. Measure finish and frame independently. Stock profiling first.

## Stock cost breakdown

Release B10, 600 frames, 2400 steps, no warmup. Wall ms/frame from prof-b10.time (python3 stats.py prof*.time). Transmitted forces 0.547, joint map and collection 1.221, ordered copy 0.324, weld recovery and flatten 1.554, weld scatter and couplings 0.283. Total 3.930 before diagnostic printing, 4.080 including it, finish 6.548. All 26500 slots materialized each step even though 11080 are written separately as welds. Eliminating both writebacks alone saves only 15%. A 0.786 ms target leaves 0.239 after transmission alone.

Plan to remove the all-joint temporary with disjoint parallel writes, avoid parent poses except on hinge loops, and combine tree transmission with local weld recovery, retaining per-tree outputs without flattening. No changes to the articulated passes or inward accumulation. Source basis is kn-physics world/readout.rs and welded.rs, kn-articulation composite.rs and transmitted.rs (Featherstone 2008 sections 5.3, 7.3), kn-body pose.rs, and kn-constraint scene.rs.

## Protocol

The two phase builds wrap finish and finish.loads with identical Instant clocks. Load logging occurs after break_members, inside finish, so finish includes one diagnostic line per step. The earlier detailed profile also prints its five subdivisions inside loads. Separate clean controls use no clocks added to physics. Seed and scale 1 and stock world/pool.rs policy. Paired stage measurements use B10/B1 stock then B10/B1 candidate. Clean runs pair candidate then stock within each scene. One sample per configuration, so small differences may reflect load or thermal noise.

For replay, the study example hashes every body pose and velocity, World::write_state and all DC and AC network states as in kn-stress hash.rs and stage.rs. It prints step, full FNV-1a, split count, detection_print and a separate FNV-1a over joint force and moment components followed by coupling loads, all in storage order using exact f64 bits. Also compare stock and candidate directly on cloned pre-readout worlds under selected physics tests. No diagnostic code belongs in the patch.

B1 detailed profile, same 2400 steps. Transmission 1.151, joint collection 2.578, copy 0.345, weld recovery 4.664 and scatter with couplings 0.245 ms/frame. Sum 8.982 before diagnostic output, 9.148 after. Finish 13.024. Weld processing alone is over half the pre-print sum, and dominates even with one worker.

## Candidate

With riders, gather awake trees once using the general mask and the same packed index test. For each general tree run transmitted_forces before recovering its own welds. Packed-only trees keep lone_finish acceleration. Pre-size each tree's output from rider counts and preserve indexed tree order through collection and serial scatter. With no riders retain the stock general pass. Parallel mutable joint chunks write tree and loop loads directly. The loop child rotation is the same quaternion product as Pose::compose and only a hinge needs the parent rotation. No change to force sums, frame conventions, mesh subtraction, rider clearing, sleep decisions, topology or member breaking. All temporary data is local to the current read. The new pre-sizing pass costs a scan over the links of each welded tree.

The patch touches only world/readout.rs and world/welded.rs. bash check.sh passed forward application against stock copies, byte comparison and reverse check. Replay joint iteration covers unbroken joints as exposed by World::joints. The differential test additionally checks internal slots including broken joints.

## Paired phase measurements

B10 loads 3.9673 → 3.1604 ms/frame (1.255×), finish 6.4547 → 5.5822 (1.156×). The target was 0.7935 ms. The change saves 0.807 of the 3.174 ms needed. Even removing all stock load readout would only take the instrumented 54.342 ms frame to 50.375 ms with everything else fixed.

B1 loads 8.7997 → 8.0524 (1.093×), finish 12.6062 → 11.7309 (1.075×), frame 145.8639 → 147.5505 (0.989×). The rest of the frame shifted by more than the kernel saving. Both widths had zero faults and matched B endpoints.

## Next experiment

Target 5× specifically on preparing and scattering weld outputs. The stock weld stage plus scatter cost 1.84 ms at ten and 4.91 ms at one (scatter also includes coupling writes). Profile the balance, child additions, inward sum, child-frame conversion, allocation and writeback individually first. Try a topology-built plan listing each composite, child link and rider attachment in the current link order, plus the destination of every weld. Invalidate on merge, explosion, reindex, removal and fracture. Reuse per-tree storage and retain each freshly composed rider pose from the balance calculation for the child frame instead of composing it a second time. Keep force accumulation serial within each composite. Measure the extra pose traffic and rebuild cost, including edits. This is a narrower target. The stock non-weld work alone already exceeds the entire 5× readout budget.

Clean B10 (candidate then stock) measured 54.1755 → 53.3364 ms, a saving of 0.8391 ms or 1.016×. The instrumented pair in opposite order saved 1.0555 ms. Both are consistent with the kernel effect, but the comparison has no repeated clean samples.

## 600-frame results

All entries are ms/frame averaged over 2400 steps. Positive differences are savings. The stage builds include the diagnostic output described above. Clean builds are uninstrumented.

|Scene and metric|Stock|Candidate|Factor|Saved|
|---|---:|---:|---:|---:|
|b10 loads|3.9673|3.1604|1.255×|+0.8069|
|b10 finish|6.4547|5.5822|1.156×|+0.8725|
|b10 timed frame|54.3421|53.2865|1.020×|+1.0555|
|b1 loads|8.7997|8.0524|1.093×|+0.7472|
|b1 finish|12.6062|11.7309|1.075×|+0.8753|
|b1 timed frame|145.8639|147.5505|0.989×|-1.6865|
|b10 clean frame|54.1755|53.3364|1.016×|+0.8391|
|f10 clean frame|60.0191|59.1054|1.015×|+0.9137|
|a10 clean frame|4.2272|4.2006|1.006×|+0.0267|
|g10 clean frame|12.9118|12.0741|1.069×|+0.8376|

All endpoints matched. B 40f3cfec834b4a0b, F 3bf8cced18c52184, A a1ed42e8c80d0281, G dc174745da6730e9. Zero physics faults, failed solves or unconverged solves in all runs. G's fourth counter was 10582 in both builds, unsettled contacts excluded by the gate (kn-stress/src/bench.rs lines 194 and 214). Other fourth counters were zero. Do not infer a G speedup from a single pair. The earlier fleetgrid control varied substantially, too.

## Copied tests

Release --lib across the 20 core and stress crates in tests.sh passed 319, failed 0, ignored 4 existing tests. Release --doc passed one across 20 suites. See tests.log and docs.log. These are uninstrumented candidate runs.

Stock single-worker trace complete. SHA-256 1e7a8e9d09047f6710a18c7bf5c645fa70718fdec09ee9eab2e5925b8e45f5d7. The four existing ignores are issues 43, 59, 90 and a circuit reduction tool.

Stock ten-worker and candidate single-worker traces also compared equal byte for byte against stock single-worker through 1200 steps, including the explicit load digest.

## Reproduction

From a fresh standalone git archive of ec9402e, overlay this spike's root shell and Python scripts, executable guard, clean.rs and study.rs. Run bash reproduce.sh from that root with the normal shell HOME. It saves stock source, builds and profiles stock, generates adopt.patch via make.py and candidate.sh, runs paired timings, tests, traces and direct load checks, and verifies patch application. The example follows the fleetgrid study harness. The temporary study accessor and timing hooks are restored after each build. To try only the candidate on stock, use git apply --check adopt.patch then git apply adopt.patch. No dependency on fleetgrid or fleetstep patches.

All heavy jobs ran sequentially through guard with nice 10, local target, two Cargo jobs, offline locked release builds, scratch HOME, silent mode, stock pool policy, load below 6 at launch and 60-second retries. No game or Bevy build. The target includes local build products only. No independent compiler peak memory measurement.

## Final verification and decision

All four traces compared byte for byte for steps 1–1200. Same SHA-256 above. Final full state d3449c7b836ba4f9, detection c646419af7d94c25 and load digest 268b4077a4eeb392. One substep throughout, so no multi-split claim. Controls have endpoint checks only. Maximum recorded process footprint 312263376 bytes for timing and 238240368 for replay.

The first differential harness failed 34 cases because Lone::clone returns default (kn-constraint/src/lone/substep.rs:82). The reference clone had no general or packed tree membership. See initial-clone.log. Restoring general_trees and index, the only two Lone fields read here, made the inputs equivalent. No candidate change. The corrected diffcheck.sh passed 46 tests with zero failures and one existing ignore (#90), comparing all six joint components and coupling loads by bits on every read. Includes grounded and spinning composites, rider contact and held loop forces, hanger reload, breaks, stale indexes, removal, mass edits, split and graft from sleep and support removal (differential.log).

**Do not adopt as a 5× solution.** The tested patch is a possible small optimization for integration review. Both B10 timings show about 1 ms improvement, but one clean pair, B1's frame regression and unchanged expensive weld arithmetic argue for repeated interleaved timings on the integration base before merging. No repository changes or commits.
