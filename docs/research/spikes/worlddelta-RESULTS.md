# World delta • ec9402e

**20–30× active target missed.** B 0.981×, G 1.337× cold and 1.598× late, H 1.119× cold. Only already-asleep H exceeded the target. See adopt.patch and protocol.md.

Independent archive, no app. Goal 20–30× on full frames. Predeclared windows in zero-based frames, seed and scale 1, four stock steps per frame, no warm-up. B 0–600, H 0–30 falling/impact, 30–73 settling, 73–600 expected asleep (boundary from gpour study), G 0–600 collapse, 600–2100 continuing pour, 2100–2700 late pour, 2700–3300 post-pour. Report whole cold totals including transitions. Use outer elapsed across all Scene::step calls, as Split totals omit handing empty network work to the pool. Profile activity separately. Do not treat sleeping-only wins as active wins.

Prior studies in adjacent spikes, RESULTS.md. fleetstep B10 60.004 ms with 28.528 substeps and 7.423 networks alone. Even free work outside substeps caps this at 2.10× if substeps stay unchanged. From 55 ms the 20/30× targets are 2.75/1.83 ms. fleetreuse got 1.087× with compiled loop support, fleetgrid 1.081× with incremental broad maintenance. gpile changed sleep rules, detect used that locality to accelerate search. This archive already uses local sleep and active contact scheduling (kn-physics world/sleep.rs, active.rs). It still visits every pair to wake, plan and anchor, every joint to read and test, and all trees repeatedly. Stage::step dispatches two wide calls even with no nets. World::advance still checks every tree on an unchanged asleep step, after pool dispatch. Need to check which costs survive on genuine moving frames. No inference from equal scene descriptions or apparent mechanical rest to network convergence.

Measurement scripts in protocol.md. Trace windows B/H steps 1–1200, G steps 10561–11760 spanning the late-to-post transition after normal evolution. The separate edit driver disturbs a support in a sleeping stack, teleports, changes collision grouping, removes, adds and suppresses a pair. Traces use world and network serialization, public poses and velocities, contact/sleep fingerprint and a separate joint force/moment, coupling load and rope tension digest. Window-end hashes are outside timing. Activity counts are end-of-step observations. A change in awake count is a lower bound on membership changes. The scheduled counter includes kept turns. H is a control for the all-asleep exit already in stock. The queue guard is waiting for the concurrent hydraulics sequence to finish.

## Stock profile

See profile-{g,h,b}-10-activity.log. G windows average 453/656, 231/728, 94/728 and 68/728 links awake. Active pairs 1781/2615, 895/3130, 372/3138, 269/3138. Joint endpoints touching wakeful trees (includes broken IDs) 1394, 528, 211, 151 of 1940. Awake count changes 596, 271, 68, 16 including the initial observation. Active on every step. Late and post scheduled searches 2332/2400 and 2384/2400. Post substeps 3.433 of 5.151 ms physics, finish .561, wake .282, plan .181, sleep .180. Thus removing every pass outside substeps gives only 1.50× on this profile. H awake means 10000, 3233, 0 with zero sleepers for first 120 steps and last awake at step 291. B all 4900/4900 links, 538/538 pairs and 26500/26500 joints active, network 7.378 ms, physics 50.905. No exact sleeping-region leverage for B. No network skip based on body rest. Stock G and H report 26664 and 228 unsettled packed constraints respectively, distinct from zero integration faults and zero failed/unconverged network solves. Literal all-four-zero gate impossible under exact equivalence.

Decision: reuse the narrow schedule through wake, planning, anchors and sleep on sparse worlds. Keep global impulse numbering and fallback on transitions. Cache the existing dormant decision and elide empty network dispatch. Try finer solver work for sparse active colours too, since the serial path can leave most of the frame untouched. No change to colour order.

## Screening

First ten-worker clean pair (stock, trial) G 8.836 → 6.664 overall, post 4.803 → 3.087. H 1.796 → 1.614 overall, asleep .154765 → .000424. G and H end hashes, unsettled, scheduled and fault counters agree. The large H ratio concerns exclusively 527 already-asleep frames. Run a G ablation without the scheduling change before final paired runs.

The sparse-only G ablation (sparse-g-10-time.log, trial.patch with original stages.rs) gave 8.712 overall, 5.531 late and 4.208 post, against 8.836/6.111/4.803 stock. Most of the observed improvement depended on scheduling the remaining solves. This is one ablation and is sensitive to host load. Final version additionally records readout IDs at schedule construction.

## Mechanism and invalidations

* On the one-step narrow search reuse sorted active run indices when they cover under a third of pairs and the epoch and mask still cover every awake side. Wake speed and quiet checks, packing, anchors and sleep neighbours use those IDs, preserving original pair order and absolute point addresses. Every access checks for newly awake trees. Impacts keep the full supporting-impulse scan, disturbances keep full island propagation and wall cleanup. Sleepers newly frozen during solving are filtered. Multi-step detection uses the original path. There are still tree mask scans and ID copies, dense slot writes, and global impulse rescaling on length changes.
* The same schedule records every loop and every awake tree joint. Recheck sleep before reading forces, retain the existing welded and coupling passes, invalidate the cached member stress at load writes, and still consider every overload on every break pass. Topology invalidation follows the existing structure counter. Stress assumes the current immutable section and material and the existing teleport reset. Future load or material setters must invalidate it.
* Once the original unchanged asleep exit succeeds, repeated World::step can increment the step counter directly. Forces append pushes, valid drive writes clear the flag, edits invalidate the plan, merge and reload queues force normal processing. Coupled steps still execute; Stage clears empty lines and skips both wide submissions only with no networks. Controls still run. No stored next-state results.
* Extend the archive's medium-load subdivision to 64–255 bundles, so smaller colours have claims for other workers too. The stock broadcast decision uses block count times 16, so subdividing activates parallel runs on some previously serial sizes. Overflow remains ordered. All sizing thresholds are experimental. This does not parallelize dependent rows within a colour overflow or change iterations.

Source basis is the archived kn-physics world/{active,sleep,step,readout,breaks,anchors,api}.rs, kn-constraint lone/{constraint,stages}.rs, kn-stress stage.rs and the prior local studies named above. No external code.

## Paired clean release results

Ten workers configured, engine's normal pool selection. Two runs each, opposite order, arithmetic means of window wall times per 60 Hz frame in ms. No profiler, no state hashing inside timed windows. All controls, changes, dispatch, scheduling, cache construction, invalidation, fallback and solve included. See comparison for both individual pairs and *-10-time*.log for hashes and counters.

|Window (frames)|Stock|Delta|Ratio|
|---|---:|---:|---:|
|B cold 0–600|56.367|57.458|0.981×|
|G cold 0–3300|8.959|6.699|1.337×|
|G 0–600|13.604|11.895|1.144×|
|G 600–2100|9.902|7.187|1.378×|
|G late 2100–2700|6.120|3.831|1.598×|
|G post 2700–3300|4.795|3.152|1.521×|
|H cold 0–600|1.887|1.686|1.119×|
|H falling 0–30|20.298|19.909|1.020×|
|H settling 30–73|10.304|9.627|1.070×|
|H through sleep 0–73|14.411|13.852|1.040×|
|H already asleep 73–600|0.151594|0.000436|347.7×|

H saves only 0.151 ms per already-asleep frame. This is a dispatch and bookkeeping result. G late is the strongest active window at 1.60× (1.67× and 1.53×). The full cold G gains 2.26 ms per frame. B pairs disagree on direction, 0.939× and 1.025×. B remains 20.9 and 31.4 times the requested budgets. The host is shared, and two pairs do not establish a small effect. Zero refused inputs and integration/network faults. Both orders match all stock end hashes, counts, scheduled searches and unsettled counts. No active 20× result.

The 2200-step external wake/edit driver agreed byte for byte across stock and candidate at widths 1 and 10, including the initial asserted sleeping support. See *wake*.log.

Copied release tests in 20 core packages passed, 319 library tests with four pre-existing ignores and one doctest (tests.log, docs.log). No app built. The edit driver recorded 1204 wholly sleeping steps. G trace cmp passed all four runs (SHA-256 754349f68095e48557fdbfe136bad28a3ac7263ee49023f8e5ba254e48e882d7). git apply --check passed on the saved original sources.

H trace cmp passed all four runs, SHA-256 884d6414962f7d9b82238eb1708dd4f02a5987899d3989c66db53011f6be6309. It includes every moving step and the dormant path. Neither G nor H changed the stock unsettled diagnostic.

B trace cmp passed all four runs, SHA-256 9c675def21d0fc41378cadc91cd280248d2a6372c46cf1562f3c0602b085483a. See digests and validate.sh. Largest recorded benchmark or replay RSS 400 MB rounded. All 12 traces contain exactly 1200 records each. Full state here means the stress gate serialization, with additional detection and load digests. Scratch schedules are not serialized.

## Next experiment

Do not adopt this bundle for active fleets. To go beyond sleeping work, first instrument exact dependency chains across the *active* solve. Compile a persistent task graph per topology, with edges for each prior write read by another row, tree, port or shared body, and explicit barriers for world split and any ordered reductions. Replay the operation schedule on live data, never stored states. Rebuild affected ranges on contact or control topology changes. Measure weighted longest path and total CPU work divided by effective cores before implementing a scheduler. If either exceeds 2.75 ms, scheduling cannot do it. A second lever would need much less work per active solve, e.g. generated straight-line batches across independent, structurally identical hydraulic stamp and tree operations, keeping per-machine values and reduction order. Even that has no demonstrated 20× path on this CPU.

