# Scene G's pile: why it never slept, and making it sleep (#84)

**The pile now sleeps, but G is not inside its 6 ms budget.** Three changes, all in a copy of the core at `22a9861`, let G's fallen pile go quiet:
- **Persistent sticking anchors** stop most of the creep.
- **A sleep test on where a tree goes**, not on its end-of-step velocity, ignores the solver's phantom velocities.
- **Sleep decided tree by tree next to what moves**, instead of island by island, stops one rocking fragment from holding 1,800 bodies awake.

**Results at ×1, ten workers.**
- **The scene as built (buckets poured until full):** the second half of a 16 s run went from 20.3–29.7 to **12.9–14.0 ms a frame**, about 1.6–2×. About 280–330 trees stay awake against about 690 before, because the pour is an external input that holds the poured buckets, their roped fragments and the trees touching them awake. The buckets fill between 9 and 45 s.
- **The same pile with the pour stopped at 3 s**, a diagnostic for "after the pour": frames fall from about 20 ms to **6.7 ms by 16 s**, with 27 trees awake. The baseline stays at about 19.5 ms with about 650 trees awake for good.

**Checks:**
- All 263 library tests of the 20 crates pass: the core's 258 plus 5 new ones, with the same 5 ignored as the baseline.
- Hashes are identical on 1 and 10 workers, each run twice.
- The fuzz piles stay at 0 failures over 3 minutes from seed 300000.
- With every switch off (`KN_ANCHOR=0 KN_RANGE=0 KN_LOCAL=0`), the motion is bit-identical to the copied core.

## Measurement

- **Workspace:** the 20 crates of the core at `22a9861` (`git archive`), as in the train spike. `base/` is the same copy with only the diagnostic tooling, built separately as the "before".
- **Build and machine:** release builds (thin LTO) on an Apple M4. Every build and run went through [run.sh](run.sh): one job, `nice`, silent, and started only when the 1-minute load was under 6.
- **Load:** other agents were using the machine, and the load sat between 5 and 6.8 during the timings. Timings are paired by round, and the whole table is in [timing.txt](timing.txt).
- **The bench:** [examples/gpile.rs](crates/kn-stress/examples/gpile.rs) steps scene G exactly as the stress bench does: `kn_stress::build`, four 240 Hz steps a frame, and the scene's own pour. Each second it prints:
  - the frame time and the awake links;
  - the awake trees, by speed band and by how far they actually went;
  - each creeper's contact states;
  - the island sizes;
  - a motion-only hash, FNV over every body's pose and velocity bits.
- **Peak memory:** about 80 MB at ×1.

| ms a frame, ×1, ten workers | Round 1, overall / second half | Round 2, overall / second half |
|---|---:|---:|
| Before, as built (pour on) | 22.6 / 20.3 | 27.9 / 29.7 |
| **After, as built (pour on)** | **14.9 / 12.9** | **16.0 / 14.0** |
| Before, pour stopped at 3 s | 24.9 / 30.9 | 19.3 / 19.7 |
| **After, pour stopped at 3 s** | **13.6 / 8.9** | **12.3 / 8.8** |

**Bodies awake over time** (awake links out of 2,022, and kinetic energy; round 2, from `t-*-r2.txt`):

| t (s) | Before, pour on | **After, pour on** | Before, pour stopped | **After, pour stopped** | After, pour stopped: ms a frame |
|---:|---:|---:|---:|---:|---:|
| 3 | 726 (2,758 J) | 718 (1,815 J) | 726 | 718 | 23.4 |
| 4 | 700 (22.8 J) | 624 (8.7 J) | 670 | 565 | 19.0 |
| 5 | 698 (3.3 J) | 516 (6.9 J) | 654 | 390 | 16.3 |
| 6 | 700 | 449 | 653 | 223 | 14.0 |
| 8 | 702 | 312 | 653 | 167 | 12.2 |
| 10 | 700 (3.7 J) | 299 (1.8 J) | 649 (3.2 J) | 127 (1.0 J) | 10.0 |
| 12 | 692 | 317 | 651 | 56 | 9.3 |
| 14 | 683 | 328 | 651 | 68 | 7.5 |
| 16 | 672 (4.0 J) | 279 (3.6 J) | 657 (3.1 J) | **27 (0.2 J)** | **6.7** |

The pile comes to rest at about 4 s. With the pour stopped, half of it sleeps within 2 s of that and 90 % within 8 s. The tail is set by rockers, described below. The kinetic energy is never above the baseline's after 3 s; sleep only ever removes energy, since it zeroes a tree's velocities.

## Diagnosis: what kept the pile awake

The pile is one island of about 1,700–1,800 bodies (about 690 trees, most of them welded composites). The core sleeps an island only when **every** tree in it has read slower than 5 cm/s for 0.5 s. That never happened, for four separate reasons, each measured ([base-diag.txt](base-diag.txt), [base-run.txt](base-run.txt)):

1. **Phantom velocities, not motion.** At 8 s, 515 awake trees read 1–5 cm/s and 90 read 5–50 cm/s at a step's end, yet in a whole second 455 of the slow ones went only 1–10 mm.
   - **A traced fragment:** it read 17 mm/s for 2 s while its centre moved 1 mm/s.
   - **The cause:** the relaxing pass leaves part of each step's `g h` (41 mm/s) in a deep pile, and the next biased pass takes it back as position.
   - **More relaxing passes do not remove it:** 2 and 4 outer passes ([r2-p3.txt](r2-p3.txt), [r4-p3.txt](r4-p3.txt)) left the same 530-odd trees at 1–5 cm/s, and cost 25–37 ms a frame.
2. **Creep.** Most trees really moved 1–10 mm/s; 394 of about 700 went past 2 mm a second at 8 s.
   - **Why it accumulates:** friction holds each substep's displacement at zero, but it keeps no memory between steps, so every step's unconverged slip adds up.
   - **Where it comes from:** the bob (0.2–0.5 mm at about 30 Hz, decisions §30–§31) is the normal side of the same residual.
3. **Rockers and slow topples.** At any time 5–15 fragments really move 1–10 cm a second.
   - **Rockers:** two- to four-body welded fragments flip back and forth by about 15 mrad, with ω up to 0.23 rad/s ([p3-trace.txt](p3-trace.txt)). Each carries about 0.01 J and keeps rocking for good.
   - **Slow topples:** a few fragments tip 25 mrad and stop, which is real settling.
   - **Effect:** under the island rule, any one of them keeps the whole pile awake.
4. **The pour.** The scene sets every bucket's mass every step until it is full (50–250 N/s into 2,260 N, so full between 9 and 45 s), and `set_mass` zeroes the bucket's still time.
   - **Effect:** every bucket lying in the pile, and every fragment tied to it by its rope, blocks the island's sleep however still it is.
   - **Isolated:** stopping the pour at 3 s with the core's rules changes nothing (650 awake, [p3-a0-r0.txt](p3-a0-r0.txt)), because reasons 1–3 already block sleep.

Tried and lost on the way, each measured:
- Two and four outer relaxing passes (above).
- A 5 mm window instead of 2 mm with island sleep: about 10 movers still blocked the island.
- An island rule split only at moving trees (sets joined through still contacts): a few trees flickering fast reset the 370-tree set's clock every update.
- The core's touch wake (`v + ω > 0.1`, which adds a turn rate to a speed), and island-wide wakes on every touch: each rocker's touch woke 250–500 trees.

## What was built

Each change sits behind a switch, so A/B runs are possible. With all three off, the motion is the copied core's bit for bit (motion hash `c22cb63b03ed95fd` at 300 frames, before and after).

### 1. Persistent sticking anchors (`KN_ANCHOR`, default 0.25)
- **Fields:** [point.rs](crates/kn-contact/src/point.rs) gives each `ContactPoint` a `stick: [DVec3; 2]` (a material point on each body) and an `anchored` flag. [narrow.rs](crates/kn-contact/src/narrow.rs) carries them to the new point it matches, whether matched by features or within 1 cm.
- **Step end** (`World::update_anchors`, [spike.rs](crates/kn-physics/src/world/spike.rs)):
  - A point that sticks (`|λ_t| < 0.999 μ λ_n`, flat on both sides) keeps its anchor while the two anchors stay within 1 mm in the tangent plane.
  - A point that sticks without an anchor gets a fresh one at zero tangential error.
  - A point that slides, parts or rolls (a round side) is released.
- **The packed solver** ([bundle.rs](crates/kn-constraint/src/lone/bundle.rs), `anchor_pull`):
  - It folds `0.25 ×` the anchor's tangential error, clamped to 2 mm a substep, into the friction rows' drift.
  - The biased pass therefore moves the point back by that much, while the relaxing pass, which sets the velocities, never sees it.
  - The rows stay clamped to their cone, so an anchor can never hold a slope steeper than `atan μ`.
- **Sources:** Cundall and Strack (1979), the tangential spring of a sticking contact; `docs/research/contact-model.md`, "persistent sticking anchors". The 0.25 per substep is Baumgarte's feedback at `β = 0.25 / h`.
- **Effect:** in G, the trees going past 2 mm a second at 8 s fell from 394 to 88–92 ([run-v2-creep.txt](run-v2-creep.txt)). The share is not sensitive: 0.1 and 0.5 gave 84 and 73 creepers at 10 s, and 0.25 gave 57–92 across runs ([m-*.txt](.)).

### 2. Sleep on where a tree goes (`KN_RANGE`, default 2 mm; [rest.rs](crates/kn-articulation/src/rest.rs))
- **The window:** each tree keeps its links' poses at the start of a window (`Tree::rest`, `rest_age`). Its excursion is each link's centre displacement plus `π sin(θ/2)` times its reach (a bound on the turn); the core's `link_reach` handles composites.
- **When it counts as still:** when its fastest point reads under 5 cm/s, the core's rule unchanged, **or** when it has stayed within 2 mm since its window started.
- **A slow creep:** a tree that took 0.5 s or more to pass 2 mm also counts as still. That is an average under 4 mm/s, a twelfth of the core's 5 cm/s; the window then starts again.
- **Without that age rule**, creepers flickered "fast" each time their window renewed.
- **Sources (ideas only):** Box2D (`b2_timeToSleep`) and Bullet (`btRigidBody::updateDeactivation`) sleep on velocity over a time; this rule tests the motion that velocity stands for, over the same time.

### 3. Sleep decided next to what moves (`KN_LOCAL`, default on; [sleep_local.rs](crates/kn-physics/src/world/sleep_local.rs))
- **Blocking:** an awake tree that moves (rule 2), or that something outside the solver acted on since the last update (`Tree::poked`, set wherever the interface wakes a tree: a force, a mass, a joint, a rope, a teleport, a split). Every tree in its link group (couplings, ropes and loop joints) blocks with it.
- **Held:** an awake tree with a contact pair (pushing or speculative) with a blocking tree. Its still time stays at zero.
- **Falling asleep:** any other tree counts its own still time. It falls asleep once that reaches 0.5 s, its whole link group is ready, and no drive acts in the group.
- **The mass rule:** a tree may fall asleep beside an awake neighbour only if it is at least as heavy, or that neighbour falls asleep in the same update (found to a fixed point).
  - **Why:** a sleeper is a wall to an awake neighbour. That is nearly right for a heavier sleeper and wrong for a lighter one, which the neighbour would push.
  - **What it fixed:** without it, three fuzzed piles flung 0.3 kg boxes to 400–4,800 m/s from under tonne blocks (seeds 300565, 300601, 300737).
- **Waking** ([step.rs](crates/kn-physics/src/world/step.rs)):
  - **A touch:** the core's touch test reads the toucher's speed at its contact points with the sleeper, the most of them, instead of `v + ω`. A tree rocking on its contact turns about it.
  - **What a touch wakes:** the touched tree, and the sleepers it pushes on (one contact, so a blow passes to the supports: without that, the core's `a_sleeping_stack_woken_from_above_keeps_its_places` saw the member pop up 0.15 mm). Not their whole island.
  - **Quiet wake:** a sleeper pushing on an awake blocking tree is woken alone. So the wake spreads as far as the motion does.
  - **Island wake:** a tree woken from outside (a force, an edit) or newly added still wakes its whole island, as in the core.

## Checks

- **Library tests** ([tests-final.txt](tests-final.txt), [tests-base.txt](tests-base.txt)): all 20 crates, release, one test thread, `--no-fail-fast`.
  - **After:** 263 passed, 0 failed, 5 ignored.
  - **Baseline copy:** 258 passed, 0 failed, the same 5 ignored (#90, #43, #92, #59 and the reduction tool).
  - **Coverage:** every contact, stack, slope, friction, rest and sleep test passes unchanged. That includes `a_box_on_a_gentle_incline_holds_still` (slide under 1 mm in 2.5 s), the column, crossed-member and composite sleep tests, the wake tests (`a_light_box_*_is_not_flung`, `removing_a_sleepers_support_wakes_it`), and the pile seeds on one worker and four.
  - **No assertion was relaxed.**
- **New tests** ([tests/gpile.rs](crates/kn-physics/src/tests/gpile.rs)); all pass with the fix and with every switch off:
  - **`a_box_tipped_just_past_its_edge_topples`:** 5 and 20 mrad past balance. At 5 mrad its points stay under 5 cm/s for the first 0.5 s, which a velocity test alone reads as rest; the window sees 2 mm in 0.3 s.
  - **`a_box_on_a_slope_just_past_its_friction_slides_on`:** 32° against a friction angle of 31.0°; slides `½ g (sin θ − μ cos θ) t²` within 10 % and stays awake.
  - **`a_box_on_a_slope_within_its_friction_holds_and_sleeps`:** 20°; under 0.5 mm in 3 s, then asleep.
  - **`a_woken_pile_takes_the_blow_and_sleeps_again`:** a 16-member log cabin of G's members sleeps; a dropped block wakes it; the kinetic energy never passes what the block brought (no gain); it sleeps again within 3 s, with every member within 2 cm.
  - **`a_sleeping_tower_knocked_at_its_base_falls_whole`:** six boxes; the top box is awake 0.3 s after the blow and comes down with the rest.
  - Two expectations of mine were first wrong and were set from the physics, checked against the core: a 20 kg block really does knock a 12 kg member off (0.31 m, same in the core), and a tower losing its base drops one box less the 0.5 mm gaps (0.299 m).
- **Determinism** ([determinism.txt](determinism.txt)): G for 720 frames on 1 and 10 workers, each twice, gave one hash, `9994d35a159de499`, and one motion hash, `46cc99a393fb66ac`. The anchor pass, the window and local sleep are all ordered passes or reductions in index order.
- **Fuzz** (3 min from seed 300000; [fuzz-new.txt](fuzz-new.txt), [fuzz-base.txt](fuzz-base.txt)):

  | | Seeds | Piles | Circuits | Coupled | Chains |
  |---|---|---:|---:|---:|---:|
  | After | 300000–300894 | **0 of 224** | 0 | 1 (#72) | 186 (#43) |
  | Baseline | 300000–300932 | 0 of 233 | 0 | 1 (#72) | 193 (#43) |

## What is left, and why G is not at 6 ms

- **The pour.** While buckets fill (to 45 s), about 160 trees block (80 buckets and their roped fragments) and about 60 more are held. That is the scene's own continuing input, and waking for it is right: a mass change must reach welds that could break.
  - **A real policy question:** a mass change could poke only when it is large relative to the mass at the last sleep. That is a modelling decision, which this spike did not take.
- **Rockers.** About 5–15 fragments flip back and forth for good; each wakes its neighbourhood for at least 0.5 s, so 20–70 trees churn. They gain energy from the solver, and their source was not found here. The next suspect is the soft biased pass on a two-point edge contact landing each side.
- **The floor with the pile asleep** (profiled 13–16 s with the pour stopped, [prof-final-floor.txt](prof-final-floor.txt), ms a step, profiled build):
  - **Detection over every body every step:** broad 0.25 + narrow 0.37. A sleeper keeps its pairs, and they are re-collided.
  - **Wake scans:** 0.27.
  - **This spike's own passes:** anchors 0.14 + local sleep 0.16. Both walk every contact every step, sleeping pairs included, and run serially: that is about 1.2 ms a frame to remove.
  - **The intact masts' joint blocks** in the general solver.
  - G cannot reach 6 ms without skipping sleeping pairs in detection and in these passes.

## Adoption recipe

1. **Anchors.** Port the `stick` and `anchored` fields (`kn-contact`), their carry in `narrow.rs`, `anchor_pull` in `Bundle::refresh` and the step-end update. Make them unconditional at a share of 0.25.
   - **Before porting:** move the step-end update into `lone_store` (the packed points only, done in parallel), and skip sleeping pairs.
   - **The general solver's contact rows** can take the same drift fold later.
2. **The window.** Port `Tree::rest`, `rest_age`, `excursion`, `renew` and the `in_range` term of `speed`, with `SLEEP_RANGE = 2 mm` and `WINDOW = SLEEP_TIME`.
3. **Local sleep.** Port `sleep_local.rs`, the `poked` and `touched` flags at the interface's wake sites, the contact-speed touch test, the one-hop wake of pushed supports, the quiet wake, and wakes from disturbed trees only.
   - **Before porting:** compute the blocking, held and mass passes over awake trees' pairs only, on the pool.
   - **Keep the mass rule.** Delete the switches, the `KN_SLEEPDBG` prints and `spike.rs`'s readouts.
4. **Keep the new tests** in `tests/gpile.rs`. Add G's awake-count trajectory as a bench line: with the pour stopped, under 100 awake by 12 s.
5. **Accept one hash change for every scene** that has contacts at rest.
6. **Next:**
   - the floor: skip sleeping pairs in detection, the wake scans and the anchor pass;
   - the rockers' energy source;
   - the owner-level question of how a slow mass change wakes.

## Reproduction

```sh
./run.sh build && cp target/release/examples/gpile target/gpile-v13     # the bench (BIN= picks a binary)
(cd base && ./run.sh build)                                             # the "before"
BIN=target/gpile-v13 ./run.sh 1 960 60                                  # 16 s, a report a second
KN_POUR_STOP=3 BIN=target/gpile-v13 ./run.sh 1 960 60                   # the pour stopped at 3 s (diagnosis)
KN_ANCHOR=0 KN_RANGE=0 KN_LOCAL=0 BIN=target/gpile-v13 ./run.sh 1 300   # the core's rules, bit for bit
HASH=1 RAYON_NUM_THREADS=1 BIN=target/gpile-v13 ./run.sh 1 720          # determinism (and =10)
./run.sh tests --no-fail-fast                                           # all library tests
./run.sh build --example fuzz && BIN=target/release/examples/fuzz ./run.sh 3 300000
```

Environment variables:
- **Switches:** `KN_ANCHOR` (share, 0 off), `KN_RANGE` (m, 0 off), `KN_LOCAL` (0 off).
- **Diagnosis:** `KN_RELAX` (outer relaxing passes), `KN_POUR_STOP` (s).
- **Readouts:** `KN_SLEEPDBG` (counts every 240 steps), `KN_SLEEPDBG2` (each sleep event), `TRACE` and `TRACE_CREEP` (frame), `LIST`, and `PROF_FROM` with `--features profile`.

Every run is silent (`KINETIC_SILENT=1` in `run.sh`). The spike's history is in its own local git; the Mac restarted once mid-spike, and nothing was lost.
