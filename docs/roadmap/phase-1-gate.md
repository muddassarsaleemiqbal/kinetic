# Roadmap: the quality gate that ends Phase 1

Part of [Phase 1](phase-1.md). The owner, 2026-12-24: "until you yourself are satisfied this is one of masterpieces and
most well built physics engine out there, we will move forward. I don't care if it takes some more weeks, but I want it
to be rock solid, extremely good enough, and the most performant we can go."

This page turns that into rows that pass or fail. It adds to what the plan already asks (`PLAN.md` §17.3 and §17.4, step
1.42, `design/validation.md`) and loosens none of it. The order stays the owner's: missing physics first (done), then
speed on the cloud machines as far as it goes, then speed on the owner's Mac, then this gate, then checkpoint **CP-3**.

## How it is run

1. **On one commit.** The gate starts by freezing a commit of `main`. A change to engine code after that re-runs every
   row the change can reach; a change to a core crate (`kn-constraint`, `kn-articulation`, `kn-contact`, `kn-physics`,
   `kn-implicit`, `kn-net-core`, `kn-sparse`) re-runs sections 1 to 3 whole.
2. **All rows pass.** No average over rows and no "nearly". Only the owner may waive a row or change a budget; any other number here changes by a decision that says why, before the row is run and not after.
3. **The report** is this page's tables with a result, the commit, the machine and the command in each row. It is what
   the owner sees at CP-3, failures and waivers first.
4. **A guess is marked (g).** It is a number we chose without a measurement or a source behind it. Before the freeze,
   each is either measured once and set, or left as it is; it never moves to let a result pass.

---

## 1. Solid: it does not break

| # | Must hold | Why this number | Where it stands, 2026-12-24 |
|---|---|---|---|
| S1 | **Random worlds:** 10,000 new seeds of each of the fuzzer's twelve kinds (`kn_stress::fuzz::Case`), none failed. New means never run before the freeze | With none failed in *n*, the true rate is under 3/*n* at 95 % confidence, so under 1 in 3,300 a kind. The last fault found before the speed phase failed 1 people world in 304 | 579 people worlds and 1,057 of the first kinds clean, on different commits |
| S2 | **Long random worlds:** 100 new seeds of each kind, ten minutes each, none failed | Most kinds run one second, which sees a blow and not a slow drift. 100 finds a fault of 3 % or more at 95 %. (g) for the ten minutes | The fuzzer runs a world as long as asked (`just fuzz-long`, §1448); its first runs are finding what the checks do not allow for, and the gate's own waits for the freeze, on seeds nobody has run. A world of people takes some five times its own time on a cloud machine's thread, the rest at most once |
| S3 | **Four-hour runs** of F, T6, the machines' scene, AW6, DW6, W5, P5 and L5: no fault; memory at the end within 1 % of memory after the first hour; the last hour's average frame within 10 % of the first's | Four hours, flat memory and steady frames are the plan's. 1 % over three hours in 6 GB is 20 MB an hour, below which a leak takes days to matter (g). 10 % is just over what the same program differs from itself (`speed-measuring.md`: 6 % by medians) | The harness is on main (§1443): `kn-forge soak <scene> --hours 4`, which builds a scene once, steps it against the wall clock, cuts the run into hours and judges the row's three rules itself. The machines design is wired; the others say so until their owners wire them (two lines each). **M4 run 2026-12-25, 4.00 hours, 152,393 frames, no fault; frames 8.2 % off the first hour (rule met) and memory 1.22 % above it (rule missed).** The memory is 0.9 MB on a 72 MB process, 0.3 MB an hour, where this row's own reasoning allows 20 MB an hour: at this scene's size the written 1 % is 60 times stricter than the reason given for it, so the gate's owner should read it as 1 % or 20 MB an hour, whichever is larger, or say why not. The frame rule is met but close, the last hour being the slowest (101.8 ms against 94.1), which wants a second run to tell drift from the machine. Seven scenes still to run |
| S4 | **One night:** the shared frame G1 for twelve hours on the owner's Mac, by the same rules | A game is left running overnight. (g) | Not run |
| S5 | **The same bits:** every scene of every design at ×1 on 1, 4 and all threads, and after a save and restore halfway | The plan's rule | Held scene by scene as built; to be run whole |
| S6 | **The same bits on the Mac and on the cloud machines**, for every core scene and 100 seeds of each kind | Box3D, Jolt and Rapier's strict build promise the same result on any 64-bit machine, and Box3D checks it on every change, so it is the bar and no luxury. The random worlds and long runs above are run on cloud machines. They only vouch for the owner's Mac if both compute the same numbers. If this row fails, S1 to S3 are run on the Mac instead, and the difference is an issue | Never compared |
| S7 | **Contained:** a fault planted in one vehicle leaves the other 99 stepping, and leaves a report | `PLAN.md` §22.4 | Built (1.42); to be run at the freeze |
| S8 | **The picture holds still:** `just flicker` clean on every bench of every lab, at full length, on the owner's Mac | 1.43, 1.44 | Clean on the cloud machines' software drawing |
| S9 | **No open bug** on any core label, and no known fault written down anywhere else | `PLAN.md` §13.1 | #43 open, its last seed held; #158 and #159 wait for Phase 2 by decision |

## 2. Right: it gives the true answer

| # | Must hold | Why this number | Where it stands, 2026-12-24 |
|---|---|---|---|
| R1 | **Every validation case** of `design/validation.md` and of each design's own list, inside its stated tolerance, with ngspice, SciPy and the Modelica library installed and none skipped | The tolerances are derived there case by case | All in tests; the outside tools' half to be run whole |
| R2 | **The five basic mechanisms** of the multibody community's MBS Benchmark (University of A Coruña, problems A01 to A05; González and others, *Engineering with Computers* 26, 2010: simple pendulum, N four-bars, Andrews' mechanism, Bricard's mechanism, flyball governor), at the game's 240 Hz and at a step fine enough to reach the benchmark's own error limit | Research codes are compared on them, and they hold the hard cases: linkages that pass through a singular pose, one with redundant constraints, stiff springs. At 240 Hz the row asks for a finite, bounded result with its error written down; at the fine step, the benchmark's limit | A01 and A02 are in `kn-physics` `tests/benchmark.rs` (§1418): the pendulum's period is 15 parts in a million out at 240 Hz and 1.3 in ten million at a tenth of the step, which is 77 mm and 0.7 mm over the benchmark's 845 swings against its 100 mm and 1 mm; the forty four-bars go through their singular pose and stay parallel within a hundredth of a degree. A03, A04 and A05 wait on the benchmark's own drawings for their starting poses |
| R3 | **Seven contact cases with exact answers:** a block on a slope that sticks and slips either side of its friction angle (within 0.1°); a sliding ball that ends rolling at 5/7 of its speed (1 %); a block spinning and sliding to rest (stopping distance, 1 %); a card tower and a 10:1 heavy-on-light stack that stand for ten minutes (under 1 mm of drift); a round stone arch that stands at a thickness of 0.115 of its mean radius and falls at 0.100 | Newton's and Coulomb's laws, and for the arch Milankovitch's 0.1075 (Heyman's 0.106). The arch is the severest: it stands only if every joint finds its thrust and friction together | The block either side of its angle and the ball that ends rolling at five sevenths are in `kn-physics` `tests/exact.rs` (§1415), which also records that sleep holds a block up to about a degree past its angle, by a bounded 13 mm; the leaning stack and the square stack's drift are in the same file (§1416), the card tower and the ten-to-one stack stand their ten minutes with 11 µm and 1 µm of drift against the millimetre allowed (§1453), the block that slides and turns at once is now there too (§1452: a 1 m plate on four corner points against the corners own friction integrated at 10 microseconds, 0.4441 m against 0.4442 and 0.3103 rad against 0.3090, both inside half a percent; a cube would read 1.6 percent out, which is its load shifting to the leading corners and not the solver), and the arch can now be built, on the wedge shape of §1419: it stands at 0.15 of its radius and falls at 0.13 where the exact answer is 0.1075, so the row is NOT met, and §1419 records what is known about the gap (not friction, per joint, about three contact points where a face has four corners) |
| R4 | **The step does not decide the answer:** each core scene's own readings (loads, pressures, speeds, where things come to rest) at 240 Hz against 960 Hz, over the time before its first break, within 5 % | The step is a means. 5 % is the plan's usual tolerance for a coupled machine (g). After a break a scene is chaotic, and only its totals are compared | **Run 2026-12-25 and holding:** each scene's loads and potentials within 5 % as a whole, and each great one, but for oil shut in behind a valve, whose pressure is that of the instant it closed (`kn_stress::readings`; decision §1447). Beyond the row: how long a crane rocks on its oil still goes by the step |
| R5 | **Nothing made from nothing:** in every long run of S3, soil, oil, water, gas and charge balance to their solvers' own limits (exact for soil, 1e-12 for oil), and energy that no account explains stays under 0.1 % of the energy moved | The first are the plan's. 0.1 % is ten times finer than the 1 % at which a player with the flow view could see it (g) | Soil exact in every terrain run; the energy account is per network, not yet per world |
| R6 | **Beside the best open engines** on R2 and R3 (step 1.46): Kinetic's error is the smallest, or under its own tolerance | "One of the best built" is a claim about others, so it is measured beside them | Not run |
| R7 | **A break lands in its own step:** a ram that breaks a weld on its way loses to it the weld's breaking energy and no more, within 5 %, at 240 Hz and at 960 Hz | A weld carried its load to the end of the step that broke it (§105, §109), so a fast ram was held up for 4 ms by something already broken. 5 % is R4's (g) | **Run 2026-12-25 and holding:** the ram loses 0.0661 m/s at 240 Hz and 0.0639 at 960, 3.5 % apart, and the weld takes 4.15 and 4.17 J of the 4.21 it can hold (`kn_physics::tests::break_step`; decision §1446; before it, 2.3378 and 0.6814 m/s, §1451) |
| R8 | **A car folds as cars do:** the force along the crush of IMP-02's car at 56 km/h into a flat wall lies inside the spread of full-width barrier tests of cars within 10 % of its mass, from NHTSA's own public test data, at every tenth of the crush | IMP-02 holds the energy, the time and the peak. A front could meet all three and still fold wrongly, stiff first and soft after | The curves are not in the repository; step 1.45 |
| R9 | **What is not known is said:** every constant without a source is on one list with what it moves, and none of them can move a case of R1 out of its tolerance unseen | The honest-scope rule, `design/validation.md` §1.1 | One list, [every estimate in the engine](../research/estimates.md), written by a program from the source's own words (`tools/plan/estimates.py`, §1449), with the tests that hinge on each; to be written once more at the freeze (`--check`). How a person moves is listed and not moved |

## 3. Fast: as fast as we can make it

| # | Must hold | Why this number | Where it stands, 2026-12-24 |
|---|---|---|---|
| F1 | **Every budget of every design's scenes** at ×1, average and worst, on the owner's Mac under the background load, three runs, and the shared frame G1 at 8 ms and 12 worst with each system inside its row | `PLAN.md` §17.3, `consistency.md` §3.1. They are the owner's | On cloud machines 11 of 12 core scenes are over; G1 is 355 ms |
| F2 | **Growth:** ×8 costs at most ten times ×1, in every scene that scales | "Close to linearly" is the plan's; 10 leaves a quarter for caches and sorting (g) | Measured for some scenes |
| F3 | **A hundred times the first game** (`PLAN.md` §17.1a) within 8 ms, no frame over 16.7 | The owner's bar | E at 16 is 0.88 s of physics a frame on a cloud machine |
| F4 | **Beside the best open engines** (step 1.46), on one machine, same scene, same threads: at equal error, no slower than the fastest; as each comes, at most twice the fastest's time. The scenes are Box3D's own benchmarks (its pile of 5,120 mixed hulls, its large pyramid, its grid of joints) and our H-pile. Built in Box3D here, its own scenes must first come within 25 % of a run of its own benchmark program, or the table is thrown out | Kinetic computes in double precision and the others' solvers in single, which halves how many numbers a processor handles at once: that is the twice. At equal error there is no such excuse. Box3D is the likely fastest for loose bodies. Its own figures on an M2 are 8.6 ms a step for that pile on 4 threads ([others' own figures](../research/open-engines-2026-12.md#5-others-own-figures-for-step-146)) | Rapier was 10 to 15 times faster on loose boxes on December 10, and slower than Kinetic by December 11 (`decisions.md` §1, §9) |
| F5 | **No lever left:** every idea of [what the open engines do better](../research/open-engines-2026-12.md) has its outcome beside it; and for each of the ten scenes nearest their budgets, a session that has not worked on it looks for a day and finds no change of 8 % or more that keeps the scene's hash or its accuracy | "The most performant we can go" needs an end that is not a feeling. 8 % is the smallest gain our timing can tell from noise | — |

## 4. Well built: the next person can trust it

| # | Must hold | Why this number | Where it stands, 2026-12-24 |
|---|---|---|---|
| W1 | **`just ci` green and under two minutes** on the owner's Mac; every test left out of it run once by hand | `CLAUDE.md` | To be timed |
| W2 | **The house rules with no exception:** no file over 800 lines, the layers, no `unsafe` outside the named crates, licences | `CLAUDE.md` §4, §5, §9 | 11 files are over 800 lines |
| W3 | **A fresh review of every crate** by a session that did not write it, reading the code against its cited source. Every finding that gives a wrong answer, a fault or a wrong unit is fixed before the freeze; the rest are issues | Those who write a part repeat their own mistake when they check it | Reviews stopped at round 21, before most of the crates existed. Taken up again: `docs/research/review-*.md` hold twenty-five crates so far, twenty-two of them small ones in `review-small-crates.md` and one coupling crate beside them, whose twelve faults are mended |
| W4 | **The review is itself checked:** another session reviews one crate in ten, drawn by a seed. If it finds a wrong answer that the first review missed, that crate's whole group is reviewed again | A review that finds nothing may be good code or a poor review; this tells them apart | — |
| W5 | **A stranger can use it:** a new session, given only the repository, builds a small machine that is in no scene (a hand pump filling a tipping bucket on a hinged arm), through public functions alone, in a day, and its readings match a hand calculation within 5 % | Phase 2's builder stands on these functions. (g) for the day | — |
| W6 | **Every lab played clean** by the agent player, on the frozen commit | `PLAN.md` §13.2 | Clean as each landed |

**Left out on purpose:** coverage figures and tests that plant faults in the code. `PLAN.md` §9 rules both out, and R1 to
R4 with W3 look for the same thing where it matters.

---

## Size and what it needs

- **Size:** L to XL, **8–15 agent-days** after the speed work, most of it W3, R2, R3 and mending what they find.
- **Machine time:** S1 and S3 are about a hundred core-hours each at the speeds wanted by then; the cloud machines share it.
- **From the owner:** the Mac for S4, S6, S8, F1 and W1 (two nights and a day), and a yes to what step 1.46 installs.
- **To build first:** the long-run command for every scene (S3; only people have one), the
  account of a whole world's energy (R5), and the cases of R2 and R3.
