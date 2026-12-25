# Kinetic beside the open engines (2026-12-25)

Roadmap step 1.46, for gate rows R6 and F4. The same scenes and cases in Kinetic, Box3D, Jolt, Rapier, MuJoCo and Project
Chrono, on one machine, by the programs in [`tools/beside/`](../../tools/beside/README.md). Every number below is in
`tools/beside/results/`; decisions are in `decisions.md` §1560.

## What came out

**Kinetic is the most accurate of the six on friction and on machines, and by far the slowest of the game engines on loose
bodies.**

- **F4 fails.** As each comes, Kinetic takes 940 times Box3D's time on a big pyramid, 120 times on a heap of tumbling cubes, 140 times
  on a grid of joints and 20 times on its own pile, where the row allows twice. The excuse of accuracy does not hold for loose bodies:
  with stiffer contacts Box3D is as accurate or better and still 270, 79 and 9 times faster. Jolt is 34, 35 and 5.4 times
  faster at equal error, Rapier 160, 59 and 3.8.
- **It wins one speed scene at equal accuracy:** 200 linkages in a row. The three game engines are 7 to 12 times faster and
  their linkages come apart; none of their settings reaches Kinetic's answer. Chrono comes near it at 57 times Kinetic's time.
- **R6 holds in every case but the card tower.** Kinetic has the smallest error, or one under its row's tolerance, on the
  slope, the ball, the plate that slides and turns, the ten-to-one stack, the pendulum and the linkage.
- **The card tower of real cards falls** in Kinetic within a second, at 240 and at 960 steps. Box3D and Rapier hold it as they come, Jolt with more
  rounds. The test that says Kinetic's stands ten minutes (§1453) builds a V and not a Λ, and reads the stillness of a
  fallen heap.
- **The arch: Box3D is a little better.** At game settings Box3D's stands from 0.125 of its radius and Kinetic's from 0.14. With contacts of
  240 Hz in steps of 1/1,920 s Box3D's stands from 0.11 and Kinetic's from 0.115 (tried in steps of 0.005; exact for a round arch 0.1075, for these twenty
  stones 0.1088). Kinetic's settles 18 mm at game settings where Box3D's settles 80 to 110 mm.

## Accuracy

What each column is, and what is right:

| Case | Right answer |
|---|---|
| Creeps below the angle | A block on a slope 0.1° under its friction angle, 5 s: it stays |
| Slides above it | The same, 0.1° over: 249.5 mm by Newton's law and Coulomb's |
| Ball's rolling speed | A ball set sliding ends rolling at 5/7 of its speed |
| Plate, way and turn | A 1 m plate on its four corners, sliding and turning at once, 2 m/s with 2 rad/s and 0.5 m/s with 6 rad/s, against its corners' own friction integrated at 10 µs |
| Card tower | Two storeys of 88 × 63 × 5 mm cards, two leaning and one flat on each, for ten minutes: how far the farthest went |
| Ten times larger; 10 kg on 1 kg | The same tower at ten times the size; one 10 kg block on one of 1 kg; ten minutes each |
| Thinnest arch | Twenty voussoirs over a half circle: Milankovitch's 0.1075 of the radius; ten seconds |
| Pendulum's period | A metre long, let go level, against the elliptic integral, 100 s |
| Four-bars | Forty linkages in a row, whose cranks turn as one; their energy stays |

#### As it comes

| Engine | Creeps below the angle | Slides above it | Ball's rolling speed | Plate 1: way, turn | Plate 2: way, turn | Card tower | Ten times larger | 10 kg on 1 kg | Thinnest arch (0.1075) | Pendulum's period | Four-bars apart | Their energy |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **Kinetic** | 70.3 µm | +0.028 % | 0 | -0.024 %, +0.47 % | -0.27 %, +0.11 % | falls | 1.8 mm | 731 µm | 0.14 | 0 | 4e-05 rad | +0.31 % |
| Box3D | 5.88 mm | -96 % | -0.13 % | -9.1 %, -70 % | -82 %, -3.6 % | 3.98 mm | 4.53 mm | 4.76 mm | 0.125 | -0.25 % | 0.1 rad | +2.7 % |
| Jolt | 142 µm | -99 % | 0 | -12 %, -74 % | -84 %, -7.8 % | falls | 5.75 mm | 3.17 mm | 0.2 | -13 % | came apart | flies apart |
| Rapier | 4.32 mm | -96 % | -0.17 % | -9.1 %, -70 % | -82 %, -3.6 % | 4.81 mm | 4.48 mm | 4.65 mm | 0.2 | -9.4 % | came apart | +88 % |
| MuJoCo | 101 mm | +36 % | -0.013 % | +7.1 %, +56 % | +8.5 %, +10 % | falls | falls | 537 µm | none | 0 | 0.05 rad | +1.6 % |
| Chrono | 3.13 mm | +1.3 % | +56 ppm | -1.7 %, -1.1 % | -10 %, -10 % | falls | falls | falls | 0.3 | -13 % | 0.0007 rad | +0.59 % |

#### With finer steps

| Engine | Creeps below the angle | Slides above it | Ball's rolling speed | Plate 1: way, turn | Plate 2: way, turn | Card tower | Ten times larger | 10 kg on 1 kg | Thinnest arch (0.1075) | Pendulum's period | Four-bars apart | Their energy |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **Kinetic** | 70.7 µm | +0.028 % | 0 | +0.011 %, +0.18 % | -0.06 %, +0.062 % | falls | 1.72 mm | 813 µm | 0.14 | 0 | 5e-08 rad | +0.015 % |
| Box3D | 102 µm | +5.4 % | -0.037 % | -8.3 %, -69 % | -81 %, -2.4 % | 3.18 mm | 63.3 mm | 5.13 mm | 0.115 | -0.082 % | 0.007 rad | +1.1 % |
| Jolt | under 1 µm | +0.085 % | +3.5 ppm | -9.1 %, -70 % | -82 %, -3.6 % | 82.5 µm | 77.9 µm | 71 µm | 0.125 | -9.4 % | came apart | flies apart |
| Rapier | 84.4 µm | +3.3 % | -0.012 % | -8.3 %, -69 % | -81 %, -2.4 % | 5.46 mm | falls | 5.07 mm | 0.17 | -3 % | 0.002 rad | +3 % |
| MuJoCo | 183 µm | +14 % | -0.024 % | -0.21 %, +0.93 % | -7 %, +0.05 % | falls | falls | 1.34 mm | 0.14 | 0 | 0.04 rad | +1.3 % |
| Chrono | under 1 µm | +0.017 % | +39 ppm | -1.1 %, +3.2 % | -4.2 %, -5.7 % | falls | falls | under 1 µm | 0.25 | +1.4 ppm | came apart | flies apart |

#### With stiffer contacts and finer steps

| Engine | Creeps below the angle | Slides above it | Ball's rolling speed | Plate 1: way, turn | Plate 2: way, turn | Card tower | Ten times larger | 10 kg on 1 kg | Thinnest arch (0.1075) | Pendulum's period | Four-bars apart | Their energy |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **Kinetic** | 1.11 µm | +4 ppm | 0 | -54 ppm, +0.089 % | -0.037 %, +64 ppm | falls | 22.6 µm | 11.4 µm | 0.115 | 0 | 2e-07 rad | +55 ppm |
| Box3D | 108 µm | +4.1 % | -0.029 % | -8.3 %, -69 % | -81 %, -2.4 % | 4.19 mm | 37.2 mm | 87.1 µm | 0.11 | -9.6 ppm | 0.001 rad | +0.1 % |
| Rapier | 70.1 µm | +3.3 % | -49 ppm | -8.3 %, -69 % | -81 %, -2.4 % | falls | falls | 2.66 mm | none | -3 % | 0.002 rad | +3 % |

How to read them:

- **Block just above its angle.** Box3D, Jolt and Rapier put it to sleep as they come, so it stops after 4 to 11 mm. That is a choice for games
  and not a fault of their friction: with sleep off they slide within 6 %.
- **The plate.** Box3D, Jolt and Rapier turn it far too little at any step. They take a face's friction in one piece, and Kinetic
  takes each corner's. A plate that presses evenly over its whole face would go 0.4438 m and turn 0.559 rad in the first case; theirs matches that no better.
- **The pendulum and the linkage** run on Kinetic's ordinary joints. With its machine solver on, the period is out by 4 parts in 10¹⁰, the
  cranks are 8 × 10⁻⁵ rad apart and the energy moves 0.67 %.
- **The card tower is a hard scene to be fair with.** Its cards meet edge on edge, so how contacts are found decides it as much as how they are
  solved, and stiffer or finer settings drop towers that stood (Rapier's, and half of Box3D's). It is no proof that one engine's friction is better. It is a tower a player will build.

## Speed

Milliseconds for a sixtieth of a second on 4 threads, without the first frame, which builds what the others keep. "As it comes"
is each engine's own default. "Equal error" is the cheapest setting tried whose error is no larger than Kinetic's; an engine
without such a row has none among the settings in `engines.py`. A run is cut after 90 s of stepping.

#### Box3D's large pyramid: 5,050 cubes, 120 frames. Error: how far the top sinks

| Engine | Set | ms a frame | Worst | Error | Times faster than Kinetic |
|---|---|---|---|---|---|
| **Kinetic** | as it comes | 2,030 | 4,270 | 71.9 mm | 1 |
| Box3D | as it comes | 2.17 | 7.06 | 900 mm | 940 |
| Jolt | as it comes | 14.1 | 17.3 | 1.31 m | 140 |
| Rapier | as it comes | 4.19 | 5.32 | 830 mm | 490 |
| MuJoCo | as it comes | 10,100 | 17,900 | cut at 10 frames | 0.2 |
| Chrono | as it comes | 2,200 | 2,820 | cut at 42 frames | 0.92 |
| Box3D | equal error: hz=60 substeps=16 stiff=120 | 7.44 | 11.5 | 46.3 mm | 270 |
| Jolt | equal error: hz=240 iters=10 position=2 | 60 | 76.6 | 38.1 mm | 34 |
| Rapier | equal error: hz=60 substeps=16 stiff=120 | 12.4 | 16.7 | 44.1 mm | 160 |

#### Box3D's grid of joints: 10,000 balls on ball joints, hung from its top row, 100 frames. Error: how far the farthest ball moved

| Engine | Set | ms a frame | Worst | Error | Times faster than Kinetic |
|---|---|---|---|---|---|
| **Kinetic** | as it comes | 479 | 1,940 | under 1 µm | 1 |
| Box3D | as it comes | 3.54 | 5.64 | 258 mm | 140 |
| Jolt | as it comes | 8.49 | 15.7 | 950 mm | 56 |
| Rapier | as it comes | 4.53 | 6.54 | 69.1 mm | 110 |
| MuJoCo | as it comes | 2,270 | 3,190 | cut at 40 frames | 0.21 |
| Chrono | as it comes | 547 | 858 | 19.8 mm | 0.88 |

#### 200 four-bars in a row, 401 bodies, 5 s. Error: cranks that should turn as one, apart

| Engine | Set | ms a frame | Worst | Error | Times faster than Kinetic |
|---|---|---|---|---|---|
| **Kinetic** | as it comes | 3.74 | 7.47 | 0.0001 rad | 1 |
| Box3D | as it comes | 0.311 | 0.414 | came apart | 12 |
| Jolt | as it comes | 0.52 | 1.85 | came apart | 7.2 |
| Rapier | as it comes | 0.433 | 1.09 | came apart | 8.6 |
| MuJoCo | as it comes | 2.36 | 3.39 | 0.03 rad | 1.6 |
| Chrono | as it comes | 13.3 | 14.4 | 0.002 rad | 0.28 |

#### 5,120 cubes tumbling in a heap, 500 frames. Error: root mean square overlap

| Engine | Set | ms a frame | Worst | Error | Times faster than Kinetic |
|---|---|---|---|---|---|
| **Kinetic** | as it comes | 328 | 724 | 22 mm | 1 |
| Box3D | as it comes | 2.64 | 6.06 | 27.2 mm | 120 |
| Jolt | as it comes | 7.38 | 22.6 | 149 mm | 44 |
| Rapier | as it comes | 5.47 | 14.2 | 20.1 mm | 60 |
| MuJoCo | as it comes | 293 | 6,830 | cut at 321 frames | 1.1 |
| Chrono | as it comes | 208 | 838 | cut at 436 frames | 1.6 |
| Box3D | equal error: hz=60 substeps=16 stiff=120 | 4.13 | 8.92 | 20.9 mm | 79 |
| Jolt | equal error: hz=60 iters=40 position=8 | 9.32 | 24.5 | 19.6 mm | 35 |
| Rapier | equal error: hz=60 | 5.53 | 14.5 | 21.8 mm | 59 |

#### Kinetic's scene H: 10,000 boxes in small stacks, 600 frames. Error: root mean square overlap

| Engine | Set | ms a frame | Worst | Error | Times faster than Kinetic |
|---|---|---|---|---|---|
| **Kinetic** | as it comes | 3.67 | 61.2 | 145 µm | 1 |
| Box3D | as it comes | 0.183 | 11.1 | 993 µm | 20 |
| Jolt | as it comes | 0.453 | 8.19 | 576 µm | 8.1 |
| Rapier | as it comes | 0.495 | 36.5 | 1.01 mm | 7.4 |
| MuJoCo | as it comes | 292 | 392 | cut at 310 frames | 0.013 |
| Chrono | as it comes | 1,200 | 2,290 | cut at 76 frames | 0.003 |
| Box3D | equal error: hz=60 substeps=16 stiff=120 | 0.408 | 9.32 | 65.1 µm | 9 |
| Jolt | equal error: hz=60 iters=40 position=8 | 0.675 | 12.6 | 77.9 µm | 5.4 |
| Rapier | equal error: hz=60 substeps=16 stiff=120 | 0.96 | 48.6 | 64.2 µm | 3.8 |

The grid of joints needs a word: Kinetic's balls move 10⁻¹³ m, which nobody can see. If 3 mm were enough, Box3D would take
97 ms, Rapier 54 to 102 and Jolt 207, against Kinetic's 479.

### Why Kinetic loses, for the owners of scenes G and H

[Cause by cause](beside-the-open-engines-factors-2026-12.md) has the full measurement; this was the first look.

Measured by turning Kinetic's own settings, no code changed (the build of midday, before §1514):

1. **Sweeps.** `contact_sweeps` and `bias_sweeps` are 32. On the pyramid, 1, 2, 4, 8, 16 and 32 give 248, 311, 424, 586, 975 and 1,440 ms
   and the top sinks 86, 62, 63, 70, 62 and 66 mm: from two on, the same pyramid at 4.6 times less. On the tumbling cubes 121 to 236 ms,
   with the same overlap.
2. **Split substeps (§125).** A tall stack is cut into up to 5 substeps for each of 4 steps a frame.
3. **The broad phase and the exact narrow phase when all is moving.** With 2 sweeps, `in_cell`, `query` and `narrow::advance::comes` lead
   the cubes, and only 1.8 of 4 threads are busy.
4. **What the others do instead.** Many short substeps with one sweep each and the contacts found once a frame. Box3D's best setting here
   is 16 substeps a frame, contacts of 120 Hz and contacts found 60 times a second: 7.4 ms with 46 mm of sink, where Kinetic takes 2,030 ms with 72.

Even at 2 sweeps the pyramid is over 40 times Box3D's time at equal error, so the sweeps alone do not close it. Double precision is worth about twice, as the row says.
An AVX2 build of Kinetic gave the same bits and no gain, so wider registers are not the answer as the code stands.

## What each does not model

| Engine | Numbers | What it leaves out that Kinetic has |
|---|---|---|
| Box3D | single | A face's friction is in one piece; joints are springs; no engines, networks, soil, damage |
| Jolt | single | As above, and few rounds for joints: long linkages fly apart. Gyroscopic torque is off as it comes, and stays off here |
| Rapier | single | As Box3D's faces; contacts and joints are springs |
| MuJoCo | double | Its friction creeps by design: contacts are soft so that they can be run backwards. Reads best on machines with few contacts |
| Chrono | double | Little missing: it has vehicles, soil and granular modules of its own, none of them used here. Its contact solver needs far more rounds than it comes with |

Only bodies, contacts and joints were compared. None of the five has Kinetic's networks, engines, digging or wear in the parts that were run.
Kinetic keeps one more promise that costs it time: the same bits on every machine and at any number of threads. Box3D promises
that too, so it is no excuse either.

## Fair means

- **Same everything:** one scene file is read by all six. Friction is the same on every body, so how an engine mixes two does not matter.
- **One machine:** a cloud machine with 4 threads of an Intel Xeon at 2.3 GHz (it has AVX2, and Box3D, Jolt and Rapier use it), nothing else
  running. A Mac's processor has other wide instructions, so the ratios there will differ, though not by a factor of ten.
- **The proviso of F4 is met:** Box3D's scenes in this harness against Box3D's own benchmark program: pyramid +11 %, grid of joints −12 %, pile of
  hulls −12 % (4 threads), inside the 25 % the row asks.
- **Cubes for hulls.** F4 names Box3D's pile of 5,120 mixed hulls. Kinetic has no body of any corners, so its place is taken by 5,120
  cubes in the same funnel of heaps. That Kinetic cannot run the scene as written is itself a gap.
- **Stiffness.** Kinetic, Box3D and Rapier each come with contacts of 30 Hz, so all three were also given stiffer ones. Without that
  Box3D's pyramid sinks 0.7 m at any step, and this report would have wrongly said that it cannot match Kinetic.
- **Kinetic as its scenes set it:** contacts found once a frame in the two heaps and at every step on the pyramid, the machine solver on in the two jointed ones. Without that solver
  a grid of only 30 × 30 takes 6 to 10 s a frame.
- **Not run:** ngspice, SciPy and the Modelica library, which the step also names. Row R4's comparison tool covers the network cases with their published answers.

## What should follow

1. **Loose bodies:** a pass for bodies in no machine that does what the fast ones do, few sweeps and more substeps with contacts found once a frame,
   judged on these three scenes. It is the only way in sight to F4.
2. **The card tower:** build it as a Λ in `tests/exact.rs` and find why it falls. *Done (§1580): it stands, and is to be run here again.*
3. **The arch:** Box3D's stands at 0.11 at the same step and stiffness; Kinetic's does not.
4. **A free body of any corners** in Kinetic, if the row is to be run as written.

## To run it again

[`tools/beside/README.md`](../../tools/beside/README.md) has the commands: `build.sh`, then `cases.py`, `speed.py` and `tables.py`.
Versions are in `versions.txt`. Kinetic here is main at 39b22d2.
