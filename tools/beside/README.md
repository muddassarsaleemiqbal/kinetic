# Kinetic beside the open engines

Roadmap step 1.46: the same scenes in Kinetic, Box3D, Jolt, Rapier, MuJoCo and Project Chrono, on one machine. What came
out is in `docs/research/beside-the-open-engines-2026-12.md`; the numbers it was written from are in `results/`.

Nothing here is part of the workspace, of `just ci` or of what is shipped, and none of the five is a dependency of
Kinetic. The owner said yes to installing them, with Eigen and Rapier's own crates, on one cloud machine (2026-12-25).

## How it works

A scene is a text file (`scenes.py` writes them). Each engine has one small program that reads it, steps it sixtieth by
sixtieth, times each and writes down where every body is. So all six are given the same shapes, masses, friction and
places, and what is right or wrong is worked out once, in `cases.py` and `speed.py`, by the same sum for every engine.

```
gravity 0 -9.80665 0
frames 300
every 1                    # keep each frame; 0 keeps the first and the last
body dynamic|fixed GROUP DENSITY FRICTION  X Y Z  QX QY QZ QW  VX VY VZ  WX WY WZ  SHAPE
joint ball|hinge A B  X Y Z  AXIS
```

`SHAPE` is `box HX HY HZ`, `sphere R`, `wedge HX HY HZ TAPER` (as `kn_geom::Shape::Wedge`) or `hull N X Y Z ...`. Bodies
of one group above zero pass through one another. Both materials of a touch have the same friction in every scene, so it
does not matter how an engine mixes two. Kinetic has no hull of any corners, so the scene of hulls is for checking Box3D
against its own benchmark only.

## Running it

Sources go beside one another in `$OSS`, each at the commit in `versions.txt`; `$BESIDE` takes what is built.

```
OSS=~/oss BESIDE=~/beside ./build.sh
BESIDE=~/beside python3 cases.py > results/cases.json     # gate rows R2 and R3, some 30 minutes
BESIDE=~/beside python3 speed.py > results/speed.json     # gate row F4, some 90 minutes, nothing else running
python3 tables.py                                         # the tables of the report
```

`engines.py` says how each engine is set as it comes and which more careful settings are looked through.

`factors/` is the second measurement, why the loose scenes are slower: `knobs.patch` (a private copy's switches, for b65ab46),
`ladder.py` and `drive.py`. Its report is `docs/research/beside-the-open-engines-factors-2026-12.md`. `single.patch` is the same copy with loose contacts solved in 32 bits
(`docs/design/loose-contacts.md`); it lifts the ban on `unsafe` in that copy only.
