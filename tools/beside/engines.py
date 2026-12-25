"""How each engine is started: as it comes, and more carefully in steps that each cost about twice the last."""

import json
import os
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

HOME = Path(os.environ.get("BESIDE", Path.home() / "beside"))
ENGINES = ["kinetic", "box3d", "jolt", "rapier", "mujoco", "chrono"]
PROGRAM = {
    "kinetic": HOME / "target-kinetic/release/beside-kinetic",
    "rapier": HOME / "target-rapier/release/beside-rapier",
    **{e: HOME / f"run-{e}" for e in ("box3d", "jolt", "mujoco", "chrono")},
}

# As each engine comes. Kinetic's piles find their contacts once a frame, as its own scenes of piles do.
COMES = {
    "kinetic": {"hz": 240},
    "box3d": {"hz": 60, "substeps": 4},
    "jolt": {"hz": 60},
    "rapier": {"hz": 60},
    "mujoco": {"hz": 480},
    "chrono": {"hz": 240},
}

# Stiffer contacts, for the two whose contacts are springs of a stiffness of one's choosing as Kinetic's are (30 Hz as
# all three come), in steps fine enough for them. Box3D's joints are springs too and are stiffened with them.
STIFF = [{"hz": h, "substeps": k, "stiff": f}
         for h, k, f in ((60, 16, 120), (240, 4, 120), (240, 8, 240), (480, 8, 480), (960, 8, 960))]

# Settings to look through for one whose error is no larger than Kinetic's: more substeps or steps, then more rounds.
CAREFUL = {
    "kinetic": [{"hz": 480}, {"hz": 960}, {"hz": 1920}],
    "box3d": [{"hz": 60, "substeps": k} for k in (8, 16, 32, 64)]
    + [{"hz": h, "substeps": k} for h, k in ((120, 4), (240, 4), (240, 8), (480, 8), (960, 8))] + STIFF,
    "jolt": [{"hz": 60, "iters": k, "position": p} for k, p in ((20, 4), (40, 8), (80, 16))]
    + [{"hz": h, "iters": k, "position": p}
       for h, k, p in ((120, 10, 2), (240, 10, 2), (240, 20, 4), (480, 20, 4), (960, 20, 4))],
    "rapier": [{"hz": 60, "substeps": k} for k in (8, 16, 32, 64)]
    + [{"hz": h, "substeps": k} for h, k in ((120, 4), (240, 4), (240, 8), (480, 8), (960, 8))] + STIFF,
    "mujoco": [{"hz": 480, "cone": 1, "impratio": 10}, {"hz": 960, "cone": 1, "impratio": 10},
               {"hz": 1920, "cone": 1, "impratio": 100}, {"hz": 480, "integrator": 1}, {"hz": 960, "integrator": 1}],
    "chrono": [{"hz": 240, "iters": 200, "warm": 1}, {"hz": 480, "iters": 100, "warm": 1},
               {"hz": 960, "iters": 200, "warm": 1}, {"hz": 480, "solver": 1, "iters": 200},
               {"hz": 480, "solver": 3}, {"hz": 960, "solver": 3}],
}


def words(options):
    return " ".join(f"{k}={v}" for k, v in options.items())


def run(engine, scene, options, threads=1, cap=0, wait=3600):
    """Runs `scene` and gives the kept frames, as [frame][body][place 3, turn 4, velocity 3, spin 3], the milliseconds
    of each frame, whether it got to the end, and what it complained of."""
    import numpy

    with tempfile.TemporaryDirectory() as folder:
        file, out = Path(folder) / "scene", Path(folder) / "out"
        file.write_text(scene.text())
        command = [str(PROGRAM[engine]), f"scene={file}", f"out={out}", f"threads={threads}", f"cap={cap}"]
        command += [f"{k}={v}" for k, v in options.items()]
        env = {**os.environ, "RAYON_NUM_THREADS": str(threads), "OMP_NUM_THREADS": str(threads)}
        try:
            done = subprocess.run(command, capture_output=True, text=True, env=env, timeout=wait, check=False)
        except subprocess.TimeoutExpired:
            return None, [], False, "ran out of time"
        said = done.stderr.strip().splitlines()[-1:] or [""]
        if done.returncode:
            return None, [], False, f"stopped with {done.returncode}: {said[0]}"
        got = json.loads(done.stdout.strip().splitlines()[-1])
        frames = numpy.fromfile(out).reshape(-1, scene.bodies, 13)
        return frames, got["ms"], got["whole"], said[0]


def box3d_hull():
    """The 32 corners of Box3D's own `b3CreateComplexHull(2)`, by its own small generator (see its `src/hull.c`)."""
    points = json.loads((Path(__file__).parent / "hull.json").read_text())
    return points
