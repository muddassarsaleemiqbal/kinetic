"""The ladder of the report: `python3 ladder.py pyramid|cubes|pile [threads]`. Each rung keeps those above it."""

import sys

from drive import KNOBS, go
from engines import HOME

FRAMES = {"pyramid": 60, "cubes": 360, "pile": 300}
PLAIN = {"KN_PLAIN": "1"}  # No coarse step, no coupled step, no Newton.
EVEN = {**PLAIN, "KN_PUSHES": "1", "KN_NOSPLIT": "1"}  # One biased pass, no split for loads.
BOUNDS = {"KN_SWEPT": "1", "KN_CELL": "8"}
QUICK = {**EVEN, **BOUNDS, "KN_QUICK": "2"}  # A pass of its own, each point's friction alone. Fails the slope.
SHORT = {"hz": 60, "substeps": 16, "stiff": 120}

scene, threads = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 4
own = {"hz": 240, **({} if scene == "pyramid" else {"detect": 4})}
awake = {"sleep": 0} if scene == "pyramid" else {}
for name, program, options, knobs in (
    ("as it is", KNOBS, own, {}),
    ("bounds along the motion", KNOBS, own, BOUNDS),
    ("two plain sweeps", KNOBS, {**own, "iters": 2}, {**PLAIN, **BOUNDS}),
    ("16 even substeps", KNOBS, {**SHORT, "iters": 2}, {**EVEN, **BOUNDS}),
    ("one sweep", KNOBS, {**SHORT, "iters": 1}, {**EVEN, **BOUNDS}),
    ("each point's friction alone", KNOBS, {**SHORT, "iters": 1}, QUICK),
    ("rows made once a step", KNOBS, {**SHORT, "iters": 1}, {**QUICK, "KN_ONCE": "1"}),
    ("Box3D", HOME / "run-box3d", {**SHORT, **awake}, {}),
):
    ms, error = min(go(scene, FRAMES[scene], threads, program, options, knobs) for _ in range(2))
    print(f"{scene} {threads} threads | {name:28s} | {ms:9.2f} ms | {1e3 * error:.3f} mm", flush=True)
