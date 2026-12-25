"""One run of a loose scene by one program with its settings and Kinetic's measuring knobs (`knobs.patch`)."""

import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1]))
import numpy as np  # noqa: E402

import scenes  # noqa: E402
import speed  # noqa: E402
from engines import HOME  # noqa: E402

KNOBS = HOME / "target-knob/release/beside-kinetic"
SCENES = {"pyramid": lambda n: scenes.pyramid(frames=n), "cubes": lambda n: scenes.tumble(frames=n),
          "pile": lambda n: scenes.pile(frames=n)}


def go(scene, frames, threads, program, options, knobs=None):
    """The mean milliseconds of a frame after the first, and the scene's error, m."""
    s = SCENES[scene](frames)
    with tempfile.TemporaryDirectory() as folder:
        file, out = Path(folder) / "scene", Path(folder) / "out"
        file.write_text(s.text())
        command = [str(program), f"scene={file}", f"out={out}", f"threads={threads}"]
        command += [f"{k}={v}" for k, v in options.items()]
        env = {**os.environ, "RAYON_NUM_THREADS": str(threads), **(knobs or {})}
        done = subprocess.run(command, capture_output=True, text=True, env=env, check=True)
        ms = np.array(json.loads(done.stdout.splitlines()[-1])["ms"])
        f = np.fromfile(out).reshape(-1, s.bodies, 13)
    return float(ms[1:].mean()), (speed.moved if scene == "pyramid" else speed.overlap)(s, f)["error"]
