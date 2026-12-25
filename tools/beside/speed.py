"""Gate row F4: every engine on the same large scenes, one machine, the same threads. `python3 speed.py [scene] [engine]
> results/speed.json`. Each engine as it comes, then the first of its more careful settings whose error is no larger than
Kinetic's. Nothing else may run on the machine."""

import json
import sys

import numpy as np

import scenes
from engines import CAREFUL, COMES, ENGINES, box3d_hull, run, words

THREADS = 4
CAP = 90  # Seconds of stepping after which a run is cut and only its time a frame is read.


def moved(scene, frames):
    """How far things that ought to stand still went, m."""
    d = np.linalg.norm(frames[-1, :, :3] - frames[0, :, :3], axis=1)
    return {"error": float(np.nan_to_num(d, nan=1e9).max()), "mean": float(d.mean())}


def apart(scene, frames):
    """How far the cranks of the four-bars are from parallel, rad."""
    n = (scene.bodies - 2) // 2
    cranks = [1] + [2 * k for k in range(1, n + 1)]
    lean = np.unwrap(2 * np.arctan2(frames[:, cranks, 5], frames[:, cranks, 6]), axis=0)
    return {"error": float(np.nan_to_num(np.abs(lean - lean[:, :1]), nan=1e9).max())}


def turn_matrix(q):
    x, y, z, w = q.T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
                     np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
                     np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], -2)


def overlap(scene, frames):
    """How deep equal cubes stand in one another and in the floor, m, by the separating axes of each near pair
    (Gottschalk, Lin and Manocha, SIGGRAPH 1996), the same sum for every engine."""
    half = float(scene.lines[4].split()[-1])
    at, r = frames[-1, 1:, :3], turn_matrix(frames[-1, 1:, 3:7])
    deep = [np.maximum(0, -(at[:, 1] - half * np.abs(r[:, 1, :]).sum(1)))]
    reach = 2 * half * np.sqrt(3)
    order = np.argsort(at[:, 0])
    xs = at[order, 0]
    for start in range(0, len(order), 256):
        i = order[start:start + 256]
        lo, hi = np.searchsorted(xs, xs[start] - reach), np.searchsorted(xs, xs[min(start + 255, len(xs) - 1)] + reach)
        j = order[lo:hi]
        gap = at[j][None] - at[i][:, None]
        a, b = np.nonzero((np.linalg.norm(gap, axis=2) < reach) & (i[:, None] < j[None]))
        if not len(a):
            continue
        ra, rb, d = r[i[a]], r[j[b]], gap[a, b]
        axes = [ra[:, :, k] for k in range(3)] + [rb[:, :, k] for k in range(3)]
        axes += [np.cross(ra[:, :, k], rb[:, :, m]) for k in range(3) for m in range(3)]
        least = np.full(len(a), 1e9)
        for n in axes:
            size = np.linalg.norm(n, axis=1)
            u = n / np.maximum(size, 1e-9)[:, None]
            reach_a = half * np.abs(np.einsum("pik,pi->pk", ra, u)).sum(1)
            reach_b = half * np.abs(np.einsum("pik,pi->pk", rb, u)).sum(1)
            into = reach_a + reach_b - np.abs((d * u).sum(1))
            least = np.where(size > 1e-4, np.minimum(least, into), least)
        deep.append(np.maximum(0, least))
    deep = np.concatenate(deep)
    touching = deep[deep > 1e-6]
    return {"error": float(np.sqrt((touching**2).mean())) if len(touching) else 0.0, "deepest": float(deep.max()),
            "speed left": float(np.linalg.norm(frames[-1, 1:, 7:10], axis=1).mean())}


SCENES = {
    # name: the scene, its measure, what else each engine is told for it.
    "pyramid": (lambda: scenes.pyramid(frames=120), moved, {"box3d": {"sleep": 0}, "jolt": {"sleep": 0},
                                                            "rapier": {"sleep": 0}}),
    "grid of joints": (lambda: scenes.grid(), moved, {"kinetic": {"machine": 1}, "box3d": {"sleep": 0},
                                                      "jolt": {"sleep": 0}, "rapier": {"sleep": 0}}),
    "200 four-bars": (lambda: scenes.four_bars(200, 5), apart, {"kinetic": {"machine": 1}}),
    "5,120 tumbling cubes": (lambda: scenes.tumble(), overlap, {"kinetic": {"detect": 4}}),
    "Kinetic's pile": (lambda: scenes.pile(), overlap, {"kinetic": {"detect": 4}}),
}


def measure(name, engine, options, threads=THREADS, runs=1, cap=CAP):
    make, error, more = SCENES[name]
    scene, times, got = make(), [], None
    for _ in range(runs):
        frames, ms, whole, said = run(engine, scene, {**options, **more.get(engine, {})}, threads, cap)
        if frames is None:
            return {"said": said}
        ms = np.array(ms)
        times.append(ms)
        if whole and got is None:
            got = error(scene, frames)
    # The first frame builds what the others keep, so it is told apart, as Box3D's own benchmark has it.
    each = [float(ms[1:].mean()) if len(ms) > 1 else float(ms[0]) for ms in times]
    best = times[int(np.argsort(each)[len(each) // 2])]
    return {"ms a frame": float(np.median(each)), "runs": each, "first": float(best[0]),
            "worst": float(best[1:].max()) if len(best) > 1 else None, "frames": len(best), **(got or {}), "said": said}


def main():
    names = [a for a in sys.argv[1:] if a in SCENES] or list(SCENES)
    engines = [a for a in sys.argv[1:] if a in ENGINES] or ENGINES
    out = []

    def note(name, engine, kind, options, got, threads=THREADS):
        out.append({"scene": name, "engine": engine, "kind": kind, "threads": threads, "settings": words(options),
                    "got": got})
        print(name, "|", engine, kind, words(options), "|", threads, "|", json.dumps(got), file=sys.stderr, flush=True)

    for name in names:
        ours = None
        for engine in engines:
            long = 900 if engine == "kinetic" else CAP
            got = measure(name, engine, COMES[engine], runs=3 if engine in ("box3d", "jolt", "rapier") else 1, cap=long)
            note(name, engine, "comes", COMES[engine], got)
            if engine == "kinetic":
                ours = got.get("error")
        if ours is None:
            continue
        # The other two are looked through only where a run of theirs takes seconds and not hours.
        quick = ("box3d", "jolt", "rapier") + (("mujoco", "chrono") if name == "200 four-bars" else ())
        for engine in [e for e in engines if e in quick]:
            tried = []
            for options in CAREFUL[engine]:
                got = measure(name, engine, options)
                note(name, engine, "tried", options, got)
                if got.get("error", 1e9) <= ours:
                    tried.append((got["ms a frame"], options))
            if tried:
                options = min(tried, key=lambda t: t[0])[1]
                note(name, engine, "equal", options, measure(name, engine, options, runs=3))
    json.dump(out, sys.stdout, indent=1)


if __name__ == "__main__":
    main()
