"""Gate rows R2 and R3: every engine on cases whose answers are known. `python3 cases.py > results/cases.json`."""

import json
import math
import sys

import numpy as np

import scenes
from engines import CAREFUL, COMES, ENGINES, run, words

G = scenes.G


def pendulum_period(length, gravity, start):
    """4 K(sin(start / 2)) sqrt(l / g), K by the arithmetic-geometric mean."""
    a, b = 1.0, math.cos(start / 2)
    for _ in range(9):
        a, b = (a + b) / 2, math.sqrt(a * b)
    return 2 * math.pi / a * math.sqrt(length / gravity)


def corners_stop(v0, spin0, mu, a=0.5, h=1e-4):
    """Where a square sliding on its four corners, equally loaded, comes to rest and how far it has turned."""
    k2 = a * a * 4 / 6
    share = mu * G / 4
    corner = np.array([(a, a), (a, -a), (-a, a), (-a, -a)])

    def rates(y):
        _, _, turn, vx, vz, spin = y
        c, s = math.cos(turn), math.sin(turn)
        # World offsets of the corners after a turn about the upright y: x' = c x + s z, z' = -s x + c z.
        rx, rz = c * corner[:, 0] + s * corner[:, 1], -s * corner[:, 0] + c * corner[:, 1]
        ux, uz = vx + spin * rz, vz - spin * rx
        n = np.maximum(np.hypot(ux, uz), 1e-12)
        fx, fz = -share * ux / n, -share * uz / n
        return np.array([vx, vz, spin, fx.sum(), fz.sum(), (rz * fx - rx * fz).sum() / k2])

    y = np.array([0, 0, 0, v0, 0, spin0], float)
    while math.hypot(y[3], y[4]) + abs(y[5]) > 1e-3:
        k1 = rates(y)
        k2_ = rates(y + h / 2 * k1)
        k3 = rates(y + h / 2 * k2_)
        k4 = rates(y + h * k3)
        y = y + h / 6 * (k1 + 2 * k2_ + 2 * k3 + k4)
    return math.hypot(y[0], y[1]), y[2]



def slope(engine, options):
    angle = math.degrees(math.atan(0.6))
    out = {}
    for name, off in (("0.1 below", -0.1), ("0.1 above", 0.1), ("2 above", 2.0)):
        f, *_ = run(engine, scenes.slope(angle + off), options)
        t = math.radians(angle + off)
        d = f[-1, 1, :3] - f[0, 1, :3]
        slid = float(np.linalg.norm(d - np.array([-math.sin(t), math.cos(t), 0]) * (d @ [-math.sin(t), math.cos(t), 0])))
        want = max(0.0, 0.5 * G * math.cos(t) * (math.tan(t) - 0.6) * 25)
        out[name] = {"slid": slid, "exact": want}
    return out


def ball(engine, options):
    f, *_ = run(engine, scenes.ball(), options)
    return {"speed": float(f[-1, 1, 7]), "exact": 4 * 5 / 7, "rim": float(-f[-1, 1, 12] * 0.25)}


def plate(engine, options):
    out = {}
    for v, w in ((2.0, 2.0), (0.5, 6.0)):
        f, *_ = run(engine, scenes.plate(v, w), options)
        d = f[-1, 1, :3]
        want, turn = corners_stop(v, w, 0.5)
        out[f"{v} m/s {w} rad/s"] = {"went": math.hypot(d[0], d[2]), "exact": want,
                                     "turned": 2 * math.atan2(f[-1, 1, 4], f[-1, 1, 6]), "exact turn": turn}
    return out


def stands(engine, options, scene, first=1):
    """How far the worst body went from where it was put, in all, and after its first second, m."""
    f, *_ = run(engine, scene, options)
    if f is None:
        return {"moved": None}
    p = f[:, :, :3]
    return {"moved": float(np.linalg.norm(p[-1] - p[0], axis=1)[first:].max()),
            "after a second": float(np.linalg.norm(p[-1] - p[1], axis=1)[first:].max())}


def arch(engine, options):
    """The thinnest arch that stands ten seconds, each of its stones within a third of its radius of its place, and how
    far they went for each thickness tried."""
    moved = {}
    for thick in (0.100, 0.105, 0.110, 0.115, 0.120, 0.125, 0.13, 0.14, 0.15, 0.17, 0.20, 0.25, 0.30):
        f, *_ = run(engine, scenes.arch(thick), options)
        moved[thick] = float(np.nanmax(np.linalg.norm(f[-1, :, :3] - f[0, :, :3], axis=1)))
    standing = [t for t in moved if all(m < 0.3 for u, m in moved.items() if u >= t)]
    return {"thinnest that stands": min(standing) if standing else None, "exact": 0.1075, "moved": moved}


def pendulum(engine, options):
    f, *_ = run(engine, scenes.pendulum(), options)
    x, v = f[:, 1, 0], f[:, 1, 7]
    h, cross = 1 / 60, []
    for i in np.nonzero((x[:-1] >= 0) & (x[1:] < 0))[0]:
        # The crossing on the cubic through both frames' places and speeds.
        lo, hi = 0.0, 1.0
        for _ in range(50):
            s = (lo + hi) / 2
            y = ((2 * s - 3) * s * s + 1) * x[i] + (((s - 2) * s + 1) * s) * h * v[i] + ((3 - 2 * s) * s * s) * x[i + 1] \
                + ((s - 1) * s * s) * h * v[i + 1]
            lo, hi = (s, hi) if y >= 0 else (lo, s)
        cross.append((i + lo) * h)
    exact = pendulum_period(1 + 0.05**2 / 6, 9.81, math.pi / 2)
    out = {"exact": exact, "swings": len(cross), "width kept": float(np.abs(x[-300:]).max()),
           "gap": float(np.abs(np.linalg.norm(f[:, 1, :3], axis=1) - 1).max())}
    # The first and last three swings apart, so that a swing that shrinks shows in both.
    if len(cross) > 8:
        out["period"] = (cross[-1] - cross[0]) / (len(cross) - 1)
        out["error"] = out["period"] / exact - 1
    return out


def four_bars(engine, options, n=40):
    f, _, whole, said = run(engine, scenes.four_bars(n), options)
    if f is None:
        return {"said": said}
    cranks = [1] + [2 * k for k in range(1, n + 1)]
    lean = np.unwrap(2 * np.arctan2(f[:, cranks, 5], f[:, cranks, 6]), axis=0)
    spread = np.nan_to_num(np.abs(lean - lean[:, :1]).max(axis=1), nan=9.9)
    m, g = 1.0, 9.81
    p, v, w = f[:, 1:, :3], f[:, 1:, 7:10], f[:, 1:, 10:13]
    energy = (0.5 * m * (v**2).sum(2) + 0.5 * (1 / 12) * (w[:, :, 2] ** 2) + m * g * p[:, :, 1]).sum(1)
    swing = m * g * ((n + 1) * 1 + n * 2)  # From upright to hanging.
    return {"cranks apart, rad": float(spread.max()), "energy drift": float(np.abs(energy - energy[0]).max() / swing),
            "farthest, m": float(np.linalg.norm(p[-1], axis=1).max())}


CASES = {
    "slope": slope, "ball": ball, "plate": plate,
    "cards": lambda e, o: stands(e, o, scenes.cards()),
    "cards ten times the size": lambda e, o: stands(e, o, scenes.cards(10.0)),
    "ten to one": lambda e, o: stands(e, o, scenes.heavy_on_light()),
    "arch": arch, "pendulum": pendulum, "four-bars": four_bars,
}
# The three whose contacts are springs of a stiffness of one's choosing, 30 Hz as they come: here 240, in as fine a step.
STIFF_CASES = {"kinetic": {"hz": 1920, "stiff": 240}, "box3d": {"hz": 240, "substeps": 8, "stiff": 240},
               "rapier": {"hz": 240, "substeps": 8, "stiff": 240}}
FINE = {"kinetic": 1, "box3d": 6, "jolt": 5, "rapier": 6, "mujoco": 2, "chrono": 2}


def main():
    names = [a for a in sys.argv[1:] if a in CASES] or list(CASES)
    engines = [a for a in sys.argv[1:] if a in ENGINES] or ENGINES
    out = []
    for case in names:
        for engine in engines:
            kinds = [("comes", COMES[engine]), ("careful", {**CAREFUL[engine][FINE[engine]], "sleep": 0})]
            if engine in STIFF_CASES:
                kinds.append(("stiff", {**STIFF_CASES[engine], "sleep": 0}))
            for kind, options in kinds:
                got = CASES[case](engine, options)
                out.append({"case": case, "engine": engine, "kind": kind, "settings": words(options), "got": got})
                print(case, engine, kind, json.dumps(got), file=sys.stderr, flush=True)
    json.dump(out, sys.stdout, indent=1)


if __name__ == "__main__":
    main()
