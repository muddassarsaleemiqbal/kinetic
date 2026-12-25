"""The report's tables from `results/cases.json` and `results/speed.json`, as Markdown."""

import json
from pathlib import Path

NAMES = {"kinetic": "**Kinetic**", "box3d": "Box3D", "jolt": "Jolt", "rapier": "Rapier", "mujoco": "MuJoCo",
         "chrono": "Chrono"}
HERE = Path(__file__).parent / "results"


def table(head, rows):
    print("| " + " | ".join(head) + " |\n|" + "---|" * len(head))
    for r in rows:
        print("| " + " | ".join(str(x) for x in r) + " |")
    print()


def size(x, unit="m"):
    """A length a reader can take in."""
    if x is None:
        return "—"
    if unit == "rad":
        return "came apart" if x > 1 else f"{x:.1g} rad"
    for scale, name in ((1, "m"), (1e3, "mm"), (1e6, "µm")):
        if abs(x) * scale >= 1:
            return f"{x * scale:.3g} {name}"
    return "0" if x == 0 else "under 1 µm"


def figure(x, digits=3):
    """A number to so many digits, never as a power of ten."""
    return f"{float(f'{x:.{digits}g}'):,g}" if x < 1e6 else f"{x:.0f}"


def part(x):
    return f"{100 * x:+.2g} %" if abs(x) >= 1e-4 else f"{1e6 * x:+.2g} ppm" if abs(x) >= 1e-9 else "0"


def cases():
    got = {(c["case"], c["engine"], c["kind"]): c["got"] for c in json.loads((HERE / "cases.json").read_text())}
    kinds = {"comes": "As it comes", "careful": "With finer steps", "stiff": "With stiffer contacts and finer steps"}
    for kind, title in kinds.items():
        print(f"### {title}\n")
        rows = []
        for e, name in NAMES.items():
            if ("arch", e, kind) not in got:
                continue

            def of(case):
                return got.get((case, e, kind), {})
            s, b, p, a, w, f = (of(c) for c in ("slope", "ball", "plate", "arch", "pendulum", "four-bars"))
            plates = [f"{part(v['went'] / v['exact'] - 1)}, {part(v['turned'] / v['exact turn'] - 1)}"
                      for v in p.values()]
            stand = [("falls" if (d := of(c).get("moved")) is None or d > fell else size(d)) for c, fell in
                     (("cards", 0.05), ("cards ten times the size", 0.5), ("ten to one", 0.05))]
            rows.append([name, size(s["0.1 below"]["slid"]), part(s["0.1 above"]["slid"] / s["0.1 above"]["exact"] - 1),
                         part(b["speed"] / b["exact"] - 1), *plates, *stand, a.get("thinnest that stands") or "none",
                         part(w["error"]) if "error" in w else "—", size(f.get("cranks apart, rad"), "rad"),
                         part(f["energy drift"]) if (f.get("energy drift") or 9) < 9 else "flies apart"])
        table(["Engine", "Creeps below the angle", "Slides above it", "Ball's rolling speed", "Plate 1: way, turn",
               "Plate 2: way, turn", "Card tower", "Ten times larger", "10 kg on 1 kg", "Thinnest arch (0.1075)",
               "Pendulum's period", "Four-bars apart", "Their energy"], rows)


def speed():
    runs = json.loads((HERE / "speed.json").read_text())
    for name in dict.fromkeys(r["scene"] for r in runs):
        ours = next(r["got"] for r in runs if r["scene"] == name and r["engine"] == "kinetic")
        unit = "rad" if "four-bars" in name else "m"
        rows = []
        for r in runs:
            g = r["got"]
            if r["scene"] != name or r["kind"] == "tried" or "ms a frame" not in g:
                continue
            ratio = ours["ms a frame"] / g["ms a frame"]
            rows.append([NAMES[r["engine"]], "as it comes" if r["kind"] == "comes" else f"equal error: {r['settings']}",
                         figure(g["ms a frame"]), figure(g["worst"]) if g["worst"] else "—",
                         size(g.get("error"), unit) if "error" in g else f"cut at {g['frames']} frames",
                         "1" if r["engine"] == "kinetic" else figure(ratio, 2)])
        print(f"### {name}\n")
        table(["Engine", "Set", "ms a frame", "Worst", "Error", "Times faster than Kinetic"], rows)


if __name__ == "__main__":
    if (HERE / "cases.json").exists():
        cases()
    if (HERE / "speed.json").exists():
        speed()
