"""Moves every estimate of the crates the validation cases use, and runs the cases with it moved.

Gate row R9 asks that no constant without a source can move a case of row R1 out of its tolerance
unseen. `estimates.py` moves each estimate and runs its own crate's tests; the cases live in
another crate, so they were never run. This moves a whole crate's estimates at once, which is the
hard way round: if every case still reads its value with all of them a quarter more, no single one
of them can move a case at all. A crate whose cases do move is then taken one constant at a time.

    python3 tools/plan/estimates_cases.py            # every crate, up and down
    python3 tools/plan/estimates_cases.py kn-net-dc  # one crate

It restores every file it touched, including after a failure, and writes nothing to the tree.
"""

import json
import re
import pathlib
import subprocess
import sys

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.path.insert(0, str(HERE))
import estimates  # noqa: E402

# The crates `tools/validate/Cargo.toml` names, which are the only ones a case can be reading.
USED = (
    "kn-math",
    "kn-net-ac",
    "kn-net-core",
    "kn-net-dc",
    "kn-net-fluid",
    "kn-net-heat",
    "kn-net-protection",
    "kn-physics",
    "kn-units",
    "kn-wear",
)
WAYS = (("a quarter more", 1.25), ("a fifth less", 0.8))


def mine():
    """Every estimate in the crates the cases use, by crate."""
    named, _ = estimates.constants()
    out = {}
    for c in named:
        if c["crate"] in USED:
            out.setdefault(c["crate"], []).append(c)
    return out


NUMBER = re.compile(r"(?<![\w.])(\d+\.\d*(?:[eE][-+]?\d+)?|\d+[eE][-+]?\d+|\d+)(?![\w.])")


def span(lines, first):
    """The lines a constant's value covers: its own, and on to the line that closes its braces."""
    depth, last = 0, first
    for n in range(first, len(lines)):
        depth += lines[n].count("{") - lines[n].count("}")
        last = n
        if depth <= 0 and ";" in lines[n]:
            break
    return last


def moved(text, factor, whole):
    """`text` with every number in it multiplied by `factor`, integers staying integers."""

    def one(m):
        was = float(m.group(1))
        now = was * factor
        if whole and "." not in m.group(1) and "e" not in m.group(1).lower():
            return str(max(1, round(now)))
        return repr(now)

    return NUMBER.sub(one, text)


def move(group, factor):
    """Moves a crate's estimates by `factor`. Returns the files it touched and how many it moved."""
    touched, count = set(), 0
    for c in group:
        path = ROOT / c["file"]
        lines = path.read_text().splitlines(keepends=True)
        first = c["line"] - 1
        last = span(lines, first)
        head, _, tail = lines[first].partition("=")
        if not tail:
            continue
        lines[first] = head + "=" + moved(tail, factor, True)
        for n in range(first + 1, last + 1):
            lines[n] = moved(lines[n], factor, True)
        path.write_text("".join(lines))
        touched.add(c["file"])
        count += 1
    return touched, count


def restore(touched):
    """Puts every touched file back as the repository has it."""
    if touched:
        subprocess.run(["git", "checkout", "--", *sorted(touched)], cwd=ROOT, check=False)


def cases():
    """Runs every case's engine side. Returns (ok, the tool's last line)."""
    build = subprocess.run(
        ["cargo", "build", "--release", "-q", "-p", "kn-validate"],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )
    if build.returncode != 0:
        return False, "did not build: " + build.stderr.strip().splitlines()[-1][:120]
    run = subprocess.run(
        [str(ROOT / "target/release/kn-validate"), "--engine-only"],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )
    tail = [x for x in run.stdout.strip().splitlines() if x.strip()]
    return run.returncode == 0, tail[-1][:160] if tail else "said nothing"


def main():
    groups = mine()
    which = sys.argv[1:] or sorted(groups)
    report = {}
    for crate in which:
        group = groups.get(crate, [])
        if not group:
            print(f"{crate}: no estimate of its own")
            continue
        for word, factor in WAYS:
            touched, count = move(group, factor)
            try:
                ok, line = cases()
            finally:
                restore(touched)
            print(f"{crate}, {count} estimates {word}: {'all read' if ok else 'A CASE MOVED'} | {line}")
            report[f"{crate} {word}"] = {"moved": count, "ok": ok, "said": line}
    (ROOT / "docs/research/estimates-cases.json").write_text(json.dumps(report, indent=1) + "\n")


if __name__ == "__main__":
    main()
