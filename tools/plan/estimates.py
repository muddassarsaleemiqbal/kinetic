#!/usr/bin/env python3
"""Lists every number in the engine's source that calls itself an estimate, with what it is (the gate's row R9).

  python3 tools/plan/estimates.py            writes docs/research/estimates.md
  python3 tools/plan/estimates.py --check    says whether the list is what the source holds
  python3 tools/plan/estimates.py --json     prints the constants alone, for moving each and running its crate's tests

A constant is an estimate where its own doc comment, or a comment on its line, says so: `(estimate)`, `an estimate`, `estimated`.
Labs, stress scenes and tests are left out: theirs are choices of a scene, not of the engine.
"""
import collections, json, pathlib, re, sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
OUT = ROOT / "docs/research/estimates.md"
MOVED = ROOT / "docs/research/estimates-moved.json"
WORD = re.compile(r"\bestimate[sd]?\b", re.I)
CONST = re.compile(r"\s*(?:pub(?:\([a-z ]+\))? )?(?:const|static) (\w+): (.+)")


def files():
    for path in sorted(ROOT.glob("crates/*/src/**/*.rs")):
        name = path.relative_to(ROOT).as_posix()
        if not re.search(r"/tests?(/|\.rs)|_tests?\.rs|crates/kn-(lab|stress|guard)", name):
            yield name, path.read_text().split("\n")


def said(lines):
    """A comment's words as one line."""
    text = " ".join(re.sub(r"^\s*//[/!]?\s?", "", line).strip() for line in lines)
    return re.sub(r"\s+", " ", text).strip()


def sentence(text):
    """The sentences that say it is an estimate, after the first, which says what the thing is."""
    parts = re.split(r"(?<=[.:;]) (?=[A-Z0-9`*])", text)
    keep = [parts[0]] + [p for p in parts[1:] if WORD.search(p)]
    return " ".join(keep)


def constants():
    found, lines_used = [], set()
    for name, lines in files():
        for i, line in enumerate(lines):
            m = CONST.match(line)
            if not m or m[1] == "fn":
                continue
            j = i
            while j > 0 and re.match(r"\s*(///|#\[)", lines[j - 1]):
                j -= 1
            e = i
            while e < len(lines) - 1 and not re.search(r";\s*(//.*)?$", lines[e]):
                e += 1
            doc = said([l for l in lines[j:i] if l.strip().startswith("///")])
            inside = said([re.sub(r"^.*?//", "//", l) for l in lines[i : e + 1] if "//" in l])
            if not WORD.search(doc + " " + inside):
                continue
            value = " ".join(re.sub(r"\s*//.*$", "", l).strip() for l in lines[i : e + 1])
            value = re.sub(r"^.*?= ?", "", value).rstrip("; ")
            words = sentence(doc) if WORD.search(doc) or not inside else (sentence(doc) + " " + inside).strip()
            found.append({"crate": name.split("/")[1], "file": name, "line": i + 1, "name": m[1], "value": value, "what": words})
            lines_used.update((name, k) for k in range(j, e + 1))
    return found, lines_used


def elsewhere(used):
    """The estimates that stand in functions, structures and a file's own words."""
    out = []
    for name, lines in files():
        i = 0
        while i < len(lines):
            if not re.match(r"\s*//", lines[i]) or (name, i) in used:
                if WORD.search(lines[i].split("//", 1)[1]) if "//" in lines[i] and (name, i) not in used else False:
                    out.append({"crate": name.split("/")[1], "file": name, "line": i + 1, "what": said(["//" + lines[i].split("//", 1)[1]])})
                i += 1
                continue
            j = i
            while j < len(lines) and re.match(r"\s*//", lines[j]) and (name, j) not in used:
                j += 1
            text = said(lines[i:j])
            for s in re.split(r"(?<=[.;]) (?=[A-Z0-9`*])", text):
                if WORD.search(s):
                    out.append({"crate": name.split("/")[1], "file": name, "line": i + 1, "what": s})
            i = max(j, i + 1)
    return out


def cell(text, most=420):
    text = text.replace("|", "\\|")
    return text if len(text) <= most else text[: most - 1].rsplit(" ", 1)[0] + " …"


def hangs(hit):
    """What `estimates-moved.json` holds of a constant, in words: the tests of its crate that fail with it moved."""
    if hit is None:
        return "not moved yet"
    if isinstance(hit, str):
        return hit
    parts = [f"{word}: {', '.join(f'`{t}`' for t in tests[:4])}{f' and {len(tests) - 4} more' if len(tests) > 4 else ''}" for word, tests in hit if tests]
    return "; ".join(parts) or "none"


def page():
    own, used = constants()
    rest = elsewhere(used)
    moved = json.loads(MOVED.read_text()) if MOVED.exists() else {}
    crates = collections.defaultdict(lambda: ([], []))
    for r in own:
        crates[r["crate"]][0].append(r)
    for r in rest:
        crates[r["crate"]][1].append(r)
    out = [HEAD.format(own=len(own), rest=len(rest), crates=len(crates))]
    hinge = collections.defaultdict(list)
    for r in own:
        hit = moved.get(f"{r['file']}:{r['name']}")
        for test in sorted({t for _, tests in hit for t in tests}) if isinstance(hit, list) else []:
            hinge[(r["crate"], test)].append(r["name"])
    still = sum(isinstance(moved.get(f"{r['file']}:{r['name']}"), list) for r in own)
    out.append(HINGE.format(still=still, tests=len(hinge)))
    out += [f"| {crate} | `{test}` | {', '.join(f'`{n}`' for n in names)} |" for (crate, test), names in sorted(hinge.items())]
    for crate in sorted(crates):
        named, other = crates[crate]
        out.append(f"\n## {crate}\n")
        if named:
            out.append("| Number | Value | What it is | Tests that fail with a quarter more of it, or a fifth less |\n|---|---|---|---|")
            for r in named:
                file = r["file"].split("/src/")[1]
                hit = moved.get(f"{r['file']}:{r['name']}")
                out.append(f"| `{r['name']}`, `{file}` | `{cell(r['value'], 90)}` | {cell(r['what'])} | {hangs(hit)} |")
        for r in other:
            file = r["file"].split("/src/")[1]
            out.append(f"\n- `{file}`: {cell(r['what'])}" if r is other[0] else f"- `{file}`: {cell(r['what'])}")
    return "\n".join(out) + "\n"


HEAD = """# Every estimate in the engine

Written by `tools/plan/estimates.py` from the source's own words, not by hand: a constant is here because its doc comment calls it
an estimate, and leaves this list when it gets a source. For the quality gate's row R9 (`docs/roadmap/phase-1-gate.md`; decision §1449).

{own} constants and {rest} more numbers inside functions and structures, in {crates} crates. An estimate is a number no source we could read gives for the
thing itself: a typical value from experience of like parts, or one fitted to how a thing is known to behave. Labs and stress scenes are left out,
since their numbers are choices of a scene.
"""

HINGE = """
## The tests that hinge on an estimate

{still} of the constants were each made a quarter more, then a fifth less, and their crate's tests run (`docs/research/estimates-moved.json`). These {tests} tests failed
with one of them moved: what they show is as good as the estimate, and no better. Every other test of those crates stands whichever way one is moved.

| Crate | Test | Estimates it hinges on |
|---|---|---|"""

if __name__ == "__main__":
    if "--json" in sys.argv:
        print(json.dumps(constants()[0], indent=0))
    elif "--check" in sys.argv:
        same = OUT.exists() and OUT.read_text() == page()
        print("the list is what the source holds" if same else "run tools/plan/estimates.py: the list is behind the source")
        sys.exit(not same)
    else:
        OUT.write_text(page())
        print(f"wrote {OUT.relative_to(ROOT)}")
