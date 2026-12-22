"""Solves a flat Modelica model with SciPy: the outside check of a validation case with no Modelica compiler to hand.

    python3 flat.py Model.mo

It reads the subset of Modelica that `kn-validate`'s models are written in, and nothing more: one model of `parameter
Real` and `Real` declarations with values or `start`s, then equations that are each `der(x) = ...` or `y = ...` in the
order they are worked, `if ... then ... else ...` among them, and an `experiment` annotation with a `StopTime`. The
differential equations go to `solve_ivp`'s Radau method (an implicit Runge-Kutta method of order 5) at a relative
tolerance of 1e-9, and every `Real`'s value at the stop time is printed as `kn name value`.

It leaves with 3 if SciPy is not installed and 1 on a model it cannot read. Built-in functions only; the models come
from this repository, and nothing else should be given to it.
"""

import math
import re
import sys

try:
    from scipy.integrate import solve_ivp
except ImportError:
    print("SciPy is not installed", file=sys.stderr)
    sys.exit(3)

NAMES = {f: getattr(math, f) for f in ("exp", "log", "log10", "sqrt", "sin", "cos", "tan", "atan2", "tanh")}
NAMES |= {"max": max, "min": min, "abs": abs, "__builtins__": {}}


def python(expression):
    """A Modelica expression as Python."""
    e = " ".join(expression.split()).replace("^", "**").replace("<>", "!=")
    while (at := re.search(r"\bif\b((?:(?!\bif\b).)*?)\bthen\b((?:(?!\bif\b).)*?)\belse\b((?:(?!\bif\b).)*)$", e)):
        when, then, other = (part.strip() for part in at.groups())
        # Marked until all are done, so an outer `if` is not taken for having a worked inner one in it.
        e = f"{e[: at.start()]}(({then}) @when ({when}) @other ({other}))"
    return compile(e.replace("@when", "if").replace("@other", "else"), expression, "eval")


def read(text):
    """The model's parameters, states, equations and stop time."""
    text = re.sub(r'"[^"]*"', "", re.sub(r"//[^\n]*", "", text))
    stop = float(re.search(r"StopTime\s*=\s*([\d.eE+-]+)", text).group(1))
    declared, equations = re.sub(r"annotation\(.*?\)\s*\)?\s*;", "", text).split("equation", 1)
    values, starts = dict(NAMES), {}
    for statement in declared.split(";"):
        s = re.sub(r"^\s*model\s+\w+", "", statement).strip()
        if m := re.match(r"parameter\s+Real\s+(\w+)\s*=\s*(.+)$", s, re.S):
            values[m[1]] = eval(python(m[2]), values)
        elif m := re.match(r"Real\s+(\w+)\s*(?:\((.*)\))?$", s, re.S):
            if m[2] and (start := re.search(r"start\s*=\s*([^,]+)", m[2])):
                starts[m[1]] = eval(python(start[1]), values)
        elif s:
            raise ValueError(f"cannot read the declaration: {s}")
    rates, algebra = {}, []
    for statement in equations.split(";"):
        s = statement.strip()
        if m := re.match(r"der\((\w+)\)\s*=\s*(.+)$", s, re.S):
            rates[m[1]] = python(m[2])
        elif m := re.match(r"(\w+)\s*=\s*(.+)$", s, re.S):
            algebra.append((m[1], python(m[2])))
        elif s and not s.startswith("end"):
            raise ValueError(f"cannot read the equation: {s}")
    if set(rates) != set(starts):
        raise ValueError(f"states without both a start and a rate: {set(rates) ^ set(starts)}")
    return values, starts, rates, algebra, stop


def main(path):
    with open(path, encoding="utf-8") as f:
        values, starts, rates, algebra, stop = read(f.read())
    states = list(starts)

    def at(t, y):
        now = values | dict(zip(states, y)) | {"time": t}
        for name, e in algebra:
            now[name] = eval(e, now)
        return now

    def rate(t, y):
        now = at(t, y)
        return [eval(rates[s], now) for s in states]

    y = [starts[s] for s in states]
    if states:
        # A model's switches (an `if` on a state) are met by a step that cannot pass over them.
        done = solve_ivp(rate, (0.0, stop), y, method="Radau", rtol=1e-9, atol=1e-11, max_step=stop / 500)
        if not done.success:
            raise ValueError(done.message)
        y = done.y[:, -1]
    last = at(stop, y)
    for name in states + [name for name, _ in algebra]:
        print("kn", name, repr(float(last[name])))


if __name__ == "__main__":
    try:
        main(sys.argv[1])
    except (ValueError, OSError, AttributeError, NameError, SyntaxError) as why:
        print(why, file=sys.stderr)
        sys.exit(1)
