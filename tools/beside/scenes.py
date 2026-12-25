"""The scenes that every engine runs, as scene files (`README.md` has the format)."""

import math

G = 9.80665


def turned(axis, angle):
    """The turn by `angle` about a unit `axis`, as x y z w."""
    s = math.sin(angle / 2)
    return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(angle / 2))


class Scene:
    """A scene being written."""

    def __init__(self, frames, every=1, gravity=G):
        self.lines = [f"gravity 0 {-gravity!r} 0", f"frames {frames}", f"every {every}"]
        self.bodies = 0

    def body(self, shape, at, turn=(0, 0, 0, 1), v=(0, 0, 0), w=(0, 0, 0), density=1000.0, mu=0.6, group=0,
             fixed=False):
        """Adds a body and gives its number."""
        numbers = " ".join(repr(float(x)) for x in (density, mu, *at, *turn, *v, *w))
        self.lines.append(f"body {'fixed' if fixed else 'dynamic'} {group} {numbers} {shape}")
        self.bodies += 1
        return self.bodies - 1

    def joint(self, kind, a, b, at, axis=(0, 0, 1)):
        numbers = " ".join(repr(float(x)) for x in (*at, *axis))
        self.lines.append(f"joint {kind} {a} {b} {numbers}")

    def text(self):
        return "\n".join(self.lines) + "\n"


def box(x, y, z):
    """A box by its half sizes."""
    return f"box {x!r} {y!r} {z!r}"


def floor(s, mu=0.6, half=100.0):
    return s.body(box(half, 0.5, half), (0, -0.5, 0), mu=mu, fixed=True)


# --- Cases with exact answers: gate rows R2 and R3. --------------------------------------------------------------


def slope(degrees, mu=0.6):
    """A 1 m cube on a slab tilted `degrees`, 5 s."""
    s = Scene(300)
    t = math.radians(degrees)
    q = turned((0, 0, 1), t)
    s.body(box(20.0, 0.5, 5.0), (0, 0, 0), q, mu=mu, fixed=True)
    s.body(box(0.5, 0.5, 0.5), (-math.sin(t), math.cos(t), 0), q, mu=mu)
    return s


def ball(speed=4.0, r=0.25):
    """A ball thrown along the ground with no spin, 1 s."""
    s = Scene(60)
    floor(s)
    s.body(f"sphere {r!r}", (0, r, 0), v=(speed, 0, 0), density=7850.0)
    return s


def plate(speed, spin, mu=0.5, thick=0.01):
    """A 1 m square plate sliding and turning to rest, 3 s."""
    s = Scene(180)
    floor(s, mu)
    s.body(box(0.5, thick / 2, 0.5), (0, thick / 2, 0), v=(speed, 0, 0), w=(0, spin, 0), mu=mu)
    return s


def cards(size=1.0, lean=15.0, frames=36000):
    """Two storeys, each two cards leaning on one another under a flat one; 88 mm by 63 by 5 at `size` 1. A card's
    inner top edge meets the other's, and it stands on its inner bottom edge."""
    s = Scene(frames, every=60)
    floor(s, half=10.0 * size)
    long, thick, deep = 0.088 * size, 0.005 * size, 0.063 * size
    sin, cos = math.sin(math.radians(lean)), math.cos(math.radians(lean))
    tall = long * cos + thick * sin
    for storey in range(2):
        foot = storey * (tall + thick)
        for side in (-1.0, 1.0):
            at = (side * 0.5 * (long * sin + thick * cos), foot + 0.5 * tall, 0)
            s.body(box(thick / 2, long / 2, deep / 2), at, turned((0, 0, 1), side * math.radians(lean)))
        s.body(box(long / 2, thick / 2, deep / 2), (0, foot + tall + thick / 2, 0))
    return s


def heavy_on_light(ratio=10.0, frames=36000):
    """A block `ratio` times as heavy on a 1 kg one, both 0.3 by 0.2 by 0.3 m."""
    s = Scene(frames, every=60)
    floor(s)
    one = 1.0 / (0.3 * 0.2 * 0.3)
    s.body(box(0.15, 0.1, 0.15), (0, 0.1, 0), density=one)
    s.body(box(0.15, 0.1, 0.15), (0, 0.3, 0), density=one * ratio)
    return s


def arch(thick, stones=20, radius=1.0, mu=0.8, frames=600):
    """A round stone arch, `thick` as a share of its radius, on two stones built into the ground."""
    s = Scene(frames, every=60)
    span = math.pi / stones
    h = math.tan(span / 2)
    thick *= radius
    half = ((radius + thick / 2) * h, thick / 2, 0.3 * radius)
    taper = thick * h
    wide, narrow = 2 * half[0], 2 * (half[0] - taper)
    rise = thick * (wide + 2 * narrow) / (3 * (wide + narrow)) - thick / 2
    for k in range(stones + 2):
        a = (k - 0.5) * span
        # The wedge's own y points inward, so its wide face is the outer one; its x goes along the arch.
        at = tuple((radius - rise) * x for x in (math.cos(a), math.sin(a), 0))
        s.body(f"wedge {half[0]!r} {half[1]!r} {half[2]!r} {taper!r}", at, turned((0, 0, 1), a + math.pi / 2),
               density=2400.0, mu=mu, fixed=not 1 <= k <= stones)
    return s


def pendulum(seconds=100):
    """The benchmark's A01: a small cube at the end of a metre, let go level."""
    s = Scene(60 * seconds, gravity=9.81)
    post = s.body(box(0.025, 0.025, 0.025), (0, 0, 0), group=1, fixed=True)
    bob = s.body(box(0.025, 0.025, 0.025), (1, 0, 0), group=1, density=1.0 / 0.05**3)
    s.joint("hinge", post, bob, (0, 0, 0))
    return s


def four_bars(n=40, seconds=20):
    """The benchmark's A02: `n` parallelogram four-bars in a row, let go at 1 m/s from their unstable pose."""
    s = Scene(60 * seconds, gravity=9.81)
    base = s.body(box(0.025, 0.025, 0.025), (0, -1, 0), group=1, fixed=True)
    rod = 1.0 / (0.02 * 0.02)
    cranks = []
    for k in range(n + 1):
        crank = s.body(box(0.01, 0.5, 0.01), (k, 0.5, 0), v=(0.5, 0, 0), w=(0, 0, -1), density=rod, group=1)
        s.joint("hinge", base, crank, (k, 0, 0))
        if cranks:
            bar = s.body(box(0.5, 0.01, 0.01), (k - 0.5, 1, 0), v=(1, 0, 0), density=rod, group=1)
            s.joint("hinge", cranks[-1], bar, (k - 1, 1, 0))
            s.joint("hinge", bar, crank, (k, 1, 0))
        cranks.append(crank)
    return s


# --- Scenes for speed: gate row F4. ------------------------------------------------------------------------------


def pyramid(base=100, frames=200):
    """Box3D's own large pyramid: 5,050 cubes of a metre, none allowed to sleep."""
    s = Scene(frames, every=0)
    s.body(box(400.0, 1.0, 400.0), (0, -1, 0), fixed=True)
    for i in range(base):
        for j in range(i, base):
            s.body(box(0.5, 0.5, 0.5), ((i + 1) * 0.5 + (j - i) - 0.5 * base, i + 0.5, 0), density=100.0)
    return s


def grid(n=100, frames=100):
    """Box3D's own grid of balls, joined to their neighbours and hung from its top row."""
    s = Scene(frames, every=0)
    ids = {}
    for k in range(n):
        for i in range(n):
            ids[k, i] = s.body("sphere 0.4", (k, -i, 0), group=1, fixed=i == 0)
            if i:
                s.joint("ball", ids[k, i - 1], ids[k, i], (k, 0.5 - i, 0))
            if k and i:  # Its top row is joined too, which ties one fixed ball to another.
                s.joint("ball", ids[k - 1, i], ids[k, i], (k - 0.5, -i, 0))
    return s


def tumble(boxes=True, layers=80, frames=500, points=None):
    """Box3D's convex pile, 8 by 8 by `layers`: its own 32-cornered hulls, or cubes that fit in their sphere, each
    turned its own way so that they tumble as the hulls do."""
    s = Scene(frames, every=0)
    s.body(box(250.0, 1.0, 250.0), (0, -1, 0), fixed=True)
    state = 12345

    def rand():
        nonlocal state
        state = (1103515245 * state + 12345) % 2**31
        return state / 2**31

    half = 2.0 / math.sqrt(3.0)
    shape = box(half, half, half) if boxes else f"hull {len(points)} " + " ".join(repr(x) for p in points for x in p)
    for layer in range(layers):
        for z in range(8):
            for x in range(8):
                turn = (0, 0, 0, 1)
                if boxes:
                    a = [rand() for _ in range(3)]
                    u, v = math.sqrt(1 - a[0]), math.sqrt(a[0])
                    b, c = 2 * math.pi * a[1], 2 * math.pi * a[2]
                    turn = (u * math.sin(b), u * math.cos(b), v * math.sin(c), v * math.cos(c))
                s.body(shape, (4.0 * (x - 4), 2 + 4.0 * layer, 4.0 * (z - 4)), turn)
    return s


def pile(count=10000, layers=4, frames=600):
    """Kinetic's own scene H: loose cubes of a metre in four loose layers."""
    s = Scene(frames, every=0)
    s.body(box(400.0, 0.5, 400.0), (0, -0.5, 0), fixed=True)
    side = math.isqrt(count // layers - 1) + 1
    for y in range(layers):
        for i in range(side):
            for j in range(side):
                at = (i * 1.1 - side * 0.55, 0.5 + y * 1.05, j * 1.1 - side * 0.55)
                s.body(box(0.5, 0.5, 0.5), at, density=600.0)
    return s
