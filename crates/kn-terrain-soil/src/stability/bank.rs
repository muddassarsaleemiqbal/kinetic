//! Banks that slip along a round surface deep in their soil (`terrain.md` §3.13), as clay does where a hillside's thin cover ([`super::Hillside`]) is not what gives.
//!
//! - **Whether it holds:** Bishop's simplified method of slices over the worst circle there is (A. W. Bishop, *Géotechnique* 5(1), 1955). At a factor of safety `F` the soil bears
//!   `Σ (c b + (W − u b) tan φ) / (cos α + sin α tan φ / F)` on it and is driven by `Σ W sin α`, and `F` is the one over the other.
//! - **Water in the ground** lifts the soil off the circle by its pressure, `u`. Water that stands against the bank holds it up. So a bank slips when the water before it is let down faster than the ground
//!   behind it drains.
//! - **How it goes on:** what lies over the circle turns about its middle, down at the head and up at the toe, until it has nothing more to fall by. The clay on the circle has lost part of its strength by then.

use core::f64::consts::PI;

/// Water's weight, N/m³, and gravity, m/s².
const WATER: f64 = 9_806.65;
const G: f64 = 9.806_65;
/// Slices over a circle, and tries at its factor of safety.
const SLICES: u32 = 40;
const TRIES: u32 = 30;
/// How many heads, toes and depths of circle the worst is looked for among, and how often round the best of those.
const HEADS: u32 = 24;
const TOES: u32 = 9;
const BOWS: u32 = 12;
const CLOSER: u32 = 5;
/// The least share of `cos α + sin α tan φ / F`: steep slices at the toe have it near 0.
const LEAST: f64 = 0.2;

/// The soil at a place.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Holds {
    /// Its cohesion, Pa.
    pub cohesion: f64,
    /// The tangent of its angle of friction.
    pub friction: f64,
    /// What it weighs, N/m³, the water in it with it.
    pub weight: f64,
}

/// A bank's section: the ground along a line that goes up it.
pub struct Bank<'a> {
    /// The ground's height, m, `x` metres along.
    pub top: &'a dyn Fn(f64) -> f64,
    /// The height the water in the ground stands at there.
    pub table: &'a dyn Fn(f64) -> f64,
    /// The height that open water stands at against it; below the ground where there is none.
    pub pool: f64,
    /// Its soil at `(x, y)`.
    pub soil: &'a dyn Fn(f64, f64) -> Holds,
}

/// A circle that a bank may slip on.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Circle {
    /// Its middle, along and up, m.
    pub middle: [f64; 2],
    /// Its radius.
    pub radius: f64,
    /// Where along the ground it comes out at the toe, and where it goes in at the head.
    pub ends: [f64; 2],
}

/// What a circle is held by and driven by, about its middle and over its radius, N for each metre of bank.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Balance {
    /// What holds it, at a factor of safety of one.
    pub holds: f64,
    /// What drives it down.
    pub drives: f64,
    /// The mass over it, kg for each metre.
    pub mass: f64,
}

impl Circle {
    /// The circle through the points `toe` and `head` that lies `bow` of the way between them under the line that joins them. None where it would lean back over itself at its head.
    #[must_use]
    pub fn through(toe: [f64; 2], head: [f64; 2], bow: f64) -> Option<Self> {
        let [run, rise] = [head[0] - toe[0], head[1] - toe[1]];
        let chord = libm::hypot(run, rise);
        if run <= 0.0 || rise <= 0.0 || bow <= 0.0 {
            return None;
        }
        let radius = chord * (1.0 + 4.0 * bow * bow) / (8.0 * bow);
        let out = radius - bow * chord;
        let middle = [toe[0] + 0.5 * run - rise / chord * out, toe[1] + 0.5 * rise + run / chord * out];
        // Its lower half is what it is read on.
        (middle[1] >= head[1]).then_some(Self { middle, radius, ends: [toe[0], head[0]] })
    }

    /// Its height `x` along.
    #[must_use]
    pub fn at(&self, x: f64) -> f64 {
        let across = x - self.middle[0];
        self.middle[1] - libm::sqrt((self.radius * self.radius - across * across).max(0.0))
    }

    /// The slices over it: each one's middle, its base's height and slope as a sine, and its width.
    fn slices(&self) -> impl Iterator<Item = (f64, f64, f64, f64)> + use<> {
        let circle = *self;
        let [toe, head] = self.ends;
        let wide = (head - toe) / f64::from(SLICES);
        (0..SLICES).map(move |n| {
            let x = toe + (f64::from(n) + 0.5) * wide;
            (x, circle.at(x), (x - circle.middle[0]) / circle.radius, wide)
        })
    }
}

impl Bank<'_> {
    /// How many times over it holds on `circle`; none where nothing drives it.
    #[must_use]
    pub fn safety(&self, circle: &Circle) -> Option<f64> {
        let rows = self.rows(circle);
        let drives: f64 = rows.iter().map(|r| r.weight * r.sine).sum();
        if drives <= 0.0 {
            return None;
        }
        let mut safe = 1.0;
        for _ in 0..TRIES {
            let next = rows.iter().map(|r| r.bears(safe)).sum::<f64>() / drives;
            let done = (next - safe).abs() < 1e-5 * next;
            safe = next.max(1e-3);
            if done {
                break;
            }
        }
        Some(safe)
    }

    /// What holds and drives the soil over `circle` once it moves, `left` of its cohesion and friction still in it.
    #[must_use]
    pub fn balance(&self, circle: &Circle, left: [f64; 2]) -> Balance {
        let rows = self.rows(circle).into_iter().map(|r| Row {
            cohesion: r.cohesion * left[0],
            friction: r.friction * left[1],
            ..r
        });
        rows.fold(Balance::default(), |b, r| Balance {
            holds: b.holds + r.bears(1.0),
            drives: b.drives + r.weight * r.sine,
            mass: b.mass + r.whole / G,
        })
    }

    /// The slices over `circle` with something in them.
    fn rows(&self, circle: &Circle) -> Vec<Row> {
        let row = |(x, base, sine, wide): (f64, f64, f64, f64)| {
            let deep = (self.top)(x) - base;
            if deep <= 0.0 {
                return None;
            }
            let soil = (self.soil)(x, base);
            let whole = soil.weight * deep * wide;
            // Standing water presses all round what is under it: that soil weighs less by as much, and only what stands higher in the ground lifts it off its circle.
            let under = (self.pool.min((self.top)(x)) - base).clamp(0.0, deep);
            let table = (self.table)(x).min((self.top)(x)).max(self.pool.min((self.top)(x)));
            let lift = WATER * (table - base.max(self.pool)).max(0.0);
            let weight = whole - WATER * under * wide;
            let normal = (weight - lift * wide).max(0.0);
            Some(Row { whole, weight, normal, sine, cohesion: soil.cohesion * wide, friction: soil.friction })
        };
        circle.slices().filter_map(row).collect()
    }

    /// The circle it holds least on, and how many times over, of those that go in between `heads` along it and come out between `toes`.
    #[must_use]
    pub fn worst(&self, toes: [f64; 2], heads: [f64; 2]) -> Option<(Circle, f64)> {
        let mut best: Option<(Circle, f64)> = None;
        let mut box_of = [toes, heads, [0.02, 0.45]];
        for _ in 0..CLOSER {
            let [toes, heads, bows] = box_of;
            let at = |[low, high]: [f64; 2], n: u32, of: u32| low + (high - low) * f64::from(n) / f64::from(of - 1);
            let mut found = None;
            for (t, h, b) in (0..TOES).flat_map(|t| (0..HEADS).flat_map(move |h| (0..BOWS).map(move |b| (t, h, b)))) {
                let (toe, head, bow) = (at(toes, t, TOES), at(heads, h, HEADS), at(bows, b, BOWS));
                let Some(circle) = Circle::through([toe, (self.top)(toe)], [head, (self.top)(head)], bow) else {
                    continue;
                };
                let Some(safe) = self.safety(&circle) else { continue };
                if best.is_none_or(|(_, s)| safe < s) {
                    best = Some((circle, safe));
                    found = Some([toe, head, bow]);
                }
            }
            // Closer round the best so far.
            let Some(middle) = found else {
                box_of = box_of.map(|[low, high]| [low + 0.25 * (high - low), high - 0.25 * (high - low)]);
                continue;
            };
            let mut next = box_of;
            for ((side, at), whole) in next.iter_mut().zip(middle).zip([toes, heads, bows]) {
                let half = 0.2 * (whole[1] - whole[0]);
                *side = [(at - half).max(whole[0]), (at + half).min(whole[1])];
            }
            box_of = next;
        }
        best
    }
}

/// A slice's own numbers.
#[derive(Clone, Copy, Debug)]
struct Row {
    /// What it weighs, N, and what of that drives it, the water that stands round it taken off.
    whole: f64,
    weight: f64,
    /// What presses on its base.
    normal: f64,
    /// Its base's slope.
    sine: f64,
    /// Its base's cohesion over its width, N, and friction.
    cohesion: f64,
    friction: f64,
}

impl Row {
    /// What it bears at a factor of safety `safe`.
    fn bears(&self, safe: f64) -> f64 {
        let cosine = libm::sqrt((1.0 - self.sine * self.sine).max(0.0));
        (self.cohesion + self.normal * self.friction) / (cosine + self.sine * self.friction / safe).max(LEAST)
    }
}

/// What has slipped on a circle: how far it has turned, and how fast it turns.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Turn {
    /// How far, rad.
    pub angle: f64,
    /// How fast, rad/s.
    pub rate: f64,
}

impl Turn {
    /// `dt` seconds of it on `circle` under `balance`.
    pub fn step(&mut self, circle: &Circle, balance: &Balance, dt: f64) {
        // As a hoop as heavy as what lies on it.
        let inertia = balance.mass * circle.radius;
        if inertia <= 0.0 {
            return;
        }
        let pulls = balance.drives - balance.holds;
        self.rate = (self.rate + pulls / inertia * dt).max(0.0);
        self.angle = (self.angle + self.rate * dt).min(0.5 * PI);
    }

    /// From where to where along it lies the ground that turns, now.
    #[must_use]
    pub fn reach(&self, circle: &Circle, top: impl Fn(f64) -> f64) -> core::ops::Range<f64> {
        let goes = |s: f64| {
            let (dx, dy) = (s - circle.middle[0], top(s) - circle.middle[1]);
            circle.middle[0] + dx * libm::cos(self.angle) + dy * libm::sin(self.angle)
        };
        goes(circle.ends[0])..goes(circle.ends[1])
    }

    /// The ground's height `x` along once what lay under `top` over `circle` has turned so far: the bare circle where that has left it, the turned ground where it lies, and `top` elsewhere.
    #[must_use]
    pub fn lies(&self, circle: &Circle, top: impl Fn(f64) -> f64, x: f64) -> f64 {
        let [cx, cy] = circle.middle;
        let (sin, cos) = (libm::sin(self.angle), libm::cos(self.angle));
        let [toe, head] = circle.ends;
        // A point `p` of the ground goes towards the toe and down at the head: by `−angle` about the middle. Where a point that was at `s` along comes to.
        let goes = |s: f64| {
            let (dx, dy) = (s - cx, top(s) - cy);
            [cx + dx * cos + dy * sin, cy - dx * sin + dy * cos]
        };
        let [first, last] = [goes(toe), goes(head)];
        if x > last[0] {
            return if x < head { circle.at(x).min(top(x)) } else { top(x) };
        }
        if x < first[0] {
            return top(x);
        }
        // Which point came to `x`: they keep their order while it turns less than the ground is steep.
        let (mut low, mut high) = (toe, head);
        for _ in 0..40 {
            let middle = 0.5 * (low + high);
            if goes(middle)[0] < x {
                low = middle;
            } else {
                high = middle;
            }
        }
        let now = goes(0.5 * (low + high))[1];
        // What has come out past the old toe lies on the ground there.
        if x < toe { now.max(top(x)) } else { now }
    }
}

#[cfg(test)]
mod tests;
