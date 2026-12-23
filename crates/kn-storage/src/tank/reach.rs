//! How far a tank's liquid can go (`docs/decisions.md` §1135): its centre's place, its lift and its surface's slope as it runs to one side,
//! exactly, for a level surface that leans.
//!
//! As its surface leans the liquid's centre goes along a curve that is everywhere parallel to that surface, so to hold it aside at `x` takes
//! `g` times the slope `U(x)` there, and `U` is the slope of its lift: what a mode's spring `ω² q` is at first, and what it hardens to once
//! the floor is bared or the roof wetted. In a box of span `l`, `h` deep of `H`:
//!
//! - **Clear of floor and roof**: `x = l² U / 12 h`, a spring.
//! - **A wedge at one end**, the floor bared: its length `a = 3 (l/2 − x)`, `U = 2 h l / a²`.
//! - **The end full to the roof**: with `P = h l / H` and `e = l/2 − x`, `H / U = √(24 P (e − P/2))`, and past `e = P/2` it cannot go: it stands
//!   on end against the wall.
//!
//! **A bore.** What an end wall stops of a flow much faster than a wave goes stops as behind the bore that fills a channel from its end: what
//! still runs falls evenly to nothing while the bore goes from one end to the other, so the centre's speed `v` dies at `v² / 2 (x_end − x)`,
//! and the liquid presses on the wall with that. A gentle wave turns round whole ([`Reach::breaks`]).
//!
//! More than half full, the air does the same upside down. In a lying cylinder sideways the centre goes round the axis at its depth `d`,
//! `U = x / √(d² − x²)`.

use kn_math::det::{clamp, max, min, sqrt};

/// Halvings that find a step's end.
const HALVINGS: u32 = 48;
/// How near its end wall liquid is taken to stand, of its way there.
const NEAR: f64 = 1.0 - 1e-9;

/// What a liquid's centre moves on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Reach {
    /// A box's span, the liquid's depth and the roof's height over the floor.
    Span([f64; 3]),
    /// A lying cylinder's: its centre's depth under the axis.
    Round(f64),
}

/// A box no more than half full: its slope and its lift where its centre has gone `x` aside, `x` not less than nothing.
fn heaped([l, h, high]: [f64; 3], x: f64) -> (f64, f64) {
    let clear = 12.0 * h * x / (l * l);
    if clear * l <= 2.0 * h {
        return (clear, 0.5 * clear * x);
    }
    let e = 0.5 * l - x;
    let (a, full) = (3.0 * e, h * l / high);
    let slope = 2.0 * h * l / (a * a);
    if slope * a <= high {
        return (slope, slope * a / 3.0 - 0.5 * h);
    }
    let w = sqrt(max(24.0 * full * (e - 0.5 * full), 0.0));
    (high / max(w, 1e-12 * l), 0.5 * (high - h) - high * w / (12.0 * full))
}

/// Where the centre of a box no more than half full stands with its surface at `slope`, not less than nothing.
fn aside([l, h, high]: [f64; 3], slope: f64) -> f64 {
    if slope * l <= 2.0 * h {
        return l * l * slope / (12.0 * h);
    }
    let a = sqrt(2.0 * h * l / slope);
    if slope * a <= high {
        return 0.5 * l - a / 3.0;
    }
    let (w, full) = (high / slope, h * l / high);
    0.5 * l - 0.5 * full - w * w / (24.0 * full)
}

/// The half of a box that is no more than half full, liquid or air, and how its centre's way compares with the liquid's.
fn lesser([l, h, high]: [f64; 3]) -> ([f64; 3], f64) {
    if 2.0 * h <= high { ([l, h, high], 1.0) } else { ([l, high - h, high], h / (high - h)) }
}

impl Reach {
    /// The surface's slope and the centre's lift, m, where the centre has gone `x` m aside.
    pub(super) fn at(self, x: f64) -> (f64, f64) {
        let far = min(x.abs(), NEAR * self.most());
        let (slope, lift) = match self {
            Self::Span(span) => {
                let (half, by) = lesser(span);
                let (slope, lift) = heaped(half, by * far);
                (slope, lift / by)
            }
            Self::Round(d) => {
                let down = sqrt(max(d * d - far * far, 0.0));
                (far / max(down, 1e-12 * d), d - down)
            }
        };
        (if x < 0.0 { -slope } else { slope }, lift)
    }

    /// Where the centre stands under a surface at `slope`, m.
    pub(super) fn under(self, slope: f64) -> f64 {
        let u = slope.abs();
        let x = match self {
            Self::Span(span) => {
                let (half, by) = lesser(span);
                aside(half, u) / by
            }
            Self::Round(d) => d * u / sqrt(1.0 + u * u),
        };
        if slope < 0.0 { -x } else { x }
    }

    /// The furthest the centre can go, m: the liquid standing on end.
    pub(super) fn most(self) -> f64 {
        match self {
            Self::Span([l, h, high]) => 0.5 * l * (1.0 - h / high),
            Self::Round(d) => d,
        }
    }

    /// Whether at `x` it is held as a spring holds it.
    pub(super) fn springs(self, x: f64) -> bool {
        match self {
            Self::Span(span) => {
                let ([l, h, _], by) = lesser(span);
                6.0 * by * x.abs() <= l && h > 0.0
            }
            Self::Round(_) => false,
        }
    }

    /// How much of a flow at `v` stops in a bore as its end wall turns it, under `g`: none of a gentle wave, that turns round whole, and all
    /// of one much faster than the wave, `F² / (1 + F²)` at the Froude number `F` (an estimate).
    pub(super) fn breaks(self, v: f64, g: f64) -> f64 {
        match self {
            Self::Span([_, h, _]) => v * v / (v * v + g * h),
            Self::Round(_) => 0.0,
        }
    }

    /// One step of `dt` of a mode of which `share` of its way moves the centre, from `(q, v)` under the force `f` a kilogram and `g`, damped
    /// at `damping`, 1/s. It keeps its energy but for the damping's and what runs into its heap loses there.
    pub(super) fn step(
        self,
        (q, v): (f64, f64),
        (f, g): (f64, f64),
        (share, damping): (f64, f64),
        dt: f64,
    ) -> (f64, f64) {
        let most = NEAR * self.most() / share;
        let from = self.at(share * q).1;
        // The bore's: what runs on towards the end it heaps up at.
        let left = max(most - q.abs(), 1e-6 * most);
        let runs = match self {
            Self::Span(_) if q * v > 0.0 && !self.springs(share * q) => 1.0,
            Self::Span(_) if q * v > 0.0 => self.breaks(share * v, g),
            _ => 0.0,
        };
        let damping = damping + 0.5 * runs * v.abs() / left;
        let ends = |to: f64| {
            let gone = to - q;
            let spring = if gone.abs() > 1e-9 * most {
                (self.at(share * to).1 - from) / (share * gone)
            } else {
                self.at(share * (q + 0.5 * gone)).0
            };
            let half = 0.5 * damping * dt;
            (v * (1.0 - half) - dt * (f + g * spring)) / (1.0 + half)
        };
        let past = |to: f64| to - q - 0.5 * dt * (v + ends(to)) > 0.0;
        let (mut lo, mut hi) = (-most, most);
        if past(lo) || !past(hi) {
            return (if past(lo) { lo } else { hi }, 0.0);
        }
        for _ in 0..HALVINGS {
            let mid = 0.5 * (lo + hi);
            if past(mid) { hi = mid } else { lo = mid }
        }
        let to = clamp(0.5 * (lo + hi), -most, most);
        (to, ends(to))
    }
}
