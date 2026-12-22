//! One wheel alone over its rail, its tread and its flange each a place of its own at every offset.
//!
//! A worn-shaped wheel such as the S1002 lies so close along its rail that its nearest point leaps about as it shifts:
//! from one side of the tread to the other, into the root, up to the flange, millimetres for a tenth of a millimetre's
//! shift. A loaded wheel does no such thing: steel gives by some hundredth of a millimetre there, so its load is
//! carried by everything that near, and it moves smoothly across. The usual remedy is the quasi-elastic contact of
//! Schupp, Weidemann and Mauer ("Modelling the contact between wheel and rail within multibody system simulation",
//! *Vehicle System Dynamics* 41(5), 2004, §3.2, after Netter 1998): each point of the wheel is weighed by its gap `g`
//! as `exp(−g / ε)`, `ε` small, and the gap, the place, the radius and the curvature are that weight's means:
//!
//! ```text
//! S(u) = −ε ln (∫ exp(−g(x, u) / ε) dx / L)
//! ```
//!
//! `S` is smooth in the offset `u`, and its slope in `u` is the weight's mean of the rail's slope, so a normal at that
//! slope pushes as the height's own fall does and gives the wheel no energy as it goes up and down.
//!
//! That is done for the tread with its root and for the flange apart, for the two are borne on at once, at angles far
//! from each other, and grip on heads of their own. Both are there at every offset, each with its gap, so neither
//! comes or goes under load.

use core::f64::consts::PI;

use kn_units::{Meters, Radians};
use libm::{atan, cos, exp, log, sqrt};

use super::side::{Rail, Wheel};
use super::solve::{Contact, Seat, Second};

/// The depth the steel gives by, `ε`, m: an estimate, a tenth of what a loaded wheel is pressed into its rail.
const GIVES: f64 = 1.0e-5;
/// Gaps wider than this many `ε` over the least weigh nothing.
const FAR: f64 = 25.0;
/// The curvature, 1/m, at which a place stands at its rigid height: a new tread's on the crown of its rail. Flatter
/// places stand up to a few hundredths of a millimetre higher, and sharper ones as much lower.
const TREAD: f64 = 3.3;
/// The sharpest a place is taken for, 1/m: a radius of a millimetre. Only a place far off its rail, where the edge of
/// its share of the wheel happens to be nearest, comes out sharper.
const SHARPEST: f64 = 1.0e3;

/// A place of a wheel: how high it stands the axle, and where it bears.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Place {
    height: f64,
    across: f64,
    angle: f64,
    radius: f64,
    curvature: f64,
}

/// A wheel's tread and its flange at one offset.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Zones([Option<Place>; 2]);

/// A wheel's points shared between its tread with its root and its flange.
pub(super) struct Shared {
    /// Its points, `(Y, r, dy)`: out from the track's centre, radius, and the width each stands for.
    zones: [Vec<(f64, f64, f64)>; 2],
}

impl Shared {
    pub(super) fn new(wheel: &Wheel, taping: f64) -> Self {
        let mut zones = [Vec::new(), Vec::new()];
        let root = wheel.root(taping);
        for (y, r, width) in wheel.widths() {
            let [tread, flange] = &mut zones;
            if root.is_some_and(|root| y < root) { flange.push((y, r, width)) } else { tread.push((y, r, width)) }
        }
        Self { zones }
    }

    /// Both places with the wheel at `offset` outward and no roll.
    pub(super) fn at(&self, rail: &Rail, offset: f64) -> Zones {
        Zones(self.zones.each_ref().map(|points| place(rail, points, offset)))
    }
}

/// The place `points` bear at with their wheel at `offset`; `None` where they are off the rail.
fn place(rail: &Rail, points: &[(f64, f64, f64)], offset: f64) -> Option<Place> {
    let gaps =
        || points.iter().filter_map(|&(y, r, w)| rail.height(offset + y).map(|top| (-r - top, offset + y, r, w)));
    let least = gaps().map(|g| g.0).fold(f64::INFINITY, f64::min);
    if !least.is_finite() {
        return None;
    }
    let (mut all, mut across, mut radius, mut slope) = (0.0, 0.0, 0.0, 0.0);
    let near = || gaps().filter(|g| g.0 - least < FAR * GIVES);
    let weight = |gap: f64, width: f64| exp(-(gap - least) / GIVES) * width;
    for (gap, x, r, width) in near() {
        let w = weight(gap, width);
        all += w;
        across += w * x;
        radius += w * r;
        slope += w * rail.slope(x);
    }
    if all <= 0.0 {
        return None;
    }
    let (across, radius, slope) = (across / all, radius / all, slope / all);
    let spread = near().map(|(gap, x, _, width)| weight(gap, width) * (x - across).powi(2)).sum::<f64>() / all;
    let angle = atan(slope);
    // A place of relative curvature `k` leaning at `δ` has gaps `k x² / (2 cos³ δ)`, a bell of spread `ε cos³ δ / k`.
    let curvature = if spread > 0.0 { (GIVES * cos(angle).powi(3) / spread).min(SHARPEST) } else { SHARPEST };
    let height = -least + GIVES * log(all / sqrt(2.0 * PI * GIVES / TREAD));
    Some(Place { height, across, angle, radius, curvature })
}

impl Zones {
    /// Between these places and `next`'s at `t`.
    pub(super) fn mix(&self, next: &Self, t: f64) -> Self {
        let [a, b] = self.0;
        let [c, d] = next.0;
        Self([(a, c), (b, d)].map(|ends| match ends {
            (Some(p), Some(q)) => {
                let m = |a: f64, b: f64| a + (b - a) * t;
                Some(Place {
                    height: m(p.height, q.height),
                    across: m(p.across, q.across),
                    angle: m(p.angle, q.angle),
                    radius: m(p.radius, q.radius),
                    curvature: m(p.curvature, q.curvature),
                })
            }
            (p, q) => {
                if t < 0.5 {
                    p
                } else {
                    q
                }
            }
        }))
    }

    /// The seat at `offset`: the wheel stands on its higher place, and the other is its second.
    pub(super) fn seat(&self, offset: Meters) -> Seat {
        let (on, other) = match self.0 {
            [Some(tread), Some(flange)] if flange.height > tread.height => (flange, Some(tread)),
            [Some(tread), flange] => (tread, flange),
            [None, Some(flange)] => (flange, None),
            [None, None] => return Seat { offset, ..Seat::default() },
        };
        Seat {
            offset,
            lift: Meters::new(on.height),
            contact: Contact {
                across: Meters::new(on.across),
                angle: Radians::new(on.angle),
                radius: Meters::new(on.radius),
                curvature: on.curvature,
                second: other.map(|o| Second {
                    gap: Meters::new(on.height - o.height),
                    across: Meters::new(o.across),
                    angle: Radians::new(o.angle),
                    radius: Meters::new(o.radius),
                    curvature: o.curvature,
                }),
            },
        }
    }
}
