//! A tree sawn off its stump (`world-buildings-vegetation.md` §2.4): a notch on the side it is to fall to, a cut from the back towards it, and between the two the
//! strip of its own wood it turns over, the hinge.
//!
//! - **It goes** when its weight, leaning out past the hinge, bends that strip to breaking. Until then it stands, however thin the strip looks.
//! - **Where it leans the other way** its weight closes the back cut on the saw's bar, as a log's does ([`Kerf::bite`]). A wedge driven into the cut lifts it over: blow
//!   by blow, by its angle, against the weight and its friction on both sides.
//! - **Where it leans too far the way it is to go** the stem splits up its grain from the end of the back cut, half of it still on the stump: a barber's chair, which
//!   throws the other half back at whoever sawed. It does when the work that frees, a slab alone bending where the whole stem did, is more than the split takes (the energy
//!   balance of a notched beam: P. J. Gustafsson 1988, on which Eurocode 5's rule for notched ends rests). A deep notch makes it less likely, and a cut that begins inside and
//!   leaves a strap at the back until last cannot do it, since the tree goes the moment that parts.

use kn_math::det;
use kn_units::{Joules, Meters, NewtonMeters, Newtons, Radians, Seconds};

use crate::Stem;
use crate::saw::{Bite, Kerf, Saw, Side};

/// Standard gravity, m/s².
const G: f64 = 9.806_65;
/// Strips a section is summed in, and steps a split is followed up the stem in.
const STRIPS: u32 = 48;
const STEPS: u32 = 200;
/// What a split takes with one half alone loaded, over what it takes pulled straight apart: four sevenths of the work pull it apart and three sevenths shear
/// it (J. G. Williams, "On the calculation of energy release rates for cracked laminates", *International Journal of Fracture* 36, 1988), and shearing takes some 3.5 times
/// as much (an estimate).
const MIXED: f64 = 1.0 / (4.0 / 7.0 + 3.0 / 7.0 / 3.5);
/// The share of a blow's energy that drives a plastic wedge on (an estimate), and its friction on green wood (C. Kempe, *Studia Forestalia Suecica* 55, 1967, measured
/// 0.20 for steel).
const DRIVES: f64 = 0.5;
const RUBS: f64 = 0.2;

/// How a tree that is being sawn stands.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Goes {
    /// It stands.
    Stands,
    /// Its hinge gives: it goes over.
    Falls,
    /// It tips over the back of its stump and tears the hinge out: it goes the wrong way.
    Back,
    /// It splits up to so far over the cut.
    Splits(Meters),
}

/// A felling wedge.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wedge {
    /// The whole angle between its faces.
    pub angle: Radians,
    /// How thick it is at its head, which goes no further.
    pub head: Meters,
}

impl Wedge {
    /// A forester's plastic one: 11° and 21 mm at its head (O. Lindroos, T. Gullberg and T. Nordfjell, *International Journal of Forest Engineering* 18(2), 2007).
    pub const FORESTER: Self = Self { angle: Radians::new(0.192), head: Meters::new(0.021) };
}

/// A tree being felled.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Felling {
    /// Its stem.
    pub stem: Stem,
    /// How far up its cut is.
    pub up: Meters,
    /// Its section there: the notch as its cut from below, the back cut as the one from above.
    pub kerf: Kerf,
    /// How far it leans towards its fall, as it grew.
    pub lean: Radians,
    /// The strip left at the back until last, 0 where the cut began there.
    pub strap: Meters,
    /// How far in a wedge has been driven.
    pub driven: Meters,
    /// How far that opens the cut, and how wide the cut was before.
    lifts: Meters,
    /// That width.
    slack: Meters,
}

/// A slab of a round section: its area, how far its middle lies from the notch's side, and its second moment about that.
struct Slab {
    area: f64,
    middle: f64,
    second: f64,
}

/// The slab of a section `wide(y)` across from `low` to `high`.
fn slab(wide: impl Fn(f64) -> f64, [low, high]: [f64; 2]) -> Slab {
    let strip = (high - low) / f64::from(STRIPS);
    let sum = |of: &dyn Fn(f64) -> f64| {
        (0..STRIPS).map(|n| low + (f64::from(n) + 0.5) * strip).map(|y| of(y) * wide(y) * strip).sum::<f64>()
    };
    let area = det::max(sum(&|_| 1.0), 1e-12);
    let middle = sum(&|y| y) / area;
    let second = det::max(sum(&|y| (y - middle) * (y - middle)), 1e-18);
    Slab { area, middle, second }
}

impl Felling {
    /// `stem` notched `notch` deep `up` over its foot towards where it is to fall, which it `lean`s to, or away from below 0; a `strap` left at the back until last.
    #[must_use]
    pub fn new(stem: Stem, up: Meters, lean: Radians, [notch, strap]: [Meters; 2]) -> Self {
        let mut kerf = Kerf::new(stem.species, stem.width(up));
        (kerf.under, kerf.over) = (notch, strap);
        let none = Meters::new(0.0);
        Self { stem, up, kerf, lean, strap, driven: none, lifts: none, slack: Saw::FORESTER.kerf }
    }

    /// The weight that stands over `high` up the stem, N, and how high its middle is over that, m.
    fn over(&self, high: Meters) -> (f64, f64) {
        let heft = self.stem.heft();
        let top = Stem { foot: self.stem.width(high), height: self.stem.height - high, ..self.stem };
        let (wood, leaves) = (top.above(Meters::new(0.0)).value(), heft.crown.value());
        let crown = self.stem.height.value() * (1.0 - 0.5 * self.stem.species.wood().crown[0]) - high.value();
        let mass = wood + leaves;
        (mass * G, (wood * top.moments().0 + leaves * crown) / mass)
    }

    /// How far the hinge's middle and the stem's back stand apart.
    fn lever(&self) -> f64 {
        self.kerf.over.value() + 0.5 * self.kerf.left().value()
    }

    /// How far wedges have turned it over its hinge.
    #[must_use]
    pub fn turned(&self) -> Radians {
        Radians::new(self.lifts.value() / self.lever())
    }

    /// What its weight bends the hinge with, above 0 towards its fall.
    #[must_use]
    pub fn moment(&self) -> NewtonMeters {
        let (weight, high) = self.over(self.up);
        let leans = self.lean.value() + self.turned().value();
        NewtonMeters::new(weight * (high * det::sin(leans) - self.ahead().value()))
    }

    /// The work a square metre of split frees `high` up the stem, J/m²: that of the slab on the notch's side bending alone over the whole stem's. None where
    /// that slab does not bend away from the rest.
    #[must_use]
    pub fn frees(&self, high: Meters) -> f64 {
        self.split(high, self.lean).0
    }

    /// The same where what stands over `high` leans by `lean`; how sharply the slab bends there, 1/m; and the stress at its edge over what its wood bears.
    fn split(&self, high: Meters, lean: Radians) -> (f64, f64, f64) {
        let (weight, over) = self.over(high);
        let thick = self.stem.width(high).value();
        // A split keeps to the grain, which tapers with the stem.
        let at = (1.0 - self.kerf.over.value() / self.kerf.thick.value()) * thick;
        let wide = |y: f64| 2.0 * det::sqrt(det::max(y * (thick - y), 0.0));
        let (whole, front) = (slab(wide, [0.0, thick]), slab(wide, [0.0, at]));
        let bends = weight * over * det::sin(lean.value());
        let alone = bends - weight * (whole.middle - front.middle);
        if alone <= 0.0 || at >= thick {
            return (0.0, 0.0, 0.0);
        }
        let wood = self.stem.species.wood();
        let stiff = wood.stiffness.value();
        let work = |m: f64, s: &Slab| (m * m / s.second + weight * weight / s.area) / (2.0 * stiff);
        let frees = det::max(work(alone, &front) - work(bends, &whole), 0.0) / wide(at);
        let edge = det::max(front.middle, at - front.middle);
        (frees, alone / (stiff * front.second), alone * edge / (front.second * wood.strength.value()))
    }

    /// What a square metre of that split takes, J/m².
    #[must_use]
    pub fn takes(&self) -> f64 {
        MIXED * self.stem.species.wood().splits
    }

    /// How far up it splits, where it does: as the slab bends the tree leans further out on it, and so the split runs on, until the slab breaks.
    fn splits(&self) -> Option<Meters> {
        let takes = self.takes();
        let step = (self.stem.height - self.up) * (0.9 / f64::from(STEPS));
        let (mut lean, mut runs) = (self.lean, None);
        for n in 0..STEPS {
            let far = step * f64::from(n);
            let (frees, bends, strained) = self.split(self.up + far, lean);
            if frees < takes {
                break;
            }
            runs = Some(far + step);
            if strained >= 1.0 {
                break;
            }
            lean += Radians::new(bends * step.value());
        }
        runs
    }

    /// The two halves of a stem split from the end of the back cut, the notch's first: how thick each is over the stem's thickness, and its area over the stem's squared.
    #[must_use]
    pub fn halves(&self) -> [[f64; 2]; 2] {
        let at = 1.0 - self.kerf.over.value() / self.kerf.thick.value();
        let wide = |y: f64| 2.0 * det::sqrt(det::max(y * (1.0 - y), 0.0));
        [[at, slab(wide, [0.0, at]).area], [1.0 - at, slab(wide, [at, 1.0]).area]]
    }

    /// How far the hinge's middle stands from the stem's towards its fall.
    #[must_use]
    pub fn ahead(&self) -> Meters {
        Meters::new(self.lever() - 0.5 * self.kerf.thick.value())
    }

    /// How it stands.
    #[must_use]
    pub fn goes(&self) -> Goes {
        if self.strap.value() > 0.0 {
            return Goes::Stands;
        }
        let (moment, holds) = (self.moment().value(), self.kerf.holds().value());
        if moment >= holds {
            return Goes::Falls;
        }
        let (weight, high) = self.over(self.up);
        let leans = self.lean.value() + self.turned().value();
        if weight * (-high * det::sin(leans) - 0.5 * self.kerf.thick.value()) > holds {
            return Goes::Back;
        }
        self.splits().map_or(Goes::Stands, Goes::Splits)
    }

    /// `saw` cuts on from the back, or behind the hinge where a strap is left, for `dt`: what it met.
    pub fn saws(&mut self, saw: &Saw, dt: Seconds) -> Bite {
        // Its weight closes the cut where it leans back, unless a strap or a wedge holds the two sides apart.
        let held = self.strap.value() > 0.0 || self.lifts.value() > 0.0;
        let closes = if held { 0.0 } else { -self.moment().value() };
        let bite = self.kerf.cuts(saw, Side::Over, NewtonMeters::new(closes), dt);
        if self.driven.value() <= 0.0 {
            self.slack = Meters::new(det::max(saw.kerf.value() - det::max(bite.closed.value(), 0.0), saw.bar.value()));
        }
        bite
    }

    /// The strap at the back is cut.
    pub fn releases(&mut self) {
        self.strap = Meters::new(0.0);
    }

    /// How hard a wedge at the back is pressed.
    #[must_use]
    pub fn presses(&self) -> Newtons {
        // The hinge bends as cracked wood does until it is at its strongest.
        let (holds, turned) = (self.kerf.holds(), self.turned().value());
        let bends = self.kerf.turns(holds).value();
        let share = if bends > 0.0 { det::min(turned / bends, 1.0) } else { 0.0 };
        Newtons::new(det::max(share * holds.value() - self.moment().value(), 0.0) / self.lever())
    }

    /// `wedge` in the back cut is struck with `blow`. How far it went in.
    pub fn strikes(&mut self, wedge: &Wedge, blow: Joules) -> Meters {
        let angle = wedge.angle.value();
        let long = wedge.head.value() / angle;
        // It goes in by hand until it fills the cut, and is no longer than the cut is deep.
        let room = det::min(det::min(long, self.kerf.over.value()) - self.driven.value(), long);
        let loose = det::max(self.slack.value() / angle - self.driven.value(), 0.0);
        let press = self.presses().value() * (angle + 2.0 * RUBS);
        let more = if press > 0.0 { DRIVES * blow.value() / press } else { long };
        let goes = det::clamp(loose + more, 0.0, det::max(room, 0.0));
        self.driven += Meters::new(goes);
        self.lifts = Meters::new(det::max(self.driven.value() * angle - self.slack.value(), 0.0));
        Meters::new(goes)
    }
}

#[cfg(test)]
mod tests;
