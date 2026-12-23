//! A boat at anchor (`docs/catalogue/marine.md`, `anchor`): a chain hanging from her bow to the seabed, and what lies at its end.
//!
//! - **The chain** is a catenary, its waves and its own motion left out. Of `L` paid out the last of it lies on the bed as long as the pull is less than what lifts
//!   it, and what lies there takes its friction off the pull before the anchor feels any: that is why chain is let go by the length and not only by its strength.
//!   Drawn taut it stretches (DNV-OS-E301: `EA` 85.4 GPa·d² for studless chain).
//! - **The anchor** holds so many times its weight, by its kind and the bed, once it has dug itself in over ten lengths of its flukes (R. J. Taylor and P. J. Valent, *Design guide for
//!   drag embedment anchors*, Naval Civil Engineering Laboratory TN-1688, 1984: flukes that swing, as a Danforth's, 11 in sand and 8 in mud, a stockless one's 4 and 4.3). A shank lifted 5° off the
//!   bed loses a quarter of that and 15° half (the seaman's rule): `1 / (1 + θ / 15°)` is both.
//! - Pulled harder it drags, by as much as leaves it holding; lifted out, it has to dig itself in again.

use kn_math::{DVec3, det};
use kn_units::{Kilograms, Meters, Newtons, Radians, Seconds};

/// Standard gravity, m/s², and what steel weighs of itself in sea water.
const GRAVITY: f64 = 9.806_65;
const SUNK: f64 = 0.87;
/// Studless chain of `d` m: its mass, kg/m, over `d²`; its stiffness, N, over `d²` (DNV-OS-E301); and what parts it, N, over `d²`: ordinary grade 30, 315 MPa over both sides of a link.
const CHAIN: [f64; 3] = [19.9e3, 85.4e9, 495e6];
/// The angle that takes half an anchor's hold, rad: 15°; and that which breaks it out, 45°.
const HALVES: f64 = core::f64::consts::PI / 12.0;
const BREAKS: f64 = core::f64::consts::FRAC_PI_4;
/// A fluke's length over the cube root of its anchor's mass, m/kg^⅓: 1.95 m of a 4.5 t Danforth's.
const FLUKE: f64 = 0.118;
/// How many of those it digs in over, and what an anchor holds of its most lying on the bed.
const DIGS: f64 = 10.0;
const LIES: f64 = 0.08;
/// The fastest an anchor is dragged, m/s.
const FASTEST: f64 = 4.0;

/// What the bed is of.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Seabed {
    /// Sand.
    #[default]
    Sand,
    /// Soft mud.
    Mud,
    /// Bare rock: no anchor digs in, and only its weight rubs (an estimate).
    Rock,
}

/// An anchor's kind.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Kind {
    /// Two broad flukes that swing: a small craft's.
    #[default]
    Fluke,
    /// A ship's, stockless, stowed in its hawse.
    Stockless,
}

impl Kind {
    /// How many times its weight it holds dug into `bed`, pulled along it.
    const fn holds(self, bed: Seabed) -> f64 {
        match (self, bed) {
            (Self::Fluke, Seabed::Sand) => 11.0,
            (Self::Fluke, Seabed::Mud) => 8.0,
            (Self::Stockless, Seabed::Sand) => 4.0,
            (Self::Stockless, Seabed::Mud) => 4.3,
            (_, Seabed::Rock) => 0.8,
        }
    }
}

impl Seabed {
    /// The friction of chain that slides on it (the same guide's table 8.1).
    const fn rubs(self) -> f64 {
        match self {
            Self::Sand => 0.74,
            Self::Mud | Self::Rock => 0.56,
        }
    }
}

/// Ground tackle.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tackle {
    /// Its anchor's kind, and its mass.
    pub anchor: (Kind, Kilograms),
    /// Its chain's bar, across.
    pub bar: Meters,
}

impl Tackle {
    /// A metre of its chain's weight in the water, N/m.
    #[must_use]
    pub fn weighs(&self) -> f64 {
        let [mass, ..] = CHAIN;
        mass * self.bar.value() * self.bar.value() * SUNK * GRAVITY
    }

    /// The pull that parts its chain.
    #[must_use]
    pub fn parts(&self) -> Newtons {
        let [.., parts] = CHAIN;
        Newtons::new(parts * self.bar.value() * self.bar.value())
    }
}

/// How a chain hangs.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Hangs {
    /// The pull along the water, the same all the way down.
    pub along: Newtons,
    /// What it pulls down with at the bow.
    pub down: Newtons,
    /// How much of it lies on the bed.
    pub lies: Meters,
    /// Its angle over the bed at the anchor.
    pub lifts: Radians,
}

/// The chain of `weighs` N/m and stiffness `stretches` N, `length` m of it out, whose ends stand `across` m apart and `up` m over each other.
#[must_use]
pub fn hangs((weighs, stretches): (f64, f64), length: f64, across: f64, up: f64) -> Hangs {
    let up = up.max(0.01);
    if across <= length - up {
        // Straight down, the rest of it in a heap.
        return Hangs {
            along: Newtons::new(0.0),
            down: Newtons::new(weighs * up.min(length)),
            lies: Meters::new((length - up).max(0.0)),
            lifts: Radians::new(0.0),
        };
    }
    let drawn = |along: f64| length * (1.0 + (along + 0.5 * weighs * up) / stretches);
    // What it spans at `along`, and how much of it is off the bed.
    let spans = |along: f64| {
        let (a, whole) = (along / weighs, drawn(along));
        let off = det::sqrt(up * (up + 2.0 * a));
        if off <= whole {
            (whole - off + a * acosh(1.0 + up / a), off)
        } else {
            let chord = det::sqrt((whole * whole - up * up).max(0.0));
            (2.0 * a * asinh(chord / (2.0 * a)), whole)
        }
    };
    let (mut low, mut high) = (1e-6 * weighs * up, stretches);
    for _ in 0..44 {
        let middle = det::sqrt(low * high);
        if spans(middle).0 < across {
            low = middle;
        } else {
            high = middle;
        }
    }
    let along = det::sqrt(low * high);
    let (whole, off) = (drawn(along), spans(along).1);
    let (down, lifts) = if off < whole {
        (weighs * off, 0.0)
    } else {
        let half = across * weighs / (2.0 * along);
        let down = 0.5 * weighs * (whole + up / det::tanh(half));
        (down, det::atan2((down - weighs * whole).max(0.0), along))
    };
    Hangs {
        along: Newtons::new(along),
        down: Newtons::new(down),
        lies: Meters::new((whole - off).max(0.0)),
        lifts: Radians::new(lifts),
    }
}

impl Hangs {
    /// The point of `mooring`'s chain a share `share` of the way over the water from its anchor to the bow, m.
    #[must_use]
    pub fn along_it(&self, mooring: &Mooring, bow: DVec3, share: f64) -> DVec3 {
        let from = mooring.anchor;
        let whole = det::hypot(bow.x - from.x, bow.z - from.z);
        let level = DVec3::new(share * (bow.x - from.x), 0.0, share * (bow.z - from.z));
        let up = bow.y - from.y;
        let a = self.along.value() / mooring.tackle.weighs();
        let risen = if self.lies.value() > 0.0 && a > 0.0 {
            // From where it leaves the bed: `a (cosh(x / a) − 1)`.
            let x = (share * whole - self.lies.value()).max(0.0) / a;
            (0.5 * a * (det::exp(x) + det::exp(-x) - 2.0)).min(up)
        } else {
            share * up
        };
        from + level + DVec3::Y * risen
    }
}

fn asinh(x: f64) -> f64 {
    det::ln(x + det::sqrt(x * x + 1.0))
}

fn acosh(x: f64) -> f64 {
    det::ln(x + det::sqrt((x * x - 1.0).max(0.0)))
}

/// A craft's anchor let go.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Mooring {
    /// Its tackle.
    pub tackle: Tackle,
    /// How much chain is out.
    pub paid: Meters,
    /// The bed.
    pub bed: Seabed,
    /// Where its anchor lies, m.
    pub anchor: DVec3,
    /// How far it has dug its way in since it last broke out, m, and how far it has dragged in all.
    dug: f64,
    dragged: f64,
    parted: bool,
    /// Whether it is caught under something that does not give.
    pub fouled: bool,
    /// The bed's height where it was let go, and whether it is off it, hanging from its chain.
    floor: f64,
    aweigh: bool,
}

/// What a mooring does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Holds {
    /// Its chain.
    pub chain: Hangs,
    /// The pull its anchor feels, past what lies on the bed.
    pub pull: Newtons,
    /// The most it holds as it lies and is pulled now.
    pub most: Newtons,
    /// Whether it drags.
    pub drags: bool,
    /// What it pulls the craft's bow with, N.
    pub force: DVec3,
}

/// How far from up and down a taut chain is a bar, a share of its height.
const STEEP: f64 = 0.35;

impl Mooring {
    /// An anchor let go at `at` on `bed` with `paid` of chain.
    #[must_use]
    pub const fn drop(tackle: Tackle, paid: Meters, (bed, at): (Seabed, DVec3)) -> Self {
        let floor = at.y;
        Self {
            tackle,
            paid,
            bed,
            anchor: at,
            dug: 0.0,
            dragged: 0.0,
            parted: false,
            fouled: false,
            floor,
            aweigh: false,
        }
    }

    /// How far it has dragged since it was let go.
    #[must_use]
    pub const fn dragged(&self) -> Meters {
        Meters::new(self.dragged)
    }

    /// Whether its chain has parted.
    #[must_use]
    pub const fn parted(&self) -> bool {
        self.parted
    }

    /// Whether its anchor is off the bed.
    #[must_use]
    pub const fn aweigh(&self) -> bool {
        self.aweigh
    }

    /// The most it holds with its shank `lifts` rad off the bed.
    #[must_use]
    pub fn most(&self, lifts: Radians) -> Newtons {
        let (kind, mass) = self.tackle.anchor;
        if self.fouled {
            return Newtons::new(f64::MAX);
        }
        let whole = kind.holds(self.bed) * mass.value() * GRAVITY;
        let digs = DIGS * FLUKE * det::pow(mass.value(), 1.0 / 3.0);
        let set = LIES + (1.0 - LIES) * (1.0 - det::exp(-3.0 * self.dug / digs));
        Newtons::new(whole * set / (1.0 + lifts.value() / HALVES))
    }

    /// Its chain with the bow `across` m from its anchor and `up` m over it, and the pull past what lies on the bed, N.
    fn chain(&self, across: f64, up: f64) -> (Hangs, f64) {
        let [_, stretches, _] = CHAIN;
        let bar = self.tackle.bar.value();
        let weighs = self.tackle.weighs();
        let chain = hangs((weighs, stretches * bar * bar), self.paid.value(), across, up);
        let pull = chain.along.value() - self.bed.rubs() * weighs * chain.lies.value();
        (chain, pull.max(0.0))
    }

    /// `dt` with the craft's bow at `bow`: what it does to it.
    pub fn step(&mut self, bow: DVec3, dt: Seconds) -> Holds {
        let to = DVec3::new(bow.x - self.anchor.x, 0.0, bow.z - self.anchor.z);
        let (across, up) = (to.length(), bow.y - self.anchor.y);
        let way = to.normalize_or_zero();
        let none = Holds {
            chain: Hangs::default(),
            pull: Newtons::new(0.0),
            most: Newtons::new(0.0),
            drags: false,
            force: DVec3::ZERO,
        };
        if self.parted {
            return none;
        }
        if self.aweigh || det::hypot(across, up) > self.paid.value() && across < STEEP * up {
            return self.weigh(bow);
        }
        let over = |mooring: &Self, by: f64| {
            let (chain, pull) = mooring.chain(across - by, up);
            pull - mooring.most(chain.lifts).value()
        };
        let mut slid = 0.0;
        if over(self, 0.0) > 0.0 {
            let (mut low, mut high) = (0.0, (FASTEST * dt.value()).min(across));
            for _ in 0..16 {
                let middle = 0.5 * (low + high);
                if over(self, middle) > 0.0 {
                    low = middle;
                } else {
                    high = middle;
                }
            }
            slid = high;
            self.anchor += way * slid;
            self.dragged += slid;
            self.dug += slid;
        }
        let (chain, pull) = self.chain(across - slid, up);
        if chain.lifts.value() > BREAKS {
            self.dug = 0.0;
        }
        self.parted = det::hypot(chain.along.value(), chain.down.value()) > self.tackle.parts().value();
        Holds {
            chain,
            pull: Newtons::new(pull),
            most: self.most(chain.lifts),
            drags: slid > 0.02 * dt.value(),
            force: -way * chain.along.value() - DVec3::Y * chain.down.value(),
        }
    }

    /// Its chain all but up and down and no longer than that, a bar between the bow and the bed: the anchor breaks out under more than it holds so, and then hangs.
    fn weigh(&mut self, bow: DVec3) -> Holds {
        let [_, stretches, _] = CHAIN;
        let (bar, paid) = (self.tackle.bar.value(), self.paid.value().max(0.1));
        let heavy = self.tackle.anchor.1.value() * GRAVITY;
        let hung = heavy + self.tackle.weighs() * paid;
        let hold = |chain: Hangs, pull: f64, most: Newtons, force: DVec3| Holds {
            chain,
            pull: Newtons::new(pull),
            most,
            drags: false,
            force,
        };
        if self.aweigh {
            self.anchor = bow - DVec3::Y * paid;
            // Back on the bed it has to dig in anew.
            self.aweigh = self.anchor.y > self.floor;
            self.dug = 0.0;
            let chain = Hangs { down: Newtons::new(hung), ..Hangs::default() };
            return hold(chain, heavy, Newtons::new(0.0), DVec3::Y * -hung);
        }
        let to = bow - self.anchor;
        let long = to.length();
        let pull = stretches * bar * bar * (long / paid - 1.0).max(0.0);
        let along = det::hypot(to.x, to.z) / long;
        let lifts = Radians::new(det::acos(along.clamp(-1.0, 1.0)));
        let most = self.most(lifts);
        self.parted = pull > self.tackle.parts().value();
        self.aweigh = pull > most.value() + heavy;
        let force = to * (-pull / long) - DVec3::Y * (self.tackle.weighs() * paid);
        let down = Newtons::new(-force.y);
        hold(Hangs { along: Newtons::new(pull * along), down, lies: Meters::new(0.0), lifts }, pull, most, force)
    }
}

#[cfg(test)]
mod tests;
