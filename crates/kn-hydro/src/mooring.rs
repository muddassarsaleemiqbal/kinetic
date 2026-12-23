//! A boat at anchor (`docs/catalogue/marine.md`, `anchor`): a chain hanging from her bow to the seabed, and what lies at its end.
//!
//! - **The chain** is a catenary, its waves and its own motion left out. Of `L` paid out the last of it lies on the bed as long as the pull is less than what lifts
//!   it, and what lies there takes its friction off the pull before the anchor feels any: that is why chain is let go by the length and not only by its strength.
//!   Drawn taut it stretches (DNV-OS-E301: `EA` 85.4 GPa·d² for studless chain).
//! - **The anchor** holds so many times its weight, by its kind and the bed, once it has dug itself in over ten lengths of its flukes (R. J. Taylor and P. J. Valent, *Design guide for
//!   drag embedment anchors*, Naval Civil Engineering Laboratory TN-1688, 1984: flukes that swing, as a Danforth's, 11 in sand and 8 in mud, a stockless one's 4 and 4.3). A shank lifted 5° off the
//!   bed loses a quarter of that and 15° half (the seaman's rule): `1 / (1 + θ / 15°)` is both.
//! - Pulled harder it drags, by as much as leaves it holding; lifted out, it has to dig itself in again.
//! - **Weighed**, it comes out of the bed for a share of what it was pulled in with: a quarter in sand, and most of it in mud, which sucks at it (Vryhof, *Anchor manual 2000*:
//!   20 to 30 % in hard soil, 80 to 90 % in very soft clay). Then it hangs on its chain till there is chain enough for it to lie again.
//! - **The snubber** is a length of nylon that takes the pull off a loop of the chain. A chain drawn taut gives a few centimetres, so a boat that a sea throws back brings up all at once, `v √(m EA/L)`;
//!   nylon gives metres.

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
/// The fastest an anchor is dragged, and how fast one sinks, m/s (estimates).
const FASTEST: f64 = 4.0;
const SINKS: f64 = 3.0;
/// The strain that nylon's parabola meets its strength at (as `kn-couple-air-water`'s mooring lines).
pub(crate) const REACH: f64 = 0.282_842_71;

mod hangs;

pub use hangs::{Hangs, hangs};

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

    /// How much of what pulled an anchor in it takes to break it out.
    const fn keeps(self) -> f64 {
        match self {
            Self::Sand => 0.25,
            Self::Mud => 0.85,
            Self::Rock => 0.0,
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

/// A length of nylon from the bow to a hook on the chain, which takes the pull off a slack loop of it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Snubber {
    /// Its length unstretched.
    pub length: Meters,
    /// What it parts at.
    pub parts: Newtons,
    /// How much chain hangs slack beside it: stretched past that, the chain is taut again.
    pub slack: Meters,
}

impl Snubber {
    /// How much it gives with `pull` N on the line, and what of that it carries itself.
    fn gives(&self, pull: f64) -> (f64, f64) {
        let (whole, parts) = (self.length.value() * REACH, self.parts.value());
        let stretched = whole * det::sqrt(pull.max(0.0) / parts);
        let slack = self.slack.value();
        if stretched <= slack { (stretched, pull) } else { (slack, parts * (slack / whole) * (slack / whole)) }
    }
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
    /// What takes the pull at the bow, if not the chain itself.
    pub snubber: Option<Snubber>,
    /// How far it has dug its way in since it last broke out, m, and how far it has dragged in all.
    dug: f64,
    dragged: f64,
    /// The hardest it has been pulled since it dug in, N, and the bed's height.
    set: f64,
    floor: f64,
    /// Whether it is off the bed.
    aweigh: bool,
    parted: bool,
    /// Whether it is caught under something that does not give.
    pub fouled: bool,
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

impl Mooring {
    /// An anchor let go at `at` on `bed` with `paid` of chain.
    #[must_use]
    pub const fn drop(tackle: Tackle, paid: Meters, (bed, at): (Seabed, DVec3)) -> Self {
        Self {
            tackle,
            paid,
            bed,
            anchor: at,
            snubber: None,
            dug: 0.0,
            dragged: 0.0,
            set: 0.0,
            floor: at.y,
            aweigh: false,
            parted: false,
            fouled: false,
        }
    }

    /// The same dug in as deep as it goes, as after going astern on it.
    #[must_use]
    pub fn dug_in(self) -> Self {
        let (_, mass) = self.tackle.anchor;
        let dug = DIGS * FLUKE * det::pow(mass.value(), 1.0 / 3.0);
        let set = Self { dug, ..self };
        Self { set: set.most(Radians::new(0.0)).value(), ..set }
    }

    /// Whether its anchor is off the bed.
    #[must_use]
    pub const fn aweigh(&self) -> bool {
        self.aweigh
    }

    /// What it takes straight up to break its anchor out as it lies: its own weight in the water and the bed's hold on it.
    #[must_use]
    pub fn breaks_out(&self) -> Newtons {
        let (_, mass) = self.tackle.anchor;
        if self.fouled {
            return Newtons::new(f64::MAX);
        }
        Newtons::new(mass.value() * SUNK * GRAVITY + self.bed.keeps() * self.set)
    }

    /// The weight of its anchor and its chain hanging, N.
    fn hanging(&self) -> f64 {
        let (_, mass) = self.tackle.anchor;
        mass.value() * SUNK * GRAVITY + self.tackle.weighs() * self.paid.value()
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
        let gives = |pull: f64| self.snubber.map_or(0.0, |s| s.gives(pull).0);
        let chain = hangs::eased((weighs, stretches * bar * bar), &gives, self.paid.value(), across, up);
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
        if self.aweigh {
            return self.swing(bow, dt, none);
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
        let all = det::hypot(chain.along.value(), chain.down.value());
        let most = self.most(chain.lifts);
        self.set = self.set.max(pull.min(most.value()));
        let lifted = chain.along.value() * det::tan(chain.lifts.value()) > self.breaks_out().value();
        if lifted || slid > 0.0 && chain.lifts.value() > BREAKS {
            (self.dug, self.set, self.aweigh) = (0.0, 0.0, lifted);
        }
        if self.snubber.is_some_and(|s| s.gives(all).1 >= s.parts.value()) {
            self.snubber = None;
        }
        self.parted = all > self.tackle.parts().value();
        Holds {
            chain,
            pull: Newtons::new(pull),
            most,
            drags: slid > 0.02 * dt.value(),
            force: -way * chain.along.value() - DVec3::Y * chain.down.value(),
        }
    }

    /// `dt` with its anchor off the bed: it sinks, and swings under the bow as its chain lets it.
    fn swing(&mut self, bow: DVec3, dt: Seconds, none: Holds) -> Holds {
        let sunk = DVec3::new(self.anchor.x, (self.anchor.y - SINKS * dt.value()).max(self.floor), self.anchor.z);
        let (from, paid) = (sunk - bow, self.paid.value());
        let taut = from.length() > paid;
        self.anchor = if taut { bow + from.normalize_or(DVec3::NEG_Y) * paid } else { sunk };
        self.aweigh = taut || self.anchor.y > self.floor;
        if !taut {
            return none;
        }
        let way = (self.anchor - bow) / paid;
        let down = self.hanging();
        // Never so far aside that it would weigh more than it does.
        let along = down * det::hypot(way.x, way.z) / (-way.y).max(0.3);
        let level = DVec3::new(way.x, 0.0, way.z).normalize_or_zero();
        let chain = Hangs {
            along: Newtons::new(along),
            down: Newtons::new(down),
            lies: Meters::ZERO,
            lifts: Radians::new(det::atan2(-way.y, det::hypot(way.x, way.z))),
        };
        Holds { chain, force: level * along - DVec3::Y * down, ..none }
    }
}

#[cfg(test)]
mod tests;
