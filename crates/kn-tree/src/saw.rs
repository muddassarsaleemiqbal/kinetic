//! A log cut up with a chain saw (`world-buildings-vegetation.md` §2.4): how fast the cut goes, and what the log's own weight does to it.
//!
//! A log over two bearers sags. Cut from above, its two sides turn towards each other and close on the saw's bar; cut from below, they
//! turn apart. A log that hangs over its bearer does the opposite. So a sawyer cuts a third of the way in from the side that is
//! pressed and finishes from the side that is stretched.
//!
//! - **The energy** is Norway spruce's, fresh, as Skogforsk measured it on harvesters' chains (*Arbetsrapport* 918, 2016: 17 kJ to a cut
//!   of 600 cm²). Otto and Parmigiani's 88 N on a cutter 0.36 mm deep (*BioResources* 10(4), 2015) is 243 kJ/m² in drier Douglas fir.
//!   Other woods take theirs by their density.
//! - **The kerf's turn** is that of a strip with a crack in its edge under a moment (H. Tada, P. C. Paris and G. R. Irwin, *The Stress
//!   Analysis of Cracks Handbook*), its wood softer across the grain than along it (G. C. Sih, Paris and Irwin 1965, with Sitka
//!   spruce's ratios from the *Wood Handbook*).

use kn_math::det;
use kn_units::{Meters, MetersPerSecond, NewtonMeters, Newtons, Radians, Seconds, Watts};

use crate::Species;

/// What it takes to saw a square metre through fresh spruce, J, and that spruce's density, kg/m³.
const SPRUCE: (f64, f64) = (283e3, 800.0);
/// How much softer cracked wood is than its stiffness along the grain has it: `√(a₁₁ a₂₂ / 2) √(√(a₂₂/a₁₁) + (2 a₁₂ + a₆₆) / 2 a₁₁)`
/// over `a₂₂`, with `E_R/E_L` 0.078, `G_LR/E_L` 0.064 and `μ_LR` 0.37.
const SOFTER: f64 = 2.35;
/// Strips a log's section is summed in.
const STRIPS: u32 = 32;

/// The side of a log a cut is made from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Side {
    /// From above.
    Over,
    /// From below.
    Under,
}

/// A chain saw.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Saw {
    /// The power at its chain.
    pub power: Watts,
    /// The chain's speed.
    pub speed: MetersPerSecond,
    /// How wide its kerf is, and how thick the bar in it.
    pub kerf: Meters,
    /// The bar's thickness.
    pub bar: Meters,
    /// How far the bar reaches over a log.
    pub reach: Meters,
    /// The friction of an oiled chain between two sides of green wood that grip it.
    pub friction: f64,
}

impl Saw {
    /// A forester's saw of some 70 cm³ (estimates: 3 kW at the chain, 20 m/s, a kerf of 8 mm round a bar of 4.5 mm).
    pub const FORESTER: Self = Self {
        power: Watts::new(3_000.0),
        speed: MetersPerSecond::new(20.0),
        kerf: Meters::new(0.008),
        bar: Meters::new(0.004_5),
        reach: Meters::new(0.6),
        friction: 0.2,
    };

    /// The grip on its bar that stops its chain.
    #[must_use]
    pub fn stalls(&self) -> Newtons {
        Newtons::new(self.power.value() / (2.0 * self.friction * self.speed.value()))
    }
}

/// A cut in a round log, from above, from below or from both.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Kerf {
    /// The log's wood.
    pub species: Species,
    /// How thick the log is here.
    pub thick: Meters,
    /// How deep the cut is from above, and from below.
    pub over: Meters,
    /// From below.
    pub under: Meters,
}

/// What a saw meets in a step.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bite {
    /// How far the kerf's mouth has closed on the bar, below 0 where it has opened.
    pub closed: Meters,
    /// How hard the two sides grip the bar.
    pub grip: Newtons,
    /// How fast the chain goes in, 0 where it is stuck.
    pub rate: MetersPerSecond,
}

impl Kerf {
    /// No cut yet in a log `thick` through.
    #[must_use]
    pub const fn new(species: Species, thick: Meters) -> Self {
        Self { species, thick, over: Meters::new(0.0), under: Meters::new(0.0) }
    }

    /// How wide the log is `up` over its underside, m.
    pub(crate) fn wide(&self, up: f64) -> f64 {
        let thick = self.thick.value();
        2.0 * det::sqrt(det::max(up * (thick - up), 0.0))
    }

    /// How much wood is left between the cuts.
    #[must_use]
    pub fn left(&self) -> Meters {
        Meters::new(det::max(self.thick.value() - self.over.value() - self.under.value(), 0.0))
    }

    /// The mean width of what is left, m, and the moment it bears before it breaks: its section's modulus, worked out in strips, by
    /// its wood's strength.
    fn section(&self) -> (f64, f64) {
        let (low, left) = (self.under.value(), self.left().value());
        let strip = left / f64::from(STRIPS);
        let sum = |of: &dyn Fn(f64, f64) -> f64| {
            (0..STRIPS).map(|n| (f64::from(n) + 0.5) * strip).map(|y| of(y, self.wide(low + y)) * strip).sum::<f64>()
        };
        let area = sum(&|_, b| b);
        if area <= 0.0 {
            return (0.0, 0.0);
        }
        let middle = sum(&|y, b| y * b) / area;
        let second = sum(&|y, b| (y - middle) * (y - middle) * b);
        (area / left, second / det::max(middle, left - middle) * self.species.wood().strength.value())
    }

    /// The most it bears before what is left breaks.
    #[must_use]
    pub fn holds(&self) -> NewtonMeters {
        NewtonMeters::new(self.section().1)
    }

    /// How far a moment turns the cut's two sides against each other, more than a whole log's.
    #[must_use]
    pub fn turns(&self, moment: NewtonMeters) -> Radians {
        let (wide, _) = self.section();
        let (thick, left) = (self.thick.value(), self.left().value());
        if wide <= 0.0 {
            return Radians::new(0.0);
        }
        let share = 1.0 - left / thick;
        let shape = 5.93 + share * (-19.69 + share * (37.14 + share * (-35.84 + share * 13.12)));
        // `4 σ S(α) / E'` with `σ = 6 M / b W²` and `S = (α / (1 − α))² · shape`: over what is left it is `24 M α² shape / E' b h²`.
        let stiff = self.species.wood().stiffness.value() / SOFTER;
        Radians::new(24.0 * moment.value() * share * share * shape / (stiff * wide * left * left))
    }

    /// What `saw` meets cutting from `side`, under a moment that is above 0 where the log sags.
    #[must_use]
    pub fn bite(&self, saw: &Saw, side: Side, moment: NewtonMeters) -> Bite {
        // Towards the side that is cut, the moment that closes it.
        let (deep, closes) = match side {
            Side::Over => (self.over.value(), moment.value()),
            Side::Under => (self.under.value(), -moment.value()),
        };
        let left = self.left().value();
        // The bar lies at the bottom of its cut; the kerf closes most at its mouth, where the log's skin meets the bar's back.
        let lever = det::max(deep, 0.0) + 0.5 * left;
        let closed = self.turns(NewtonMeters::new(closes)).value() * lever;
        let room = saw.kerf.value() - saw.bar.value();
        // Past the room the bar holds the two sides apart, and takes what of the moment the wood would have turned on under.
        let grip = if closed > room { closes * (1.0 - room / closed) / lever } else { 0.0 };
        let spent = 2.0 * saw.friction * grip * saw.speed.value();
        let at = match side {
            Side::Over => self.thick.value() - deep,
            Side::Under => deep,
        };
        // A bar shorter than the log is wide never gets through; its nose is a few centimetres round where it goes in.
        let wide = det::clamp(self.wide(at), 0.2 * self.thick.value(), saw.reach.value());
        let (energy, spruce) = SPRUCE;
        let each = energy * self.species.wood().density.value() / spruce;
        let rate = det::max(saw.power.value() - spent, 0.0) / (each * wide);
        Bite { closed: Meters::new(closed), grip: Newtons::new(grip), rate: MetersPerSecond::new(rate) }
    }

    /// `saw` cuts from `side` for `dt`; what it met.
    pub fn cuts(&mut self, saw: &Saw, side: Side, moment: NewtonMeters, dt: Seconds) -> Bite {
        let bite = self.bite(saw, side, moment);
        let goes = Meters::new(det::min((bite.rate * dt).value(), self.left().value()));
        match side {
            Side::Over => self.over += goes,
            Side::Under => self.under += goes,
        }
        bite
    }

    /// Whether what is left breaks under `moment`.
    #[must_use]
    pub fn breaks(&self, moment: NewtonMeters) -> bool {
        moment.value().abs() >= self.holds().value()
    }
}

#[cfg(test)]
mod tests;
