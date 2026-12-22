//! What holds a tree up: its roots and the soil they hold.
//!
//! - **How much** they hold goes by the stem's weight: 149 N·m for each kilogram of it on drained mineral soils, 112 on
//!   waterlogged (gleyed) ones, 128 on peaty mineral soils and 168 on deep peat, and 19 more with roots deeper than 0.8 m (B. C.
//!   Nicoll, B. A. Gardiner, B. Rayner and A. J. Peace, "Anchorage of coniferous trees in relation to species, soil type, and
//!   rooting depth", *Can. J. For. Res.* 36, 2006, some 2,000 Sitka spruces pulled over; T. Lundström, M. J. Jonsson and
//!   M. Kalberer, *Plant and Soil* 300, 2007, found 157 for Norway spruce). Drained ground that is soaked is taken to go from the first
//!   towards the second. Broadleaves are held as conifers are, for want of as many pulled.
//! - **How far they turn** to it: `11.9° (D² H)^−0.53` (Lundström and others), past 29° only on trees smaller than any they
//!   pulled, where it is held.
//! - **On the way:** `M = M_a 2 x / (1 + x²)` over the share `x` of that turn, which peaks at 1 and lets go past it. The
//!   work it takes to turn a tree out so is theirs, `20.4 (D² H)^0.79` kJ, within a third. Let back, the roots spring back by their
//!   first stiffness and keep the rest: a tree blown half over stands crooked.

use kn_math::det;
use kn_units::{Meters, NewtonMeters, NewtonMetersPerRadian, Radians};

use crate::Stem;

/// What a tree stands in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Bed {
    /// Sand, gravel, loam and clay, which hold less when they are soaked.
    Mineral,
    /// Mineral soil under a layer of peat.
    Peaty,
    /// Peat right through.
    Peat,
}

/// The moment held for each kilogram of stem, N·m: drained and waterlogged mineral soil, peaty soil and peat; and what
/// roots deeper than [`DEEP`] add.
const DRAINED: f64 = 148.9;
const SOAKED: f64 = 112.1;
const PEATY: f64 = 128.0;
const PEAT: f64 = 167.8;
const DEEPER: f64 = 19.2;
/// Deep roots, m.
const DEEP: f64 = 0.8;
/// The turn to the most they hold for `D² H` of 1 m³, rad, its power, and the most of it.
const TURN: f64 = 0.207_7;
const POWER: f64 = -0.530;
const FURTHEST: f64 = 0.51;
/// Halvings of the search for how far the roots give.
const HALVINGS: u32 = 48;

/// A tree's roots.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Roots {
    /// The most they hold.
    pub most: NewtonMeters,
    /// How far they have turned when they hold it.
    pub turn: Radians,
    /// How far they have been pulled through for good, rad.
    given: f64,
}

impl Roots {
    /// The roots of the tree on `stem`, `deep` in `bed`, `soaked` of its pores' room past drained taken up by water.
    #[must_use]
    pub fn new(stem: &Stem, bed: Bed, deep: Meters, soaked: f64) -> Self {
        let each = match bed {
            Bed::Mineral => DRAINED + (SOAKED - DRAINED) * det::clamp(soaked, 0.0, 1.0),
            Bed::Peaty => PEATY,
            Bed::Peat => PEAT,
        };
        let each = each + if deep.value() > DEEP { DEEPER } else { 0.0 };
        let size = stem.breast().value() * stem.breast().value() * stem.height.value();
        Self {
            most: NewtonMeters::new(each * stem.above(Meters::new(0.0)).value()),
            turn: Radians::new(det::min(TURN * det::pow(size, POWER), FURTHEST)),
            given: 0.0,
        }
    }

    /// How stiffly they answer at first, and spring back.
    #[must_use]
    pub fn stiffness(&self) -> NewtonMetersPerRadian {
        NewtonMetersPerRadian::new(2.0 * self.most.value() / self.turn.value())
    }

    /// The share of their turn at which so much has been given for good: `q = φ_a x³ / (1 + x²)`, the turn less what
    /// springs back.
    fn share(&self, given: f64) -> f64 {
        let q = det::max(given, 0.0) / self.turn.value();
        // `x³ = q (1 + x²)`: its one real root lies between the cube root of `q` and `q` past it.
        let (mut low, mut high) = (0.0, det::pow(q, 1.0 / 3.0) + q);
        for _ in 0..HALVINGS {
            let x = 0.5 * (low + high);
            if x * x * x < q * (1.0 + x * x) { low = x } else { high = x }
        }
        0.5 * (low + high)
    }

    /// What they hold now before they give more, with `more` given.
    fn yields(&self, more: f64) -> f64 {
        let x = self.share(self.given + more);
        self.most.value() * 2.0 * x / (1.0 + x * x)
    }

    /// The share of their greatest hold gone through: 1 at their peak, and past it they let go.
    #[must_use]
    pub fn turned(&self) -> f64 {
        self.share(self.given)
    }

    /// How much further they give under `asked`, N·m, that comes through something of `stiffness`, N·m/rad, all told: none while
    /// they hold it.
    fn give(&mut self, asked: f64, stiffness: f64) -> f64 {
        if asked <= self.yields(0.0) {
            return 0.0;
        }
        let (mut low, mut high) = (0.0, asked / stiffness);
        for _ in 0..HALVINGS {
            let more = 0.5 * (low + high);
            if asked - stiffness * more > self.yields(more) { low = more } else { high = more }
        }
        let more = 0.5 * (low + high);
        self.given += more;
        more
    }
}

/// A stem on its roots, leaning.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Anchorage {
    /// Its roots.
    pub roots: Roots,
    /// The stem's stiffness on them.
    pub stem: NewtonMetersPerRadian,
    /// The lean it has been left with, rad, about two level axes.
    pub set: [f64; 2],
}

impl Anchorage {
    /// A stem of `stiffness` on `roots`, upright.
    #[must_use]
    pub const fn new(roots: Roots, stem: NewtonMetersPerRadian) -> Self {
        Self { roots, stem, set: [0.0; 2] }
    }

    /// Both together, one behind the other.
    #[must_use]
    pub fn stiffness(&self) -> NewtonMetersPerRadian {
        let (a, b) = (self.stem.value(), self.roots.stiffness().value());
        NewtonMetersPerRadian::new(a * b / (a + b))
    }

    /// The moment that holds it back at a `lean`, rad about two level axes, N·m about each; what the roots give for that is
    /// given for good.
    pub fn holds(&mut self, lean: [f64; 2]) -> [f64; 2] {
        let k = self.stiffness().value();
        let [x, z] = [k * (lean[0] - self.set[0]), k * (lean[1] - self.set[1])];
        let asked = det::hypot(x, z);
        if asked <= 0.0 {
            return [0.0; 2];
        }
        let given = self.roots.give(asked, k);
        let way = [x / asked, z / asked];
        self.set = [self.set[0] + way[0] * given, self.set[1] + way[1] * given];
        let left = asked - k * given;
        [way[0] * left, way[1] * left]
    }
}

#[cfg(test)]
mod tests;
