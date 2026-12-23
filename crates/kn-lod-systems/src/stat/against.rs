//! What holds a statistical vehicle back (`lod-systems.md` §3.1), by what it moves through: its wheels' rolling
//! resistance and its drag on a road; a train's bearings and flanges besides; a hull's calm-water resistance; and the
//! drag of the lift that wings carry a weight with.

use kn_units::{Kilograms, Meters, MetersPerSecond, Newtons, SquareMeters};

use super::Stranded;
use super::blows::{Past, over_ground};
use super::ring::{count, index};

/// Standard air at sea level, kg/m³ (ISO 2533).
const SEA_AIR: f64 = 1.225;

/// What holds a vehicle back beside its rolling resistance and its drag area.
#[derive(Clone, Debug, PartialEq, Default)]
pub enum Against {
    /// Nothing more: a road vehicle.
    #[default]
    Road,
    /// A train: its rolling resistance rises by `rising` of its weight for each metre a second (the Davis equation's
    /// speed term: bearings, flanges and track), and its weight lies evenly along its length behind its front, so a
    /// long train feels the mean of the grades under it.
    Track {
        /// The rise, s/m.
        rising: f64,
    },
    /// A hull: its resistance through its water, and the water it carries along with it as it changes speed.
    Water {
        /// Its calm-water resistance.
        hull: HullDrag,
        /// Its added mass in surge.
        carried: Kilograms,
    },
    /// Wings carrying its weight: induced drag `D_i = W² / (q π e b²)`.
    Air {
        /// Oswald's efficiency times the span squared, `e b²`.
        span: SquareMeters,
        /// The slowest it may fly: its driver never asks for less.
        slowest: MetersPerSecond,
    },
}

/// A hull's calm-water resistance at even speeds from rest, compiled from its own particulars.
#[derive(Clone, Debug, PartialEq)]
pub struct HullDrag {
    step: f64,
    force: Vec<f64>,
}

impl HullDrag {
    /// Resistances at speeds `step` apart from rest, at least two. `None` if there are fewer, or the first is not none.
    #[must_use]
    pub fn new(step: MetersPerSecond, force: &[Newtons]) -> Option<Self> {
        let force: Vec<f64> = force.iter().map(|f| f.value()).collect();
        let fits = force.len() >= 2 && step.value() > 0.0 && force.first().is_some_and(|f| *f == 0.0);
        fits.then_some(Self { step: step.value(), force })
    }

    /// The resistance at `speed`: read between its speeds along `v²`, which it nearly follows, and past the last one
    /// rising as `v²` from there.
    #[must_use]
    pub fn at(&self, speed: MetersPerSecond) -> Newtons {
        let v = speed.value().abs();
        let k = index(libm::floor(v / self.step)).unwrap_or(0).min(self.force.len() - 2);
        let (a, b) = (self.step * count(k), self.step * count(k + 1));
        let (fa, fb) = (self.force.get(k).copied().unwrap_or(0.0), self.force.get(k + 1).copied().unwrap_or(0.0));
        let force = if v > b { fb * v * v / (b * b) } else { fa + (fb - fa) * (v * v - a * a) / (b * b - a * a) };
        Newtons::new(if speed.value() < 0.0 { -force } else { force })
    }
}

impl Against {
    /// What a vehicle moves through and is carried by, of what goes `past` it: a hull the current, wings the wind. Nothing carries one on the ground.
    pub(crate) fn carries(&self, past: Past) -> [f64; 2] {
        match self {
            Self::Road | Self::Track { .. } => [0.0; 2],
            Self::Water { .. } => past.current,
            Self::Air { .. } => past.wind,
        }
    }

    /// The wind that its shape meets, once it has turned its nose into what carries it: none more for wings, whose way is through it.
    pub(crate) fn meets(&self, past: Past) -> [f64; 2] {
        if let Self::Air { .. } = self { [0.0; 2] } else { past.wind }
    }

    /// The force against a vehicle's way at speed `v` through what it moves through beside rolling resistance and drag, N, its weight across its way
    /// `weight` N, the dynamic pressure `q`, a hull's resistance `laden` times what it was built with.
    pub(crate) fn more(&self, v: f64, (weight, laden): (f64, f64), q: f64) -> f64 {
        match self {
            Self::Road => 0.0,
            Self::Track { rising } => weight * rising * v,
            Self::Water { hull, .. } => laden * hull.at(MetersPerSecond::new(v)).value(),
            Self::Air { span, .. } => weight * weight / (q.max(1.0) * core::f64::consts::PI * span.value()),
        }
    }

    /// The density of the air its engine breathes and its shape meets in a `medium` it moves through, kg/m³: a hull's is sea-level air.
    pub(crate) fn breathes(&self, medium: f64) -> f64 {
        if let Self::Water { .. } = self { SEA_AIR } else { medium }
    }

    /// The mass that moves with it, kg.
    pub(crate) fn carried(&self) -> f64 {
        if let Self::Water { carried, .. } = self { carried.value() } else { 0.0 }
    }

    /// The length its weight lies along behind where it is, m, of its whole `length`.
    pub(crate) fn along(&self, length: Meters) -> f64 {
        if let Self::Track { .. } = self { length.value() } else { 0.0 }
    }

    /// What becomes of it when its engine stops for `why`.
    pub(crate) const fn stopped(&self, why: Stranded) -> Stranded {
        if let Self::Air { .. } = self { Stranded::Aloft } else { why }
    }

    /// The least acceleration that keeps it at the slowest it may go through air that moves `carries` over a step of `h` from `v` over the ground, m/s².
    pub(crate) fn least(&self, v: f64, carries: [f64; 2], h: f64) -> f64 {
        if let Self::Air { slowest, .. } = self {
            (over_ground(slowest.value(), carries) - v) / h
        } else {
            f64::NEG_INFINITY
        }
    }
}
