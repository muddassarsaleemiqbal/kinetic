//! Rolling bearings by ISO 281:2007: the basic rating life L₁₀ = (C / P)^p million revolutions, and the modified
//! life L₁₀ₘ = a₁ a_ISO L₁₀ with the life modification factor of each kind (ISO 281:2007 §9.3.3, its closed
//! forms for κ from 0.1 to 4). Each revolution consumes 1 / L₁₀ₘ of the life, Palmgren–Miner style.
//! Spalling begins at 80 % and the bearing seizes at 100 % (`damage-wear-wear-faults.md` §2.4), or at once where it is
//! run too hot ([`Bearing::seize`]). Craters burnt in its track start it spalling there and then ([`Bearing::crater`]).
//!
//! The equivalent load P: a deep-groove ball bearing's `0.56 F_r + 1.55 F_a` past `F_a = 0.28 F_r` (Table 3 at a middling axial
//! load), a tapered roller's `0.4 F_r + 1.6 F_a` past 0.37 (Table 7 at a 14° contact), and a slewing ring's
//! `F_a + 0.75 F_r + 2 M / d_m` under the moment that tips what stands on it (Harris, Rumbarger and Butterfield, *Wind
//! Turbine Design Guideline DG03*, NREL/TP-500-42362, 2009, §5).

use kn_math::det;
use kn_units::{Meters, NewtonMeters, Newtons};

/// The consumed share at which the raceways begin to spall.
const SPALLING: f64 = 0.8;

/// How far a bearing whose raceways spall can be rocked, m, with its first spall and with its last
/// (`damage-wear-wear-faults.md` §2.4's 0.1 to 0.6 mm: estimates).
const ROCKS: [f64; 2] = [0.1e-3, 0.6e-3];

/// The deepest crater rolling still smooths over, m: a few times an oil film's thickness (an estimate).
const SMOOTHS: f64 = 5.0e-6;

/// Where a bearing's life stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BearingStage {
    /// Running sound.
    Sound,
    /// Spalling: more friction, heat, play and rumble.
    Spalling,
    /// Seized: its joint locks.
    Seized,
}

/// A bearing's kind: how it takes its load, and how its life falls with it.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Rolling {
    /// A deep-groove ball bearing.
    #[default]
    Ball,
    /// A tapered roller bearing, or a pair of them: a wheel hub's.
    Roller,
    /// A ball slewing ring of this mean diameter: a crane's or an excavator's.
    Slewing(Meters),
}

/// A rolling bearing.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bearing {
    /// Its kind.
    #[serde(default)]
    pub kind: Rolling,
    /// The basic dynamic load rating, C.
    pub dynamic: Newtons,
    /// The fatigue load limit, C_u.
    pub fatigue_limit: Newtons,
    /// The share of the modified life consumed so far.
    consumed: f64,
}

/// The life exponent of ball bearings, and of rollers.
const BALL: f64 = 3.0;
const ROLLER: f64 = 10.0 / 3.0;

/// ISO 281's bounds on a_ISO.
const LEAST_FACTOR: f64 = 0.1;
const MOST_FACTOR: f64 = 50.0;

impl Bearing {
    /// A new radial ball bearing with these ratings.
    #[must_use]
    pub const fn ball(dynamic: Newtons, fatigue_limit: Newtons) -> Self {
        Self { kind: Rolling::Ball, dynamic, fatigue_limit, consumed: 0.0 }
    }

    /// The same bearing of another kind.
    #[must_use]
    pub const fn of(mut self, kind: Rolling) -> Self {
        self.kind = kind;
        self
    }

    /// Fits a new one in its place.
    pub fn renew(&mut self) {
        self.consumed = 0.0;
    }

    /// Ends its life: run so hot that its rings have closed on its balls.
    pub fn seize(&mut self) {
        self.consumed = det::max(self.consumed, 1.0);
    }

    /// Craters `deep` burnt in its track by a current that crossed it. Each has an edge that every roller strikes, so past
    /// what rolling smooths over it spalls from now on.
    pub fn crater(&mut self, deep: Meters) {
        if deep.value() > SMOOTHS {
            self.consumed = det::max(self.consumed, SPALLING);
        }
    }

    /// The dynamic equivalent load of a `radial` and an `axial` force on it and, on a slewing ring, a `moment` that tips it.
    #[must_use]
    pub fn equivalent(&self, radial: Newtons, axial: Newtons, moment: NewtonMeters) -> Newtons {
        let (r, a) = (radial.value().abs(), axial.value().abs());
        let past = |limit: f64, x: f64, y: f64| if a > limit * r { det::max(r, x * r + y * a) } else { r };
        Newtons::new(match self.kind {
            Rolling::Ball => past(0.28, 0.56, 1.55),
            Rolling::Roller => past(0.37, 0.4, 1.6),
            Rolling::Slewing(d) => a + 0.75 * r + 2.0 * moment.value().abs() / det::max(d.value(), 1e-3),
        })
    }

    /// The basic rating life L₁₀ at an equivalent load, in revolutions.
    #[must_use]
    pub fn rating_life(&self, load: Newtons) -> f64 {
        let exponent = if self.kind == Rolling::Roller { ROLLER } else { BALL };
        1e6 * det::pow(self.dynamic.value() / load.value(), exponent)
    }

    /// The life modification factor a_ISO at viscosity ratio κ and contamination factor e_c, clamped to [0.1, 50]: each
    /// kind's own constants (ISO 281:2007 eq. 31 to 42).
    #[must_use]
    pub fn life_factor(&self, load: Newtons, viscosity_ratio: f64, contamination: f64) -> f64 {
        let kappa = det::clamp(viscosity_ratio, 0.1, 4.0);
        // `a − b / κ^c`, in the three bands of κ.
        let (a, b) = match self.kind {
            Rolling::Ball | Rolling::Slewing(_) => (2.5671, [2.2649, 1.9987, 1.9987]),
            Rolling::Roller => (1.5859, [1.3993, 1.2348, 1.2348]),
        };
        let [low, middle, high] = b;
        let lubrication = if kappa < 0.4 {
            a - low / det::pow(kappa, 0.054_381)
        } else if kappa < 1.0 {
            a - middle / det::pow(kappa, 0.190_87)
        } else {
            a - high / det::pow(kappa, 0.071_739)
        };
        let fatigue = det::max(contamination, 0.0) * self.fatigue_limit.value() / load.value();
        // A thrust ball bearing's load counts three times against its limit.
        let (of_film, of_load, power, fatigue) = match self.kind {
            Rolling::Ball => (0.83, 1.0 / 3.0, -9.3, fatigue),
            Rolling::Slewing(_) => (0.83, 1.0 / 3.0, -9.3, fatigue / 3.0),
            Rolling::Roller => (1.0, 0.4, -9.185, fatigue),
        };
        let inner = 1.0 - det::pow(det::max(lubrication, 0.0), of_film) * det::pow(fatigue, of_load);
        if inner <= 0.0 {
            return MOST_FACTOR;
        }
        det::clamp(0.1 * det::pow(inner, power), LEAST_FACTOR, MOST_FACTOR)
    }

    /// The modified rating life L₁₀ₘ at 90 % reliability (a₁ = 1), in revolutions.
    #[must_use]
    pub fn modified_life(&self, load: Newtons, viscosity_ratio: f64, contamination: f64) -> f64 {
        self.life_factor(load, viscosity_ratio, contamination) * self.rating_life(load)
    }

    /// Turns `revolutions` at this load and lubrication, consuming their share of the life.
    pub fn turn(&mut self, revolutions: f64, load: Newtons, viscosity_ratio: f64, contamination: f64) {
        if load.value() > 0.0 {
            self.consumed += revolutions.abs() / self.modified_life(load, viscosity_ratio, contamination);
        }
    }

    /// The share of the life consumed.
    #[must_use]
    pub const fn consumed(&self) -> f64 {
        self.consumed
    }

    /// How far its rings can be rocked across each other, side to side, as a dial gauge reads it: nothing to feel until it
    /// spalls, then more as the pits run together. A seized one is as loose as it was when it stopped.
    #[must_use]
    pub fn play(&self) -> Meters {
        if self.stage() == BearingStage::Sound {
            return Meters::new(0.0);
        }
        let [first, last] = ROCKS;
        let along = (det::min(self.consumed, 1.0) - SPALLING) / (1.0 - SPALLING);
        Meters::new(first + (last - first) * along)
    }

    /// Where its life stands.
    #[must_use]
    pub fn stage(&self) -> BearingStage {
        if self.consumed >= 1.0 {
            BearingStage::Seized
        } else if self.consumed >= SPALLING {
            BearingStage::Spalling
        } else {
            BearingStage::Sound
        }
    }
}
