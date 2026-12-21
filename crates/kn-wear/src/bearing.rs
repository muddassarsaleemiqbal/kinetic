//! Rolling bearings by ISO 281:2007: the basic rating life L₁₀ = (C / P)^p million revolutions, and the modified
//! life L₁₀ₘ = a₁ a_ISO L₁₀ with the life modification factor for radial ball bearings (ISO 281:2007 §9.3, its
//! closed form for κ from 0.1 to 4). Each revolution consumes 1 / L₁₀ₘ of the life, Palmgren–Miner style.
//! Spalling begins at 80 % and the bearing seizes at 100 % (`damage-wear-wear-faults.md` §2.4).

use kn_math::det;
use kn_units::Newtons;

/// The consumed share at which the raceways begin to spall.
const SPALLING: f64 = 0.8;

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

/// A radial ball bearing.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bearing {
    /// The basic dynamic load rating, C.
    pub dynamic: Newtons,
    /// The fatigue load limit, C_u.
    pub fatigue_limit: Newtons,
    /// The share of the modified life consumed so far.
    consumed: f64,
}

/// The life exponent of ball bearings.
const BALL: f64 = 3.0;

/// ISO 281's bounds on a_ISO.
const LEAST_FACTOR: f64 = 0.1;
const MOST_FACTOR: f64 = 50.0;

impl Bearing {
    /// A new radial ball bearing with these ratings.
    #[must_use]
    pub const fn ball(dynamic: Newtons, fatigue_limit: Newtons) -> Self {
        Self { dynamic, fatigue_limit, consumed: 0.0 }
    }

    /// The basic rating life L₁₀ at an equivalent load, in revolutions.
    #[must_use]
    pub fn rating_life(&self, load: Newtons) -> f64 {
        1e6 * det::pow(self.dynamic.value() / load.value(), BALL)
    }

    /// The life modification factor a_ISO for radial ball bearings at viscosity ratio κ and contamination factor
    /// e_c, clamped to [0.1, 50].
    #[must_use]
    pub fn life_factor(&self, load: Newtons, viscosity_ratio: f64, contamination: f64) -> f64 {
        let kappa = det::clamp(viscosity_ratio, 0.1, 4.0);
        let lubrication = if kappa < 0.4 {
            2.5671 - 2.2649 / det::pow(kappa, 0.054_381)
        } else if kappa < 1.0 {
            2.5671 - 1.9987 / det::pow(kappa, 0.190_87)
        } else {
            2.5671 - 1.9987 / det::pow(kappa, 0.071_739)
        };
        let fatigue = det::max(contamination, 0.0) * self.fatigue_limit.value() / load.value();
        let inner = 1.0 - det::pow(det::max(lubrication, 0.0), 0.83) * det::pow(fatigue, 1.0 / 3.0);
        if inner <= 0.0 {
            return MOST_FACTOR;
        }
        det::clamp(0.1 * det::pow(inner, -9.3), LEAST_FACTOR, MOST_FACTOR)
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
