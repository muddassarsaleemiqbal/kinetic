//! The visible crack: what a member's fatigue damage looks like and does to it.
//!
//! Below a Miner sum of 0.75 a crack is still initiating and cannot be seen. From 0.75 it grows, and faster as it
//! goes, as a fatigue crack does under Paris & Erdogan's law (1963, *J. Basic Eng.* 85(4), 528–534): the design's
//! crack ratio a / a_c = ((D − 0.75) / 0.25)², which takes the section's stiffness down by up to a half and its
//! residual strength by up to 65 % (`damage-wear-structure.md` §5.3). At D = 1 the member separates.

use kn_math::det;

/// The Miner sum at which a crack becomes visible.
pub const VISIBLE: f64 = 0.75;

/// How far the stiffness falls at a full-length crack.
const STIFFNESS_LOSS: f64 = 0.5;

/// How far the residual strength falls at a full-length crack.
const STRENGTH_LOSS: f64 = 0.65;

/// Where a hot-spot's fatigue stands.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Stage {
    /// No visible crack yet; the life left is 1 − D.
    Initiating {
        /// The share of the fatigue life left.
        remaining: f64,
    },
    /// A visible crack.
    Growing {
        /// Its length as a share of the critical length, a / a_c, in [0, 1).
        ratio: f64,
    },
    /// The member has broken through.
    Fractured,
}

impl Stage {
    /// The stage at a Miner sum.
    #[must_use]
    pub fn at(damage: f64) -> Self {
        if damage >= 1.0 {
            Self::Fractured
        } else if damage >= VISIBLE {
            let share = (damage - VISIBLE) / (1.0 - VISIBLE);
            Self::Growing { ratio: share * share }
        } else {
            Self::Initiating { remaining: 1.0 - det::max(damage, 0.0) }
        }
    }

    /// The crack ratio a / a_c: zero before it shows, one once broken.
    #[must_use]
    pub const fn ratio(self) -> f64 {
        match self {
            Self::Initiating { .. } => 0.0,
            Self::Growing { ratio } => ratio,
            Self::Fractured => 1.0,
        }
    }

    /// The share of the section's stiffness and section modulus that remains.
    #[must_use]
    pub const fn stiffness(self) -> f64 {
        match self {
            Self::Fractured => 0.0,
            other => 1.0 - STIFFNESS_LOSS * other.ratio(),
        }
    }

    /// The share of the ultimate strength that remains.
    #[must_use]
    pub const fn strength(self) -> f64 {
        match self {
            Self::Fractured => 0.0,
            other => 1.0 - STRENGTH_LOSS * other.ratio(),
        }
    }
}
