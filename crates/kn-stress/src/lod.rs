//! The level of detail's monster scenes (`docs/design/lod.md` §5; plan 1.41). Built so far:
//!
//! - **L4** ([`GridTown`]): a 5,000-bus town grid whose streets are reduced to exact equivalents while nobody is near,
//!   with a hundred vehicles on it, woken by lightning.
//!
//! L1, L2, L3 and L5 need the mechanical level of detail (plan 1.38).

pub mod bench;
mod ev;
mod genset;
mod storm;
mod street;
mod town;

pub use town::{GridTown, Tiers, TownReading, TownSize};

use crate::save::{RoundTrip, go_on};

/// The level-of-detail scenes built here.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LodKind {
    /// L4: the town's grid woken by faults.
    Grid,
}

/// A scene's budget (`lod.md` §5.2), ms a 60 fps frame of four steps.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LodBudget {
    /// Reducing and waking, on average.
    pub lod: f64,
    /// The whole simulation, average and worst at ×1.
    pub total: (f64, f64),
    /// The whole simulation's average at ×2, ×4 and ×8, and the most ×8 may be of ×1.
    pub scaled: [f64; 3],
    /// See `scaled`.
    pub ratio: f64,
}

impl LodKind {
    /// Every scene built, in the design's order.
    pub const ALL: [Self; 1] = [Self::Grid];

    /// Its short name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Grid => "L4-wake",
        }
    }

    /// A scene by its short name, its number or its word.
    #[must_use]
    pub fn by_name(name: &str) -> Option<Self> {
        let lower = name.to_ascii_lowercase();
        Self::ALL.into_iter().find(|k| {
            let n = k.name().to_ascii_lowercase();
            n == lower || n.split('-').any(|part| part == lower)
        })
    }

    /// Its budget.
    #[must_use]
    pub const fn budget(self) -> LodBudget {
        match self {
            Self::Grid => LodBudget { lod: 0.25, total: (2.8, 8.5), scaled: [5.6, 11.2, 22.5], ratio: 8.2 },
        }
    }

    /// The scene at scale `k`; `None` if a part of it cannot be built.
    #[must_use]
    pub fn build(self, k: u32) -> Option<GridTown> {
        match self {
            Self::Grid => GridTown::new(k, 1, Tiers::Reduced),
        }
    }
}

/// [`crate::save::go_on`] for `kind` at `scale`: saved after `before` frames and run `after` more; `None` for a scene
/// that cannot be built.
#[must_use]
pub fn round_trip(kind: LodKind, scale: u32, before: u32, after: u32) -> Option<Result<RoundTrip, String>> {
    let (a, b) = (kind.build(scale)?, kind.build(scale)?);
    Some(go_on(a, b, before, after).map_err(|e| format!("{}: {e}", kind.name())))
}

#[cfg(test)]
mod tests;
