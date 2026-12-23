//! The level of detail's monster scenes (`docs/design/lod.md` §5; plan 1.41). Built so far:
//!
//! - **L1** ([`LivingTown`]): a thousand cars on a town's streets and ten thousand on the roads beyond, each as whole
//!   or as simple as the player's drive through them makes it.
//! - **L2** ([`monster::RoadTrain`]): scene I's 100,080-part road train approached from 4 km, boarded, edited, broken
//!   and left again.
//! - **L3** ([`Yard`]): a construction site of fifty working machines, its parked cranes' joints locked, a foreman
//!   putting a gauge on one after another.
//! - **L5** ([`Everything`]): L1's town, L2's train, L4's grid and a stream of cars that come and go, under one player
//!   and one budget of work.
//! - The lab's **bench 1** ([`FarAndBack`]): a car simplified as the player flies 3 km off and whole again as they come
//!   back, against its twin that never is.
//! - **L4** ([`GridTown`]): a 5,000-bus town grid whose streets are reduced to exact equivalents while nobody is near,
//!   with a hundred vehicles on it, woken by lightning.
//!
//! And the whole machine the mechanical and subsystem cases run on (`lod-mechanical.md` §9, `lod-systems.md` §6; plans
//! 1.38, 1.40): a four-wheel-drive car on double wishbones ([`Car`]), driven as itself and as its reduced tree
//! ([`kn_lod_mech::ReducedTree`]) over the same road, and set down from the statistical world ([`Standing`]); and that
//! world with trains, ships and aircraft in it as well ([`abroad()`]).

mod abroad;
pub mod bench;
pub(crate) mod car;
mod ev;
mod everything;
mod genset;
mod living;
pub mod monster;
pub(crate) mod power;
mod storm;
mod street;
mod town;
mod traffic;
mod twin;
mod yard;

pub use abroad::{abroad, weathered};
pub use car::{Car, Waves};
pub use everything::{Everything, EverythingReading, EverythingSize};
pub use living::{Jump, LivingMap, LivingReading, LivingSize, LivingTown, Player};
pub use power::{Power, run_up};
pub use town::{Arc, BreakerView, GridTown, Post, PostKind, StreetView, Tiers, TownReading, TownSize};
pub use traffic::{Hills, Standing};
pub use twin::{CarState, FarAndBack, Tail};
pub use yard::{Lies, Stands, Yard, YardMeasure, YardPart, YardReading, YardSize, measure as measure_yard};

use kn_math::DVec3;

use crate::save::{RoundTrip, Whole, go_on};

/// The level-of-detail scenes built here.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LodKind {
    /// L1: the living town.
    Living,
    /// L2: the 100,080-part vehicle approached, boarded and edited.
    Monster,
    /// L3: fifty machines at work on a site.
    Site,
    /// L4: the town's grid woken by faults.
    Grid,
    /// L5: all of them at once.
    Everything,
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
    pub const ALL: [Self; 5] = [Self::Living, Self::Monster, Self::Site, Self::Grid, Self::Everything];

    /// Its short name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Living => "L1-town",
            Self::Monster => "L2-monster",
            Self::Site => "L3-site",
            Self::Grid => "L4-wake",
            Self::Everything => "L5-everything",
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
            Self::Living => LodBudget { lod: 0.45, total: (5.8, 10.5), scaled: [10.5, 19.5, 38.0], ratio: 7.2 },
            Self::Monster => LodBudget { lod: 0.35, total: (7.2, 14.5), scaled: [14.0, 28.0, 55.0], ratio: 8.2 },
            Self::Site => LodBudget { lod: 0.40, total: (6.5, 11.5), scaled: [12.8, 25.5, 50.0], ratio: 8.1 },
            Self::Grid => LodBudget { lod: 0.25, total: (2.8, 8.5), scaled: [5.6, 11.2, 22.5], ratio: 8.2 },
            Self::Everything => LodBudget { lod: 0.65, total: (8.0, 12.0), scaled: [15.8, 31.5, 62.0], ratio: 8.0 },
        }
    }
}

/// [`crate::save::go_on`] for `kind` at `scale`: saved after `before` frames and run `after` more; `None` for a scene
/// that cannot be built.
#[must_use]
pub fn round_trip(kind: LodKind, scale: u32, before: u32, after: u32) -> Option<Result<RoundTrip, String>> {
    let r = match kind {
        LodKind::Living => go_on(LivingTown::whole(scale)?, LivingTown::whole(scale)?, before, after),
        LodKind::Monster => go_on(monster::RoadTrain::whole(scale)?, monster::RoadTrain::whole(scale)?, before, after),
        LodKind::Site => go_on(Yard::whole(scale)?, Yard::whole(scale)?, before, after),
        LodKind::Grid => go_on(GridTown::whole(scale)?, GridTown::whole(scale)?, before, after),
        LodKind::Everything => go_on(Everything::whole(scale)?, Everything::whole(scale)?, before, after),
    };
    Some(r.map_err(|e| format!("{}: {e}", kind.name())))
}

/// `kind`'s hash at `scale` after `frames` frames on one thread and on ten.
#[must_use]
pub fn determinism(kind: LodKind, scale: u32, frames: u32) -> [Option<u64>; 2] {
    match kind {
        LodKind::Living => agreement(|| LivingTown::whole(scale), frames),
        LodKind::Monster => agreement(|| monster::RoadTrain::whole(scale), frames),
        LodKind::Site => agreement(|| Yard::whole(scale), frames),
        LodKind::Grid => agreement(|| GridTown::whole(scale), frames),
        LodKind::Everything => agreement(|| Everything::whole(scale), frames),
    }
}

/// The hash of what `build` makes after `frames` frames on one thread and on ten.
#[must_use]
pub fn agreement<S: Whole>(build: impl Fn() -> Option<S> + Sync, frames: u32) -> [Option<u64>; 2] {
    [1, 10].map(|threads| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().ok()?;
        pool.install(|| {
            let mut scene = build()?;
            for _ in 0..frames {
                scene.frame();
            }
            Some(scene.hash())
        })
    })
}

/// A place in whole millimetres.
pub(crate) fn millimetres(p: DVec3) -> [i64; 3] {
    p.to_array().map(whole)
}

/// A length in m as whole millimetres, or none for one no map holds.
pub(crate) fn whole(m: f64) -> i64 {
    let size = i64::try_from(crate::weather::scenario::whole((m * 1e3).abs())).unwrap_or(0);
    if m < 0.0 { -size } else { size }
}

#[cfg(test)]
mod tests;
