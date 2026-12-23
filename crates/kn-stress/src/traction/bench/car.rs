//! Bench 2, vehicles (`tyres-tracks-rail.md` §8.2; the cases of §5.1): a sedan, a sports coupe, a pickup and a loaded
//! truck, each four of its own tyres under a sprung body ([`Kind`]), driven through eight tests ([`Test`]):
//!
//! - **Lane change** (VH-01, ISO 3888-2): in at speed, foot off, through three coned lanes.
//! - **Skidpad** (VH-02, ISO 4138): round 50 m, ever faster, until it no longer holds the circle.
//! - **Braking** (VH-03): from 100 km/h dry or 80 km/h on wet asphalt, on new or worn treads, with ABS or locked;
//!   or from any speed on any film of water and ice ([`Stop`]).
//! - **Frost** ([`Frost`]): the same stop from 50 km/h at −10 °C, on summer, all-season or winter tyres, on a bare road or on packed snow.
//! - **Park** (VH-05): braked on a 20° slope.
//! - **Ferry**: over a ramp onto a pontoon afloat, and stop on it ([`kn_couple_traction::Decks`]).
//! - **Tow**: at a held speed with a trailer or a caravan on its ball, which a gust sets swinging, with or without something against it ([`Aid`]);
//!   or over speed bumps with its coupling never latched ([`Latch`]).
//! - **A wheel left loose** (`nuts.rs`): its nuts work off and it comes off.
//! - **A rusted spring** (`rusty.rs`): over speed bumps until it breaks and its corner drops.
//! - **A kerb** (`kerb.rs`): struck at a slant with the left wheels, which bends the tie rod; or a stone square across their way, which folds the lower arm.
//! - **A flat** (`holed.rs`): a front tyre is cut at speed and its driver goes on, on a plain tyre or one that runs flat.
//! - **A hard start** (`live.rs`): the clutch dropped at full throttle, on a wet road.
//! - **Fold**: a full stop on a wet road with one of an articulated truck's axles locked.
//! - **Lines**: the same truck with one of its trailer's air lines torn.
//! - **Turn**: an articulated truck round the turning circle it must fit in.
//! - **Free driving**: the pedals and the wheel are whoever's holding the keys.

mod build;
mod corner;
mod course;
mod design;
mod driver;
mod ferry;
mod holed;
mod kerb;
mod lines;
mod live;
mod nuts;
mod run;
mod rusty;
mod semi;
mod steered;
#[cfg(test)]
mod tests;
mod tipping;
mod towed;
mod wild;

pub use course::{Lane, lanes};
pub use design::Kind;
pub use holed::Flat;
pub use kerb::{Bent, Struck};
pub use kn_tyre::season::Season;
pub use lines::{Hoses, TrailerAir};
pub use live::Start;
pub use nuts::Nuts;
pub use run::{Axle, Cars, Frost, Hands, Reading, Stop, Test};
pub use rusty::Springs;
pub use tipping::{Parked, Ram, Seen, Tipped, Tipper};
pub use towed::{Adrift, Aid, Latch, Pulled, Towed};
pub(crate) use wild::wild;
