//! The core stress gate (plan, section 17): the monster scenes, built in code at a scale (1, 2, 4 or 8 times) from
//! a fixed seed, each timed against its budget.
//!
//! - [`Scene`]: a monster scene (A to I of section 17.2, and the ×100 tier's J), stepped and timed by solver: physics, networks and their
//!   coupling ([`Split`]). [`Kind::budget`] gives its budget (section 17.3).
//! - [`Stage`]: a world and the networks coupled to it through their mechanical ports, stepped together.
//! - [`bench`]: a scene measured against its budget, its memory and its hashes (`just stress`).
//! - [`fuzz`]: seeded random cases and their invariants (`just fuzz`).
//! - [`save`]: a scene saved part way through and read back goes on bit for bit (plan 1.06).
//! - [`machines`]: the machines' benches and monster scenes M1 to M5 (plan 1.19), outside the core gate's scenes.
//! - [`traction`]: the traction monster scenes (`tyres-tracks-rail.md` §6, plan 1.14), outside the core gate's scenes.
//! - [`air_water`]: the air-and-water monster scenes AW1 to AW6 (`air-water.md` §5, plan 1.24).
//! - [`damage`]: the damage-and-wear monster scenes DW1 to DW6 (`damage-wear.md` §5, plan 1.29).
//! - [`lod`]: machines swapped for simpler ones and back (`lod-mechanical.md` §9, plan 1.38).
//! - [`person`]: the person monster scenes P1 to P5 (`person.md` §5, plan 1.36).
//! - [`shared`]: G1, the shared normal frame: every system in one world, each against its row (plan 1.41).
//!
//! A layer of its own above the coupling (plan, section 19.2): it uses the physics and networks layers and
//! `kn-couple`, and no Bevy, so the bench, the fuzzer and the game's stress lab share it.

pub mod air_water;
pub mod archipelago;
pub mod bench;
mod composite;
mod couple;
pub mod damage;
pub mod fuzz;
pub mod gate;
mod hash;
pub mod implicit;
pub mod islands;
pub mod lattice;
pub mod lod;
pub mod machines;
pub mod person;
pub mod readings;
pub mod rig;
mod rng;
pub mod save;
mod scene;
mod scenes;
pub mod seen;
pub mod shared;
pub mod soak;
mod stage;
pub mod terrain;
mod tipper;
pub mod traction;
pub mod weather;

pub use composite::{Composite, Part};
pub use couple::{Coupled, Grouped};
pub use hash::Hasher;
pub use rng::Rng;
pub use scene::{Budget, HUNDRED, Info, Kind, Metrics, Per, Scene, build};
pub use scenes::vehicle::scene_lifted as vehicle_lifted;
pub use stage::{Split, Stage};

/// The coupled step, s: 240 a second, the step the networks and the multibody world share
/// (`docs/decisions.md`, entry 4).
pub const DT_COUPLED: f64 = 1.0 / 240.0;

/// The time after `steps` steps of `dt`, s.
#[must_use]
pub fn time_of(steps: u64, dt: f64) -> f64 {
    let hi = u32::try_from(steps >> 32).unwrap_or(0);
    let lo = u32::try_from(steps & 0xffff_ffff).unwrap_or(0);
    (f64::from(hi) * 4_294_967_296.0 + f64::from(lo)) * dt
}
