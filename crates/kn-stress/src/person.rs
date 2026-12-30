//! The person's monster scenes P1–P5 (`person.md` §5; plan 1.36): fifteen-segment people (`kn-couple-person`) in one
//! `kn-physics` world with their physiology and the crowd (`kn-person`), each timed against its person budget (§5.2).
//! The person lab (`--lab person`) shows them on its sixth bench.
//!
//! - [`PersonKind`]: the scenes and their budgets.
//! - [`Site`]: a scene's world and everyone in it, stepped at 240 Hz in the design's order.
//! - [`Walker`]: a worker walking a [`Lane`] lap after lap.
//! - [`Rider`]: a worker standing on a moving [`Deck`]: a braking truck bed, a swaying crane walkway, a heaving boat.
//! - [`Cab`]: a vehicle with its seated, belted operator steering it.
//! - [`Driver`] and [`Climber`]: a worker sitting down and taking a wheel, and one climbing a ladder (the lab's).
//! - [`Doorman`]: a worker opening and shutting a cab's door by its handle (the lab's).
//! - [`Sloper`]: workers on slopes too steep to walk: sliding down one, scrambling up another.
//! - [`Tools`]: workers with tools in their hands.
//! - [`Athletes`]: people who run, jump and go under a low beam.
//! - [`PersonBench`]: the person lab's benches 1–5, built here so the lab and the forge share them.
//! - [`bench`]: a scene measured, and its hashes on one thread and ten.

mod athletes;
pub mod bench;
mod benches;
mod boots;
mod budget;
mod build;
mod cab;
mod climber;
mod deck;
mod doorman;
mod driver;
mod gale;
mod lane;
mod live;
mod pinned;
mod pusher;
mod rail;
mod seat;
mod shaft;
mod site;
mod slopes;
mod tools;
pub(crate) mod town;
mod tram;
mod walker;

pub use athletes::{Athletes, Creeper, Leaper, Runner};
pub use benches::PersonBench;
pub use boots::{Mire, Print};
pub use budget::{PersonBudget, PersonKind};
pub use cab::Cab;
pub use climber::Climber;
pub use deck::{Deck, Motion, Rider};
pub use doorman::{Doorman, Doorway, Task};
pub use driver::Driver;
pub use gale::Gale;
pub use kn_impact::Catch;
pub use lane::{Lane, LaneKind};
pub use live::{Guarded, Live, Shocked};
pub use pusher::{ICE, Pusher};
pub use shaft::{Cover, Reached, Shafts};
pub use site::{Observer, PLAYED, Party, STEPS_PER_FRAME, Seen, Site, SiteSplit, Tally, round_trip};
pub use slopes::{OnSlope, Slope, Sloper};
pub use tools::{
    Clamping, Doused, Douser, Filled, Filler, Filling, Jacked, Jacking, Jumped, Jumper, Tightened, Tightening,
    ToolPart, Tools, Work,
};
pub use tram::{Tram, TramPart};
pub use walker::{SiteError, Walker};
