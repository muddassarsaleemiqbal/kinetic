//! The person's monster scenes P1–P5 (`person.md` §5; plan 1.36): fifteen-segment people (`kn-couple-person`) in one
//! `kn-physics` world with their physiology and the crowd (`kn-person`), each timed against its person budget (§5.2).
//! The person lab (`--lab person`) shows them on its sixth bench.
//!
//! - [`PersonKind`]: the scenes and their budgets.
//! - [`Site`]: a scene's world and everyone in it, stepped at 240 Hz in the design's order.
//! - [`Walker`]: a worker walking a [`Lane`] lap after lap.
//! - [`Rider`]: a worker standing on a moving [`Deck`]: a braking truck bed, a swaying crane walkway, a heaving boat.
//! - [`Cab`]: a vehicle with its seated, belted operator steering it.
//! - [`bench`]: a scene measured, and its hashes on one thread and ten.

pub mod bench;
mod budget;
mod build;
mod cab;
mod deck;
mod lane;
mod site;
mod walker;

pub use budget::{PersonBudget, PersonKind};
pub use cab::Cab;
pub use deck::{Deck, Motion, Rider};
pub use lane::{Lane, LaneKind};
pub use site::{STEPS_PER_FRAME, Site, SiteSplit, Tally};
pub use walker::{SiteError, Walker};
