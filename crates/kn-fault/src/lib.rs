//! Faults, diagnosis and the workshop (`docs/design/damage-wear-wear-faults.md` §4; plan 1.28).
//!
//! No part keeps a health number. Every fault is read from the part's own physical state (a pad's worn depth, a
//! hose's leak, a contact's resistance) through [`Inspect`], and shows only to the tools that would find it on foot:
//! a [`Tool`] the person holds. [`quick_service`] does the workshop's real operations on everything due (it swaps
//! worn service inserts, drains and refills spent fluids and greases every joint) and lists what is left for repair,
//! never resetting a part's structural damage.

mod brakes;
mod electric;
mod fault;
mod fluids;
mod joints;
mod structure;
mod workshop;

pub use fault::{Fault, Fix, Reading, Tool};
pub use workshop::{Inspect, Report, Service, inspect, quick_service};

#[cfg(test)]
mod tests;
