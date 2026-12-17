//! Lithium-ion cells: the NMC, LFP and LTO chemistries' parameters, their ageing, and their thermal runaway.

mod chemistry;
mod runaway;

pub use chemistry::cell;
pub use runaway::{GRAPHITE, Reactants, Reaction};
