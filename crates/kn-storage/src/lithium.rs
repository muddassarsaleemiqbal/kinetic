//! Lithium-ion cells: the NMC, LFP and LTO chemistries' parameters, their ageing, and their thermal runaway.

mod ageing;
mod chemistry;
mod runaway;

pub use ageing::{Aged, Ageing, PERIOD, ageing};
pub use chemistry::{cell, stress};
pub use runaway::{Reactants, Reaction, reactions};
