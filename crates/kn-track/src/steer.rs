//! Skid steering (`tracks.md` §5): a crawler turns by driving its tracks at different speeds, and the turn is resisted
//! by the shoes sliding sideways. The shoe belt's own wrench gives the turning moment, the thrusts and the shift of the
//! instantaneous centre of rotation; these are the closed forms it is checked against (TR-03).

mod closed;
#[cfg(test)]
mod tests;

pub use closed::{icr_shift, pivot_moment, thrusts};
