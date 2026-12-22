//! The contact patch's geometry (`tyres.md` §2.2): its half-length and rolling radius from the deflection, and the
//! toroidal crown that places it under camber and spreads its load across the tread. And, at the other end, the arc of the
//! rim its load enters by.

mod crown;
mod geometry;
mod seat;
#[cfg(test)]
mod tests;

pub use crown::{Cambered, Crown, LateralLoad};
pub use geometry::{Construction, half_length, rolling_radius};
pub use seat::{HALF_ARC, seat};
