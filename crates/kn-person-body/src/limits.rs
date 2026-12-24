//! Each joint's range of motion and peak torque, and the check of every segment against the real-world ranges.
//!
//! Ranges of motion: Pheasant & Haslegrave, *Bodyspace*, 3rd ed., 2006, and ISO 7250-1's landmarks; peak isometric
//! torques: Winter 2009 and Chaffin, Andersson & Martin, *Occupational Biomechanics*, 4th ed., 2006
//! (`person-body-balance.md` §1.4). The drives that move the joints are clamped to these torques, so the person can
//! never push harder than a person can.

mod check;
mod rom;

pub use check::{LimitError, check};
pub use rom::{Range, Strength, range, strength, strength_of};

#[cfg(test)]
mod tests;
