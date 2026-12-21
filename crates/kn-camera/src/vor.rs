//! The vestibular filter's parts (Grossman, Leigh, Abel, Lanska & Thurston, "Frequency and velocity of rotational
//! head perturbations during locomotion", *Exp. Brain Res.* 70, 1988; Pozzo, Berthoz & Lefort, "Head stabilization
//! during various locomotor tasks in humans", *Exp. Brain Res.* 82, 1990): people hold their gaze steady against
//! the head's own bob and tilt, so the view shows only a little of either.
//!
//! - [`soft_clamp`]: a saturation that never passes its limit and is smooth through zero.
//! - [`HighPass`]: a first-order high pass on an angle, rejecting slow tilt.
//! - [`Tilt`]: a roll and a pitch.

mod filter;

pub use filter::{HighPass, Tilt, soft_clamp};

#[cfg(test)]
mod tests;
