//! Rotor ground effect (§4.6): Cheeseman and Bennett's image-rotor model.
//!
//! Near the ground the induced velocity falls to `v_IGE / v_OGE = 1 − (R / 4z)² / (1 + (V / v_i)²)` (Cheeseman and
//! Bennett, ARC R&M 3021, 1955; Leishman 2006 §5.11), `z` the rotor's height and `V / v_i` its forward speed over its
//! induced velocity; at constant power the thrust rises by the inverse. The model's source is singular at
//! `z/R = 0.25`, which a rotor on a slope or a deck can reach, so below `z/R = 0.5` the ratio is held at its value
//! there: finite and continuous all the way down (decision §275).

#[cfg(test)]
mod tests;

use kn_math::det;

/// The lowest height, as a fraction of the radius, at which the model is read.
pub const LOWEST: f64 = 0.5;

/// The induced velocity in ground effect over that out of it, for a rotor `height` radii above the ground and moving
/// at `forward` times its induced velocity.
#[must_use]
pub fn induced_ratio(height: f64, forward: f64) -> f64 {
    let image = 0.25 / det::max(height, LOWEST);
    1.0 - image * image / (1.0 + forward * forward)
}

/// The thrust in ground effect over that out of it, at the same power.
#[must_use]
pub fn thrust_ratio(height: f64, forward: f64) -> f64 {
    1.0 / induced_ratio(height, forward)
}
