//! A section's added inertia in roll and how its sway and roll go together, on its Lewis form; and a hull's added mass
//! in surge.
//!
//! **Roll.** On the form's circle `z = M (e^iθ + a₁ e^−iθ + a₃ e^−3iθ)` the stream function of a section turning about
//! the middle of its waterline is `½ |z|²` and of one swaying `Im z`, each up to a constant. As sway is taken
//! ([`super::sectional`]), the water's surface is a wall no water crosses, so both carry on above it oddly in `θ`: as
//! `Σ c_n r^−n sin nθ` over odd `n`. The water's kinetic energy is then `(π/4) ρ Σ n c_n²` a unit length in the half
//! below, and any two motions' added mass `(π/2) ρ Σ n c_n c′_n`. With `A = M² a₁ (1 + a₃)` and `B = M² a₃`,
//!
//! `½ |z|² = A cos 2θ + B cos 4θ + const` gives `c_n = (16/π) (A / (n (n² − 4)) + 4 B / (n (n² − 16)))`,
//!
//! and sway has only `c₁ = M (1 − a₁)` and `c₃ = −M a₃`. A thin plate standing `T` deep, `a₁ = −1`, pushes on its sway
//! `(π/2) ρ T²` at `4 T / (3 π)` down, as the plate of height `2T` in unbounded water does.
//!
//! **Surge.** The hull with its image above the water, as long as the hull and of twice its volume, is taken as a prolate
//! spheroid, which carries `k₁ = α₀ / (2 − α₀)` of the water it displaces,
//! `α₀ = (2 (1 − e²) / e³) (½ ln ((1 + e) / (1 − e)) − e)` at eccentricity `e` (H. Lamb, *Hydrodynamics*, 6th ed., 1932,
//! §114).

use core::f64::consts::PI;

use kn_math::det;

use super::{Section, lewis};

/// The odd terms summed: the last is under 1e-7 of the first.
const TERMS: u32 = 10;

/// The added inertia in roll of `section` a unit length about the middle of its waterline, kg·m, and its coupling with
/// sway, kg: the push to starboard for a unit angular acceleration about the axis pointing ahead, in water of `density`.
pub(super) fn rolling(section: &Section, density: f64) -> (f64, f64) {
    let (b, t) = (section.beam, section.draft);
    if b <= 0.0 || t <= 0.0 {
        return (0.0, 0.0);
    }
    let (a1, a3) = lewis(b / (2.0 * t), section.area / (b * t));
    let m = 0.5 * b / (1.0 + a1 + a3);
    let (a, c) = (m * m * a1 * (1.0 + a3), m * m * a3);
    let term = |n: f64| 16.0 / PI * (a / (n * (n * n - 4.0)) + 4.0 * c / (n * (n * n - 16.0)));
    let roll: f64 = (0..TERMS).map(|k| f64::from(2 * k + 1)).map(|n| n * term(n) * term(n)).sum();
    let both = m * (1.0 - a1) * term(1.0) - 3.0 * m * a3 * term(3.0);
    (0.5 * PI * density * roll, -0.5 * PI * density * both)
}

/// The share of the water it displaces that a hull `length` long displacing `volume` carries in surge.
pub(super) fn surging(length: f64, volume: f64) -> f64 {
    if length <= 0.0 || volume <= 0.0 {
        return 0.0;
    }
    // The spheroid's fineness, its breadth over its length: 2 V = (π/6) L³ f².
    let square = 12.0 * volume / (PI * length * length * length);
    if square >= 1.0 {
        return 0.5;
    }
    let e = det::sqrt(1.0 - square);
    let alpha = 2.0 * square / (e * e * e) * (0.5 * det::ln((1.0 + e) / (1.0 - e)) - e);
    alpha / (2.0 - alpha)
}
