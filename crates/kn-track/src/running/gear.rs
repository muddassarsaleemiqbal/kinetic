//! The sprocket and the belt's path over it.
//!
//! - **Pitch radius** of a sprocket of `z` teeth for a chain of pitch `p` (ISO 606:2015; Budynas & Nisbett,
//!   *Shigley's Mechanical Engineering Design*, 10th ed., 2015, §17-5): each link is a chord of the pitch circle
//!   subtending `2π / z`, so `r = p / (2 sin(π / z))`.
//! - **Worn pitch.** Pin and bush wear lengthens every pitch to `p = p₀ (1 + ε)`. A worn chain seats where its longer
//!   chord fits, on a pitch circle `p / (2 sin(π / z))`: it rides out on the teeth by the same fraction `ε` (the same
//!   chord geometry; `docs/decisions.md` §229 takes this factor of one in place of the design's unsourced 1.2).
//! - **Chordal action** (Shigley §17-5): the link leaving the sprocket is a chord, so the belt's speed along its run is
//!   `v = ω r cos φ` with `φ ∈ [−π/z, π/z)` the angle of the seated bushing from the chord's middle, and it varies
//!   between `ω r cos(π/z)` and `ω r` once a tooth.
//! - **Open-belt length** over two wheels of radii `r₁`, `r₂` at centre distance `C` (Shigley eq. 17-1, exact):
//!   `L = 2 √(C² − (r₁ − r₂)²) + r₁ (π + 2β) + r₂ (π − 2β)`, `β = asin((r₁ − r₂) / C)`. Its expansion to second
//!   order is `tracks.md` §3.1's `2C + π (r₁ + r₂) + (r₁ − r₂)² / C`.

use core::f64::consts::PI;

use kn_units::{Meters, MetersPerSecond, Radians, RadiansPerSecond};

/// The pitch radius `p / (2 sin(π / z))`; `None` for fewer than three teeth or a pitch that is not positive.
#[must_use]
pub fn pitch_radius(pitch: Meters, teeth: u32) -> Option<Meters> {
    if teeth < 3 || pitch.value().is_nan() || pitch.value() <= 0.0 {
        return None;
    }
    Some(pitch / (2.0 * libm::sin(PI / f64::from(teeth))))
}

/// The pitch `p₀ (1 + ε)` of a chain worn by `wear = ε` (no shorter than new).
#[must_use]
pub fn worn_pitch(new: Meters, wear: f64) -> Meters {
    new * (1.0 + wear.max(0.0))
}

/// The belt's speed along its run at sprocket angle `angle`: `ω r cos φ`, `φ` the seated bushing's angle from the
/// chord's middle. Zero for fewer than three teeth.
#[must_use]
pub fn chordal_speed(spin: RadiansPerSecond, radius: Meters, angle: Radians, teeth: u32) -> MetersPerSecond {
    if teeth < 3 {
        return MetersPerSecond::new(0.0);
    }
    let tooth = 2.0 * PI / f64::from(teeth);
    let phi = angle.value().rem_euclid(tooth) - tooth / 2.0;
    MetersPerSecond::new(spin.value() * radius.value() * libm::cos(phi))
}

/// The exact length of an open belt over two wheels of radii `first` and `second` at centre distance `centres`;
/// `None` when the wheels overlap or a radius is negative.
#[must_use]
pub fn open_belt_length(first: Meters, second: Meters, centres: Meters) -> Option<Meters> {
    let (r1, r2, c) = (first.value(), second.value(), centres.value());
    let d = r1 - r2;
    if r1 < 0.0 || r2 < 0.0 || c.is_nan() || c <= r1 + r2 {
        return None;
    }
    let beta = libm::asin(d / c);
    let straight = 2.0 * libm::sqrt(c * c - d * d);
    Some(Meters::new(straight + r1 * (PI + 2.0 * beta) + r2 * (PI - 2.0 * beta)))
}
