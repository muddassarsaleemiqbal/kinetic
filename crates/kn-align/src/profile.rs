//! What runs along a plan: its height and anything stationed on it.
//!
//! The vertical profile is tangent grades joined by parabolic vertical curves, `y(s) = y₀ + g₀ s + r s² / 2` with
//! `r = (g₁ − g₀) / L` on a curve and zero on a tangent (AASHTO, *A Policy on Geometric Design of Highways and
//! Streets*, 7th ed., 2018, §3.4.6; the railway's vertical curve is the same parabola, Hay, *Railroad Engineering*,
//! 2nd ed., 1982, ch. 13). A ramp is linear between its stations, as a cant or superelevation runs off along a
//! transition (AASHTO §3.3.8; EN 13803:2017 §6.4 for railway cant).

mod grade;
mod ramp;
#[cfg(test)]
mod tests;

pub use grade::{Grade, Profile};
pub use ramp::Ramp;
