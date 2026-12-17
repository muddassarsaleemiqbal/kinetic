//! The turn row: spin about the patch normal (`tyres.md` §2.4, pre-validation 2026-12-12), so a wheel turned at a
//! standstill meets the tyre's twist and then its bore torque, where slip angle has no meaning.
//!
//! The torsional carcass `(k_t, c_t)` in series with the tread's damper `C_Mφ / V_r`, the same row as along and across
//! with a linear tread:
//!
//! ```text
//! ω_n + R T + b = 0,   R = D + V_r / C_Mφ,   b = −D k_t θ₀,   D = 1 / (h_e k_t + c_t)
//! |T| ≤ (3π / 16) μ F_z a_eq,   a_eq = √(A / π)
//! ```
//!
//! `ω_n` is the rim's spin over the ground about the normal and `θ` the tread's twist from the rim. The bore torque is
//! a uniformly loaded circle's full-slip spin torque on Coulomb friction (Johnson, *Contact Mechanics*, 1985, §8.3;
//! `contact-model.md` §2.1), with `a_eq` the radius of the circle of the patch's area. The tread's spin stiffness is
//! a rectangular brush's, `C_Mφ = C_κ b² / 12`: its longitudinal bristles across the width `b` carry the twist (the
//! lateral bristles' moment cancels along a symmetric patch). It and the torsional carcass's
//! `k_t = (k_cx b² + k_cy (2a)²) / 12`, the two springs spread over the patch, are estimates to verify against
//! measured turn-slip data (`docs/decisions.md` §168).

use kn_units::{Meters, NewtonMeters, Newtons, RadiansPerSecond, Seconds};

use super::{Carcass, CarcassStiffness, zero_order_hold};

/// The bore torque `(3π / 16) μ F_z a_eq` of a patch of area `area` under `load` at friction `mu`.
#[must_use]
pub fn bore_torque(mu: f64, load: Newtons, area: kn_units::SquareMeters) -> NewtonMeters {
    let a_eq = libm::sqrt(area.value().max(0.0) / core::f64::consts::PI);
    NewtonMeters::new(3.0 * core::f64::consts::PI / 16.0 * mu.max(0.0) * load.value().max(0.0) * a_eq)
}

/// One step's turn row: `ω_n + R T + b = 0` with `T` the torque on the wheel about the normal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurnRow {
    /// The compliance `R`, in (rad/s) per N·m.
    pub compliance: f64,
    /// The bias `b`.
    pub bias: RadiansPerSecond,
    /// The bore torque bounding `|T|`.
    pub bound: NewtonMeters,
    /// The effective step `h_e`.
    pub held: Seconds,
}

impl TurnRow {
    /// The row for a step of `step`: the tread's spin stiffness `spin` (`C_Mφ`, N·m² per unit turn slip), the gated
    /// transport speed `speed`, and the bore torque `bound`.
    #[must_use]
    pub fn build(
        carcass: &Carcass,
        stiffness: &CarcassStiffness,
        spin: f64,
        speed: kn_units::MetersPerSecond,
        bound: NewtonMeters,
        step: Seconds,
    ) -> Self {
        let (k, c, v) = (stiffness.torsion, stiffness.torsion_damper, speed.value().abs());
        let tread = if spin > 0.0 { v / spin } else { 0.0 };
        let tau = if tread > 0.0 && k > 0.0 { (c + 1.0 / tread) / k } else { f64::INFINITY };
        let held = zero_order_hold(step, Seconds::new(tau));
        let den = held.value() * k + c;
        let d = if den > 0.0 { 1.0 / den } else { 0.0 };
        Self {
            compliance: d + tread,
            bias: RadiansPerSecond::new(-d * k * carcass.twist.value()),
            bound: bound.abs(),
            held,
        }
    }

    /// The torque for the rim's spin `spin` with no other row coupled, held to the bore torque.
    #[must_use]
    pub fn torque_at(&self, spin: RadiansPerSecond) -> NewtonMeters {
        if self.compliance.is_nan() || self.compliance <= 0.0 {
            return NewtonMeters::new(0.0);
        }
        let t = -(spin.value() + self.bias.value()) / self.compliance;
        NewtonMeters::new(t).clamp(-self.bound, self.bound)
    }

    /// The twist after the step, from the torque `torque` the solver found.
    pub fn finish(&self, carcass: &mut Carcass, stiffness: &CarcassStiffness, torque: NewtonMeters) {
        let (k, c, h) = (stiffness.torsion, stiffness.torsion_damper, self.held.value());
        let den = h * k + c;
        if den > 0.0 {
            carcass.twist = kn_units::Radians::new((c * carcass.twist.value() + h * torque.value()) / den);
        }
        carcass.torque = torque;
    }
}

/// The tread's spin stiffness `C_Mφ = C_κ b² / 12` of a patch `width` wide.
#[must_use]
pub fn spin_stiffness(slip_stiffness: Newtons, width: Meters) -> f64 {
    slip_stiffness.value() * width.value() * width.value() / 12.0
}
