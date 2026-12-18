//! Effective gravity and the up axis it gives.

use kn_math::{DVec3, det};

use crate::lipm::G;

/// The steepest the effective up axis may lean from true vertical, rad: 30° (§2.2).
const STEEPEST: f64 = core::f64::consts::FRAC_PI_6;

/// What the support is doing, read from the support body's solved state.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Support {
    /// Its reference point's place.
    pub origin: DVec3,
    /// Its reference point's linear acceleration.
    pub acceleration: DVec3,
    /// Its angular velocity.
    pub spin: DVec3,
    /// Its angular acceleration.
    pub spin_rate: DVec3,
}

/// The effective gravity on a centre of mass at `x_c` moving at `v_rel` relative to `support`:
/// `g_eff = g − (a_p + α × r + ω × (ω × r) + 2 ω × v_rel)`, `r = x_c − x_p` (§2.2, step 2). `y` is up.
#[must_use]
pub fn effective_gravity(support: &Support, x_c: DVec3, v_rel: DVec3) -> DVec3 {
    let r = x_c - support.origin;
    let w = support.spin;
    let a = support.acceleration + support.spin_rate.cross(r) + w.cross(w.cross(r)) + 2.0 * w.cross(v_rel);
    DVec3::new(0.0, -G, 0.0) - a
}

/// The effective up axis `−g_eff / |g_eff|`, leaned at most 30° from vertical. Straight up when `g_eff` vanishes or
/// points up (a support falling faster than gravity).
#[must_use]
pub fn up_axis(g_eff: DVec3) -> DVec3 {
    let up = -g_eff;
    let len = up.length();
    if len.is_nan() || len <= 0.0 || up.y <= 0.0 {
        return DVec3::Y;
    }
    let u = up / len;
    let horizontal = det::sqrt(u.x * u.x + u.z * u.z);
    let limit = det::sin(STEEPEST);
    if horizontal <= limit {
        return u;
    }
    let side = DVec3::new(u.x, 0.0, u.z) / horizontal;
    side * limit + DVec3::Y * det::cos(STEEPEST)
}

/// Whether boots of friction coefficient `mu` slip under a horizontal acceleration demand `demand` with a normal
/// acceleration `normal` (both m/s²): Coulomb's `|a_h| > μ a_n`.
#[must_use]
pub fn slips(mu: f64, demand: f64, normal: f64) -> bool {
    demand.abs() > mu * det::max(normal, 0.0)
}
