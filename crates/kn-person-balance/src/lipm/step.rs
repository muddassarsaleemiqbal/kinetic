//! The ZMP the controller asks for, and where the next foot goes.

use kn_math::{DVec3, det};
use kn_units::Seconds;

use super::SupportPolygon;

/// The ZMP that drives the capture point `ξ` to `ξ_ref`, clamped into the support polygon
/// (`person-body-balance.md` §2.1, after Englsberger, Ott & Albu-Schäffer 2015):
///
/// ```text
/// p_raw = ξ − ξ̇_ref / ω + k_ξ (ξ − ξ_ref),   p* = project(p_raw, S)
/// ```
///
/// With `p* = p_raw`, `ξ̇ = ω (ξ − p) = ξ̇_ref − ω k_ξ (ξ − ξ_ref)`: the error decays at `ω k_ξ`. Returns `p_raw`
/// beside `p*`; their gap is what the ankle cannot do (the hip and the step must).
#[must_use]
pub fn zmp_target(
    xi: DVec3,
    xi_ref: DVec3,
    xi_ref_rate: DVec3,
    omega: f64,
    gain: f64,
    support: &SupportPolygon,
) -> (DVec3, DVec3) {
    let lead = if omega > 0.0 { xi_ref_rate / omega } else { DVec3::ZERO };
    let raw = xi - lead + (xi - xi_ref) * gain;
    let raw = DVec3::new(raw.x, 0.0, raw.z);
    (raw, support.project(raw))
}

/// The periodic gait's capture-point offset `b` at a commanded velocity `v` and step time `T`: in steady walking
/// each footfall lies `−b` short of where the capture point ends its step, `b = −v T / (e^{ωT} − 1)`. It is the
/// exact periodic solution of `ξ̇ = ω (ξ − p)` with footfalls `v T` apart (Englsberger et al. 2015; `docs/decisions.md`
/// §341: §2.1's `−v/ω · (1 − e^{−ωT})⁻¹` does not stay periodic).
#[must_use]
pub fn walk_offset(v: DVec3, omega: f64, step: Seconds) -> DVec3 {
    let t = step.value();
    let e = det::exp(omega * t) - 1.0;
    if e > 0.0 { -v * (t / e) } else { DVec3::ZERO }
}

/// Where a capture step lands (Koolen et al., "Capturability-based analysis and control of legged locomotion,
/// Part 1", *IJRR* 31(9), 2012): the capture point `ξ` carried `remaining` forward about the centre of pressure `p`,
/// `ξ_end = p + (ξ − p) e^{ω t}`, plus the walking offset `b` (zero to stop).
#[must_use]
pub fn capture_step(xi: DVec3, p: DVec3, omega: f64, remaining: Seconds, offset: DVec3) -> DVec3 {
    let grow = det::exp(omega * det::max(remaining.value(), 0.0));
    let end = p + (xi - p) * grow + offset;
    DVec3::new(end.x, 0.0, end.z)
}
