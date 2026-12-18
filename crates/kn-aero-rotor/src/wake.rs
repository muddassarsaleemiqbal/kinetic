//! The induced velocity in axial flight through the vortex ring state, and how deep a rotor sits in it (§4.5).
//!
//! Climb and the windmill brake are momentum theory's (Leishman 2006 §2.10): `v_i / v_h = −x/2 ± √(x²/4 ∓ 1)` with
//! `x = V_c / v_h`, climb positive. Between them, for `−2 < x < 0`, momentum has no solution and the measured mean
//! is the quartic `κ + k₁x + k₂x² + k₃x³ + k₄x⁴` with `k₁…k₄` = −1.125, −1.372, −1.718, −0.655 (Leishman 2006
//! eq. 2.137, Johnson 2013 §3.1.2) and `κ = 1`, the ideal value, since the blade elements carry the non-ideal losses
//! themselves. As published the quartic gives 1.026 at `x = −2`, where the windmill brake gives 1; `k₄` is lowered by
//! 0.026/16 so the two meet (decision §275). That moves the curve by at most 0.09 % at `x = −1` (1.814 against
//! 1.816) and puts ideal autorotation, `x + v_i/v_h = 0`, at `x = −1.772`.

#[cfg(test)]
mod tests;

use kn_math::det;

const K1: f64 = -1.125;
const K2: f64 = -1.372;
const K3: f64 = -1.718;
/// Leishman's `k₄`, lowered so the quartic meets the windmill brake at `x = −2`.
const K4: f64 = -0.655 - (2.0 * -K1 + 4.0 * K2 - 8.0 * K3 + 16.0 * -0.655) / 16.0;

/// The rotor's induced velocity over its hover value `v_h`, in axial flight at `climb` times `v_h` (descent negative).
#[must_use]
pub fn induced(climb: f64) -> f64 {
    let x = climb;
    if x >= 0.0 {
        -0.5 * x + det::sqrt(0.25 * x * x + 1.0)
    } else if x <= -2.0 {
        -0.5 * x - det::sqrt(det::max(0.25 * x * x - 1.0, 0.0))
    } else {
        1.0 + x * (K1 + x * (K2 + x * (K3 + x * K4)))
    }
}

/// How deep the rotor sits in the vortex ring state, 0 to 1, descending at `climb` times `v_h` and moving at
/// `forward` times `v_h`: full at `x = −1` in vertical descent, nothing outside `−1.5 < x < −0.5` (§4.5's core), and
/// gone by a forward speed of half `v_h`, where the wake is blown clear.
#[must_use]
pub fn depth(climb: f64, forward: f64) -> f64 {
    let core = 1.0 - (climb + 1.0).abs() / 0.5;
    smoothstep(core) * (1.0 - smoothstep((forward.abs() - 0.25) / 0.25))
}

/// `3s² − 2s³` on `s` clamped to `[0, 1]`.
fn smoothstep(s: f64) -> f64 {
    let s = det::clamp(s, 0.0, 1.0);
    s * s * (3.0 - 2.0 * s)
}
