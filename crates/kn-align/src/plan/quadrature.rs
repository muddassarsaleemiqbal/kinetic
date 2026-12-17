//! `∫₀ˡ (cos θ, sin θ) ds` for a heading quadratic in `s`, by five-point Gauss–Legendre on panels across which the
//! heading turns at most a quarter radian (Abramowitz & Stegun §25.4.29: the rule is exact to degree nine, so on such
//! a panel its error is below round-off).

use libm::{cos, sin, sqrt};

/// The most heading a panel may turn.
const TURN: f64 = 0.25;
/// No alignment piece turns this much; it bounds the loop.
const MOST: f64 = 4096.0;

/// The five nodes on `[−1, 1]` and their weights (Abramowitz & Stegun table 25.4).
fn rule() -> [(f64, f64); 5] {
    let inner = sqrt(5.0 - 2.0 * sqrt(10.0 / 7.0)) / 3.0;
    let outer = sqrt(5.0 + 2.0 * sqrt(10.0 / 7.0)) / 3.0;
    let w_inner = (322.0 + 13.0 * sqrt(70.0)) / 900.0;
    let w_outer = (322.0 - 13.0 * sqrt(70.0)) / 900.0;
    [(-outer, w_outer), (-inner, w_inner), (0.0, 128.0 / 225.0), (inner, w_inner), (outer, w_outer)]
}

/// The plan displacement over length `length` of a curve starting at heading `heading`, curvature `curvature` and
/// curvature rate `rate`: `(∫ cos θ, ∫ sin θ)`.
#[must_use]
pub fn displacement(length: f64, heading: f64, curvature: f64, rate: f64) -> (f64, f64) {
    if length.is_nan() || length <= 0.0 {
        return (0.0, 0.0);
    }
    let reach = curvature.abs().max((curvature + rate * length).abs()) * length;
    let panels = (reach / TURN).ceil().clamp(1.0, MOST);
    let h = length / panels;
    let nodes = rule();
    let (mut x, mut z) = (0.0, 0.0);
    let mut i = 0.0;
    while i < panels {
        let mid = (i + 0.5) * h;
        for (node, weight) in nodes {
            let s = mid + node * h / 2.0;
            let theta = heading + curvature * s + rate * s * s / 2.0;
            x += weight * cos(theta);
            z += weight * sin(theta);
        }
        i += 1.0;
    }
    (x * h / 2.0, z * h / 2.0)
}
