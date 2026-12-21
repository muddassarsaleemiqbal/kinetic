//! The drive and the repulsion, as accelerations.

use kn_math::{DVec3, det};

/// The model's constants.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Params {
    /// The relaxation time of the drive, s.
    pub relaxation: f64,
    /// The repulsive potential's strength `V⁰`, m²/s².
    pub strength: f64,
    /// Its range `σ`, m.
    pub range: f64,
    /// The step time `Δt` the ellipse looks ahead along the other's walk, s.
    pub look_ahead: f64,
    /// The cosine of half the field of view, `cos φ`.
    pub sight: f64,
    /// The weight of someone outside the field of view, `c`.
    pub behind: f64,
    /// The distance past which others are ignored, m.
    pub reach: f64,
}

impl Params {
    /// Helbing & Molnár's values: `τ = 0.5 s`, `V⁰ = 2.1 m²/s²`, `σ = 0.3 m`, `Δt = 2 s`, `2φ = 200°`, `c = 0.5`;
    /// others ignored past 1.5 m (`person-body-balance.md` §5), where the push has fallen below 1 % of its value
    /// at contact.
    pub const HELBING_MOLNAR: Self = Self {
        relaxation: 0.5,
        strength: 2.1,
        range: 0.3,
        look_ahead: 2.0,
        sight: -0.173_648_177_666_930_3,
        behind: 0.5,
        reach: 1.5,
    };
}

/// The drive towards the desired velocity, `(v⁰ e⁰ − v) / τ`.
#[must_use]
pub fn drive(desired: DVec3, velocity: DVec3, params: &Params) -> DVec3 {
    (desired - velocity) / params.relaxation.max(1e-3)
}

/// The push on walker `a` from walker `b`, `r` being `a`'s position less `b`'s on the ground plane, `other` `b`'s
/// velocity and `facing` `a`'s unit walking direction: `−∇V(b)` with `V(b) = V⁰ e^(−b/σ)` and the ellipse's semi-minor
/// axis `2b = √((|r| + |r − v_b Δt e_b|)² − (v_b Δt)²)`, weighted by `c` when `b` is outside `a`'s field of view. Zero
/// past the reach and for two walkers on the same spot.
#[must_use]
pub fn repulsion(r: DVec3, other: DVec3, facing: DVec3, params: &Params) -> DVec3 {
    let r = DVec3::new(r.x, 0.0, r.z);
    let d = r.length();
    if !(d > 1e-9 && d < params.reach) {
        return DVec3::ZERO;
    }
    let speed = det::hypot(other.x, other.z);
    let step = speed * params.look_ahead;
    let ahead = if speed > 1e-9 { DVec3::new(other.x, 0.0, other.z) / speed } else { DVec3::ZERO };
    let y = r - ahead * step;
    let dy = y.length();
    let sum = d + dy;
    let b = 0.5 * det::sqrt((sum * sum - step * step).max(0.0));
    let unit_y = if dy > 1e-9 { y / dy } else { r / d };
    let grad = if b > 1e-9 { (r / d + unit_y) * (sum / (4.0 * b)) } else { r / d };
    let push = grad * (params.strength / params.range * det::exp(-b / params.range));
    // `b` lies in the direction opposite the push; inside the field of view if `e · (−f) ≥ |f| cos φ`.
    let towards = -push;
    let seen = facing.dot(towards) >= towards.length() * params.sight;
    if seen { push } else { push * params.behind }
}
