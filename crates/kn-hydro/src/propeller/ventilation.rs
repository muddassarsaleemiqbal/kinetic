//! Ventilation: when a screw's disc breaks the surface it draws air down and grips only the water. The share of the
//! disc under the surface, a circular segment `R² acos(−h/R) + h √(R² − h²)` over `π R²` with the shaft `h` deep,
//! scales its thrust and torque. The further drawdown of air below the surface as the blades suck it in is not taken.

use kn_math::det;
use kn_units::Meters;

/// The share of a disc of `diameter` lying under the surface with its centre `depth` below it.
#[must_use]
pub fn submerged_share(depth: Meters, diameter: Meters) -> f64 {
    let r = 0.5 * diameter.value();
    if r <= 0.0 {
        return 0.0;
    }
    let h = det::clamp(depth.value(), -r, r);
    let area = r * r * det::acos(-h / r) + h * det::sqrt(det::max(r * r - h * h, 0.0));
    det::clamp(area / (core::f64::consts::PI * r * r), 0.0, 1.0)
}
