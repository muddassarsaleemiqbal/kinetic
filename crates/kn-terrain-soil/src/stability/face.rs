//! Culmann's critical height of a face cut at an angle, and the depth of the tension crack behind it (Culmann,
//! *Die graphische Statik*, 1866; Das, *Principles of Geotechnical Engineering*, 7th ed., 2010, chapters on lateral earth pressure and slope stability).

use kn_units::{Meters, Pascals, PascalsPerMeter, Radians};

/// The highest a face cut at `face` from the horizontal stands in soil of cohesion `c`, friction angle `φ` and unit
/// weight `γ`, failing on a plane through its toe (Culmann; Das 2010, slope stability, Culmann's method):
///
/// ```text
/// H_c = (4 c / γ) · sin β cos φ / (1 − cos(β − φ))
/// ```
///
/// `None` where the face is no steeper than the friction angle (it stands at any height) or the soil has no weight.
/// For a vertical face it is `(4 c / γ) tan(45° + φ/2)`, twice the tension crack's depth.
#[must_use]
pub fn culmann_height(
    cohesion: Pascals,
    friction: Radians,
    unit_weight: PascalsPerMeter,
    face: Radians,
) -> Option<Meters> {
    let (c, phi, g, beta) = (cohesion.value().max(0.0), friction.value(), unit_weight.value(), face.value());
    if g <= 0.0 || beta <= phi {
        return None;
    }
    // 1 − cos x written as 2 sin²(x/2), which keeps its digits as x nears zero (1 − cos x rounds to zero below
    // x ≈ 1e-8, which would read a face just past φ as standing at any height).
    let half = libm::sin(0.5 * (beta - phi));
    let below = 2.0 * half * half;
    (below > 0.0).then(|| Meters::new(4.0 * c / g * libm::sin(beta) * libm::cos(phi) / below))
}

/// How deep the soil behind a face cracks in tension, where Rankine's active pressure is negative (Das 2010,
/// Rankine's active state): `z_c = (2 c / γ) tan(45° + φ/2)`. Zero for a soil with no weight or no cohesion.
#[must_use]
pub fn tension_crack_depth(cohesion: Pascals, friction: Radians, unit_weight: PascalsPerMeter) -> Meters {
    let (c, g) = (cohesion.value().max(0.0), unit_weight.value());
    if g <= 0.0 {
        return Meters::new(0.0);
    }
    Meters::new(2.0 * c / g * libm::tan(core::f64::consts::FRAC_PI_4 + 0.5 * friction.value()))
}
