//! Culmann's critical height of a face cut at an angle, and the depth of the tension crack behind it (Culmann,
//! *Die graphische Statik*, 1866; Das, *Principles of Geotechnical Engineering*, 7th ed., 2010, chapters on lateral earth pressure and slope stability).

use kn_units::{Meters, Pascals, PascalsPerMeter, Radians};

/// Water's unit weight, N/m³: 1,000 kg/m³ at standard gravity.
const WATER: f64 = 9_806.65;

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

/// The share of a face's cohesion left it by a crack behind its crest, half as deep as the face is high and full of
/// water: what its critical height falls to, over [`culmann_height`]'s without a crack.
///
/// ```text
/// 2 / (3 + (γ_w / γ) tan²(45° + φ/2))
/// ```
///
/// Rain that runs off the ground runs into the cracks, and the water in one pushes the wedge before it out with
/// `½ γ_w z²` (Hoek and Bray, *Rock Slope Engineering*, 3rd ed., 1981, ch. 7, plane failure with a tension crack). It is that
/// wedge's balance on a vertical face's own plane, at `45° + φ/2`, no cohesion on the crack, whose depth is Terzaghi's (*Theoretical Soil
/// Mechanics*, 1943, §57: at most half the height). A dry crack would leave 2/3, his `2.67 c/γ` for `4 c/γ`. The plane the water makes
/// worst lies a little flatter, which would take a few per cent more.
#[must_use]
pub fn flooded_crack(friction: Radians, unit_weight: PascalsPerMeter) -> f64 {
    let passive = libm::tan(core::f64::consts::FRAC_PI_4 + 0.5 * friction.value());
    2.0 / (3.0 + WATER / unit_weight.value().max(WATER) * passive * passive)
}
