//! The real-world ranges the core simulates (`kn_limits`, re-exported here), and the check of a whole body against
//! them: every dimension at least the smallest part and, for a moving body, a real material's density.

use kn_units::{KilogramsPerCubicMeter, Meters};

pub use kn_limits::*;

use crate::{Assembly, BodyDesc, BodyKind, MassProperties};

/// Whether `desc` is a body that exists: every dimension at least [`SMALLEST_PART`] and, for a moving body, its
/// density (its material's, or its given mass over its volume) within real materials'.
///
/// # Errors
///
/// The first range it is outside.
pub fn check_body(desc: &BodyDesc) -> Result<(), BodyError> {
    let pose = desc.pose.position.is_finite() && desc.pose.rotation.is_finite();
    if !(pose && desc.velocity.is_finite() && desc.angular_velocity.is_finite()) {
        return Err(BodyError::NotFinite);
    }
    let h = desc.shape.local_half_extents();
    check_size(Meters::new(2.0 * kn_math::det::min(h.x, kn_math::det::min(h.y, h.z))))?;
    if desc.kind == BodyKind::Static {
        return Ok(());
    }
    let mass = desc.mass.unwrap_or_else(|| MassProperties::of(&desc.shape, &desc.material));
    check_density(KilogramsPerCubicMeter::new(mass.mass.value() / desc.shape.volume().value()))
}

/// Whether `made` is several parts that exist, as [`check_body`]: every dimension of each at least [`SMALLEST_PART`],
/// their mass over their volumes within real materials' and their inertia a solid's.
///
/// # Errors
///
/// The first range it is outside.
pub fn check_assembly(made: &Assembly) -> Result<(), BodyError> {
    let i = made.inertia;
    if !(made.centre.is_finite() && [i.x_axis, i.y_axis, i.z_axis].iter().all(|c| c.is_finite())) {
        return Err(BodyError::NotFinite);
    }
    for p in made.parts.list() {
        check_size(Meters::new(2.0 * p.shape.local_half_extents().min_element()))?;
    }
    check_density(KilogramsPerCubicMeter::new(made.mass.value() / made.parts.volume().value()))
}
