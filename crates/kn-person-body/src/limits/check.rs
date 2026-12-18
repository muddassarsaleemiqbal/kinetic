//! Every segment against the real-world ranges (`kn-limits`; `docs/decisions.md` §19): its smallest dimension, its
//! density over its collider's volume, and the mass ratio across each joint.

use kn_limits::{BodyError, check_density, check_size, ratio_allowed};
use kn_math::det;
use kn_units::{KilogramsPerCubicMeter, Meters};

use crate::skeleton::{Joint, Layout, Segment};

/// Why a body falls outside the real-world ranges.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LimitError {
    /// A segment's size or density.
    Segment(Segment, BodyError),
    /// The masses across a joint differ by more than `kn_limits::LARGEST_MASS_RATIO`.
    Ratio(Joint),
}

/// Checks every segment of `layout` and every joint between them.
///
/// # Errors
///
/// The first [`LimitError`] found, in segment then joint order.
pub fn check(layout: &Layout) -> Result<(), LimitError> {
    for s in &layout.segments {
        let half = s.shape.local_half_extents();
        let smallest = 2.0 * det::min(half.x, det::min(half.y, half.z));
        check_size(Meters::new(smallest)).map_err(|e| LimitError::Segment(s.segment, e))?;
        let volume = s.shape.volume().value();
        let density = if volume > 0.0 { s.mass.value() / volume } else { 0.0 };
        check_density(KilogramsPerCubicMeter::new(density)).map_err(|e| LimitError::Segment(s.segment, e))?;
    }
    for j in Joint::ALL {
        let (Some(a), Some(b)) = (layout.segment(j.parent()), layout.segment(j.child())) else {
            return Err(LimitError::Ratio(j));
        };
        if !ratio_allowed(a.mass.value(), b.mass.value()) {
            return Err(LimitError::Ratio(j));
        }
    }
    Ok(())
}
