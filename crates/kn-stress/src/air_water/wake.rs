//! What an aircraft feels of the wakes of others ([`kn_atmo::wake::Trail`]): its wings read them through the aero body's field, which is what makes
//! an encounter (`air-water.md` §5.1).

use kn_atmo::wake::VortexSegment;
use kn_math::DVec3;
use kn_units::Seconds;

/// The velocity `segments` induce at `point` at `now`.
#[must_use]
pub fn induced(segments: &[VortexSegment], point: DVec3, now: f64) -> DVec3 {
    segments.iter().map(|s| s.velocity_at(point, Seconds::new(now))).sum()
}
