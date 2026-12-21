//! A ball joint's rotation as three angles, and the check against its range of motion.

use kn_math::{DMat3, DQuat, det};
use kn_person_body::limits::Range;
use kn_units::Radians;

/// A ball joint's rotation from its rest, in the right limb's frame, as `R = Rz(flexion) · Rx(−abduction) ·
/// Ry(−twist)`: flexion turns the segment forward about the medio-lateral axis, abduction out to the side about the
/// forward axis, and twist (external rotation positive) about the segment's own long axis. This is the convention
/// the ranges of motion are checked in; its middle angle, the abduction, lies within ±90°.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Angles {
    /// About the medio-lateral axis, forward positive.
    pub flexion: Radians,
    /// About the forward axis, outward positive.
    pub abduction: Radians,
    /// About the segment's long axis, external rotation positive.
    pub twist: Radians,
}

impl Angles {
    /// The angles of the rotation matrix `m` (the decomposition of `Rz(γ) Rx(α) Ry(β)`: `α = asin m₂₁`,
    /// `γ = atan2(−m₀₁, m₁₁)`, `β = atan2(−m₂₀, m₂₂)`).
    #[must_use]
    pub fn of_matrix(m: &DMat3) -> Self {
        let alpha = det::asin(det::clamp(m.y_axis.z, -1.0, 1.0));
        let gamma = det::atan2(-m.y_axis.x, m.y_axis.y);
        let beta = det::atan2(-m.x_axis.z, m.z_axis.z);
        Self { flexion: Radians::new(gamma), abduction: Radians::new(-alpha), twist: Radians::new(-beta) }
    }

    /// The angles of the rotation `q`.
    #[must_use]
    pub fn of(q: DQuat) -> Self {
        Self::of_matrix(&DMat3::from_quat(q))
    }

    /// The rotation they stand for.
    #[must_use]
    pub fn rotation(&self) -> DQuat {
        DQuat::from_rotation_z(self.flexion.value())
            * DQuat::from_rotation_x(-self.abduction.value())
            * DQuat::from_rotation_y(-self.twist.value())
    }

    /// Whether every angle lies within `range`, `margin` rad inside its ends.
    #[must_use]
    pub fn within(&self, range: &Range, margin: f64) -> bool {
        let inside = |x: Radians, r: [Radians; 2]| {
            x.value() >= r[0].value() + margin - 1e-12 && x.value() <= r[1].value() - margin + 1e-12
        };
        inside(self.flexion, range.flexion)
            && inside(self.abduction, range.abduction)
            && inside(self.twist, range.twist)
    }

    /// How far outside `range` the angles stand, the largest of the three, rad (0 or less inside).
    #[must_use]
    pub fn excess(&self, range: &Range) -> f64 {
        let over = |x: Radians, r: [Radians; 2]| det::max(r[0].value() - x.value(), x.value() - r[1].value());
        det::max(
            over(self.flexion, range.flexion),
            det::max(over(self.abduction, range.abduction), over(self.twist, range.twist)),
        )
    }
}
