//! A rigid placement: a position and an orientation.

use kn_math::{DQuat, DVec3};

/// Where a body is: its origin (its centre of mass) in the world, in metres, and its orientation.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pose {
    /// The position, in metres.
    pub position: DVec3,
    /// The orientation.
    pub rotation: DQuat,
}

impl Default for Pose {
    #[inline]
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Pose {
    /// At the origin, unrotated.
    pub const IDENTITY: Self = Self { position: DVec3::ZERO, rotation: DQuat::IDENTITY };

    /// A pose from a position and an orientation.
    #[must_use]
    #[inline]
    pub const fn new(position: DVec3, rotation: DQuat) -> Self {
        Self { position, rotation }
    }

    /// At `position`, unrotated.
    #[must_use]
    #[inline]
    pub const fn at(position: DVec3) -> Self {
        Self { position, rotation: DQuat::IDENTITY }
    }

    /// `self ∘ other`: `other` given in this pose's frame, expressed in the outer frame.
    #[must_use]
    #[inline]
    pub fn compose(&self, other: &Self) -> Self {
        Self { position: self.position + self.rotation * other.position, rotation: self.rotation * other.rotation }
    }

    /// The inverse placement.
    #[must_use]
    #[inline]
    pub fn inverse(&self) -> Self {
        let r = self.rotation.inverse();
        Self { position: -(r * self.position), rotation: r }
    }

    /// A point given in this frame, in the outer frame.
    #[must_use]
    #[inline]
    pub fn transform_point(&self, p: DVec3) -> DVec3 {
        self.position + self.rotation * p
    }
}
