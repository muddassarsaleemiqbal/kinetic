//! A contact point, as the narrow phase finds it and the solvers keep its impulses.

use kn_math::DVec3;

/// One contact point between two bodies, found at the start of a step and kept to the next for warm starting.
///
/// The anchors move with their bodies, but the normal stays fixed in world axes for the step (Catto, "Solver2D",
/// 2024, as in Box2D v3). A normal held in body a's axes turned with it: a shaft turning ten radians a step swung
/// its normal round, and a contact two metres off read as touching.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ContactPoint {
    /// The anchor on body a, in a's coordinates.
    pub local_a: DVec3,
    /// The anchor on body b, in b's coordinates.
    pub local_b: DVec3,
    /// The world normal, from a to b, as found at the start of the step.
    pub normal: DVec3,
    /// The normal in a's coordinates, as the manifold was found (so a kept manifold can be turned with a).
    pub local_n: DVec3,
    /// The pair's friction coefficient.
    pub friction: f64,
    /// The point's features on each shape (parry's feature ids, told apart by sub-shape), for warm starting.
    pub features: (u32, u32),
    /// The normal impulse, kept for warm starting.
    pub lambda_n: f64,
    /// The two friction impulses, kept for warm starting.
    pub lambda_t: [f64; 2],
    /// Each side's radius of curvature at the point, along the normal (a sphere's or capsule's radius, a cylinder's
    /// on its curved side; zero on a flat face, an edge or a corner), and its centre of curvature in its body's
    /// coordinates (the anchor itself where the radius is zero). A round side's contact is where its surface meets
    /// the normal through that centre, wherever the body has turned: the point found at the step's start rose
    /// `R (1 − cos φ)` as a rolling sphere turned `φ`, the rows read the contact opening, and a 0.25 m sphere rolling
    /// at 3 m/s sank 26 mm into the ground (the round 8 review's risk 1).
    pub round: [f64; 2],
    /// Body a's centre of curvature at the point, in a's coordinates (`local_a` where its radius is zero).
    pub centre_a: DVec3,
    /// Body b's centre of curvature at the point, in b's coordinates (`local_b` where its radius is zero).
    pub centre_b: DVec3,
}

impl ContactPoint {
    /// The points on each side where the contact is now, and their offsets from each body's centre, for bodies at
    /// rotations `ra` and `rb` (world axes): a round side's from its centre of curvature along the normal, a flat
    /// side's its anchor turned with its body.
    #[must_use]
    pub fn arms(&self, ra: kn_math::DQuat, rb: kn_math::DQuat) -> (DVec3, DVec3) {
        let a = if self.round[0] > 0.0 { ra * self.centre_a + self.normal * self.round[0] } else { ra * self.local_a };
        let b = if self.round[1] > 0.0 { rb * self.centre_b - self.normal * self.round[1] } else { rb * self.local_b };
        (a, b)
    }
}
