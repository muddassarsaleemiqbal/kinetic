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
}
