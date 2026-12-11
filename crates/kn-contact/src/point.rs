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
    /// The normal and friction impulses held as forces through the next substep's free motion by the general
    /// solver (`kn-constraint`, `held.rs`): of its last two substeps' impulses, the smaller if they agree in sign,
    /// else none ([`minmod`]).
    pub held_n: f64,
    /// The friction impulses held so, along the normal's tangents.
    pub held_t: [f64; 2],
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

/// The friction directions of a contact normal: two unit vectors square to it and to each other, the same for the
/// same normal (Duff et al., "Building an orthonormal basis, revisited", *JCGT* 6(1), 2017, as glam's
/// `any_orthonormal_vector`). Every solver and readout takes a point's two friction impulses along these. The basis
/// jumps where the normal's z changes sign, so a kept impulse is carried onto a new normal as a vector
/// ([`ContactPoint::carried_to`]), never as its two numbers.
#[must_use]
#[inline]
pub fn tangents(n: DVec3) -> [DVec3; 2] {
    let t1 = n.any_orthonormal_vector();
    [t1, n.cross(t1)]
}

impl ContactPoint {
    /// Its friction impulse as a vector in world axes.
    #[must_use]
    pub fn friction(&self) -> DVec3 {
        let ([t1, t2], [f1, f2]) = (tangents(self.normal), self.lambda_t);
        t1 * f1 + t2 * f2
    }

    /// Its friction impulses along the tangents of a new normal `n`: its impulse as a vector, projected onto `n`'s
    /// tangent plane. Kept as two numbers along the old tangents, a normal tilted 30° in the x-y plane whose z
    /// changed sign turned the impulse 60° (the basis's seam, [`tangents`]), and a body at rest was kicked.
    #[must_use]
    pub fn carried_to(&self, n: DVec3) -> [f64; 2] {
        self.carry(self.lambda_t, n)
    }

    /// The point with its normal `n`, its kept and held friction impulses carried onto it ([`Self::carried_to`]).
    #[must_use]
    pub fn turned_to(&self, n: DVec3) -> Self {
        Self { normal: n, lambda_t: self.carry(self.lambda_t, n), held_t: self.carry(self.held_t, n), ..*self }
    }

    /// Friction impulses `[f1, f2]` along this point's tangents, as the same vector along `n`'s.
    fn carry(&self, [f1, f2]: [f64; 2], n: DVec3) -> [f64; 2] {
        if n == self.normal {
            return [f1, f2];
        }
        let [s1, s2] = tangents(self.normal);
        let f = s1 * f1 + s2 * f2;
        let [t1, t2] = tangents(n);
        [f.dot(t1), f.dot(t2)]
    }

    /// Keeps a substep's normal impulse, and holds through the next free motion the [`minmod`] of it and the last.
    pub fn keep_normal(&mut self, lambda: f64) {
        self.held_n = minmod(self.lambda_n, lambda);
        self.lambda_n = lambda;
    }

    /// Keeps a substep's friction impulse along tangent `k`, as [`Self::keep_normal`].
    pub fn keep_friction(&mut self, k: usize, lambda: f64) {
        if let (Some(l), Some(h)) = (self.lambda_t.get_mut(k), self.held_t.get_mut(k)) {
            *h = minmod(*l, lambda);
            *l = lambda;
        }
    }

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

/// Of two impulses, the smaller in magnitude if they agree in sign, else zero: the minmod limiter (Roe, "Characteristic-based
/// schemes for the Euler equations", *Annual Review of Fluid Mechanics* 18, 1986). A contact's impulse held as a force
/// through the next substep's free motion predicts the force it will carry from the last it carried. For a lasting
/// contact the two last impulses agree and the hold is the last's to first order; an impact's impulse is one substep's,
/// and held through the next free motion it moved the bodies as if the impact went on, which the solve after the free
/// motion takes back from the velocities only: a whipping chain's links gained 52 to 543 J a step striking each other.
/// A contact just made or just broken holds nothing, and its warm start acts as an impulse.
#[must_use]
pub fn minmod(a: f64, b: f64) -> f64 {
    if a > 0.0 && b > 0.0 {
        kn_math::det::min(a, b)
    } else if a < 0.0 && b < 0.0 {
        kn_math::det::max(a, b)
    } else {
        0.0
    }
}
