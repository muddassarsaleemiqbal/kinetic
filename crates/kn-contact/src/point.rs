//! A contact point, as the narrow phase finds it and the solvers keep its impulses.

use kn_math::DVec3;

/// One contact point between two bodies, found at the start of a step and kept to the next for warm starting.
///
/// The anchors move with their bodies, but the normal stays fixed in world axes for the step (Catto, "Solver2D",
/// 2024, as in Box2D v3). A normal held in body a's axes turned with it: a shaft turning ten radians a step swung
/// its normal round, and a contact two metres off read as touching.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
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
    /// The share of `lambda_n` that the substep before it did not carry: 1 where the point was just struck, 0 under a steady load. What a blow
    /// gave is momentum and grows with no substep's length, as a force's impulse does.
    pub blow: f64,
    /// Its mean force over the last step, N, along the normal and the two friction directions, where the step's substeps were not all as the last: a blow that came and
    /// went within them is not in `lambda_n` (`kn-constraint`, `lone/single.rs`). None where the last substep's impulse tells it ([`ContactPoint::force`]).
    pub mean: Mean,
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
    /// The sticking anchor, a material point on each body (a's coordinates, b's coordinates) that
    /// coincided along the contact's tangent plane when the point began to stick (Cundall and Strack, "A discrete
    /// numerical model for granular assemblies", *Géotechnique* 29(1), 1979: the tangential spring of a sticking
    /// contact; persistent anchors as in `docs/research/contact-model.md`).
    pub stick: [DVec3; 2],
    /// Whether `stick` holds: the point stuck (strictly inside its friction cone) at the last step's
    /// end, and has since its anchor was set.
    pub anchored: bool,
}

/// Where between a contact's two anchors both sides' rows act, as the share of the way from a's anchor to b's, for the
/// sides' radii of curvature `round` (`ContactPoint::round`, zero on a flat side). Between two flat sides the share is
/// of the depth alone: each keeps its anchor's place across the normal, where its body touches.
///
/// Equal and opposite impulses at two points must act along one line, or they are a couple (Goldstein, *Classical
/// Mechanics*, 3rd ed., section 1.2, the strong law of action and reaction). A friction impulse at each side's own
/// anchor, the contact's depth apart along the normal, was such a couple: it turned a pair from nothing, and a pair
/// turning together read as slipping (issue #43). Box2D's rows act at one manifold point for both bodies (Catto,
/// Box2D v3, `contact_solver.c`, `b2PrepareContactsTask`). A round side's own anchor is where it rolls (the rolling
/// model, `ContactPoint::round`), and a flat side has none that rolls, so against a flat side the level is the round
/// side's (a share of 1 toward a round b, 0 toward a round a). Two round sides share the depth by their curvatures
/// `1/ρ`, the more curved side's level the nearer (`ρa / (ρa + ρb)`): the midpoint for equal radii, and a small ball on
/// a large drum rolls at its own surface. Two flat sides meet midway along the normal. The normal rows read no part of
/// their points along the normal.
#[must_use]
#[inline]
pub fn shared_point([ra, rb]: [f64; 2]) -> f64 {
    match (ra > 0.0, rb > 0.0) {
        (false, false) => 0.5,
        (false, true) => 1.0,
        (true, false) => 0.0,
        (true, true) => ra / (ra + rb),
    }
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

/// A force along a point's normal and its two friction directions, N, or none told. In 32 bits, and none as a number that is none, because every contact found is copied with
/// it: 32 bytes more a point made finding contacts a fifth slower on a collapsing building (§1611).
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
#[serde(from = "Option<[f64; 3]>", into = "Option<[f64; 3]>")]
pub struct Mean([f32; 3]);

impl Mean {
    /// No force told.
    pub const NONE: Self = Self([f32::NAN; 3]);

    /// The force `of`.
    #[must_use]
    #[expect(clippy::as_conversions, clippy::cast_possible_truncation, reason = "a force to read, to seven figures")]
    pub fn new(of: [f64; 3]) -> Self {
        Self(of.map(|x| x as f32))
    }

    /// The force, if one is told.
    #[must_use]
    pub fn get(self) -> Option<[f64; 3]> {
        let Self(of) = self;
        of.iter().all(|x| !x.is_nan()).then(|| of.map(f64::from))
    }
}

impl From<Option<[f64; 3]>> for Mean {
    fn from(of: Option<[f64; 3]>) -> Self {
        of.map_or(Self::NONE, Self::new)
    }
}

impl From<Mean> for Option<[f64; 3]> {
    fn from(of: Mean) -> Self {
        of.get()
    }
}

impl Default for Mean {
    fn default() -> Self {
        Self::NONE
    }
}

/// As their bits are: none told is none told.
impl PartialEq for Mean {
    fn eq(&self, other: &Self) -> bool {
        self.0.map(f32::to_bits) == other.0.map(f32::to_bits)
    }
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

    /// Its force on body b over the last step, N, in world axes, its impulses being those of a substep of `h` s.
    #[must_use]
    pub fn force(&self, h: f64) -> DVec3 {
        self.mean.get().map_or_else(
            || (self.normal * self.lambda_n + self.friction()) / h,
            |[n, f1, f2]| {
                let [t1, t2] = tangents(self.normal);
                self.normal * n + t1 * f1 + t2 * f2
            },
        )
    }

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

    /// The point with its normal `n`, its kept friction impulses carried onto it ([`Self::carried_to`]).
    #[must_use]
    pub fn turned_to(&self, n: DVec3) -> Self {
        Self { normal: n, lambda_t: self.carry(self.lambda_t, n), ..*self }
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
}
