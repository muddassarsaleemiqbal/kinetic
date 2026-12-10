//! The narrow phase: parry's contact manifolds give each candidate pair's points (the broad phase, `broad.rs`,
//! finds the pairs). Everything is ordered by body index, so the result never depends on timing.

use kn_math::DVec3;
use parry3d_f64::math::Pose as PPose;
use parry3d_f64::query::{ContactManifold, DefaultQueryDispatcher, PersistentQueryDispatcher};
use parry3d_f64::shape::SharedShape;

use rayon::prelude::*;

use super::contact_set::{ContactSet, Found};
use super::{ContactPoint, Place, World};
use crate::Shape;
use crate::pose::Pose;

/// Candidate pairs per narrow-phase task.
const NARROW_CHUNK: usize = 128;
/// How far apart (m) two still bodies' points are found, speculatively: Box2D v3's speculative distance (four
/// times its 5 mm linear slop). Each body's bounds reach half of it (`broad.rs`). It was twice this, and a grid of
/// crates 4 cm apart then carried some 200,000 points that never pushed, three quarters of its step.
pub(super) const MARGIN: f64 = 0.02;
/// How much farther than its speculative distance a pair's manifold is found (m), so that it can be kept for the
/// next steps while the pair moves less than this relative to each other (see [`World::collide`]).
const KEEP_SLACK: f64 = 0.002;
/// How near (m, on body a) a new point must be to one of the last step's for it to keep that point's impulses
/// when its features have changed: Jolt's contact cache keeps a point's impulse within 1 cm, and Bullet's
/// persistent manifold matches points by distance alone (Coumans, Bullet 2.x `btPersistentManifold`).
const KEEP_DISTANCE: f64 = 0.01;

/// The collision shape for a body's shape.
pub(crate) fn collider(shape: &Shape) -> SharedShape {
    match *shape {
        Shape::Box { half_extents } => SharedShape::cuboid(half_extents.x, half_extents.y, half_extents.z),
        Shape::Sphere { radius } => SharedShape::ball(radius.value()),
        Shape::Capsule { half_length, radius } => {
            let h = half_length.value();
            SharedShape::capsule(DVec3::new(-h, 0.0, 0.0), DVec3::new(h, 0.0, 0.0), radius.value())
        }
        Shape::Cylinder { half_length, radius } => {
            // parry's cylinder stands along y; turned a quarter about z it lies along x.
            let turn = kn_math::DQuat::from_rotation_z(-core::f64::consts::FRAC_PI_2);
            let cylinder = SharedShape::cylinder(half_length.value(), radius.value());
            SharedShape::compound(vec![(PPose::from_parts(DVec3::ZERO, turn), cylinder)])
        }
    }
}

/// A contact feature told apart by the sub-shape it is on, so warm starting never mixes two sub-shapes' points.
fn sub_feature(feature: u32, subshape: u32) -> u32 {
    feature ^ subshape.wrapping_mul(0x9E37_79B9)
}

impl World {
    fn body_pose(&self, body: usize) -> Option<Pose> {
        match self.bodies.get(body)?.place {
            Place::Static(s) => self.statics.get(s).copied(),
            Place::Link { tree, link } => self.trees.get(tree)?.links.get(link).map(|l| l.pose),
            Place::Removed => None,
        }
    }

    /// Contact points for every candidate pair, warm-started from last step's points with the same features. The
    /// pairs are split into chunks collided on the thread pool, each into its own list, joined in pair order: the
    /// result does not depend on the number of threads.
    pub(crate) fn narrow_phase(&mut self, pairs: &[(usize, usize)]) {
        let parts: Vec<ContactSet> = pairs
            .par_chunks(NARROW_CHUNK)
            .map(|chunk| {
                let mut part = ContactSet::default();
                let mut manifolds = Vec::new();
                let mut points = Vec::new();
                for &(a, b) in chunk {
                    if let Some(found) = self.collide(a, b, &mut manifolds, &mut points) {
                        part.push(a, b, &points, found);
                    }
                }
                part
            })
            .collect();
        let mut next = core::mem::take(&mut self.spare_contacts);
        next.join(&parts);
        self.spare_contacts = core::mem::replace(&mut self.contacts, next);
    }

    /// One pair's contact points into `points`, warm-started from the last step's, and how they were found.
    ///
    /// A pair keeps last step's manifold while it has moved too little to have brought any new point within its
    /// speculative distance (Jolt's body-pair cache; Bullet's persistent manifolds, Coumans): the manifold was taken
    /// out to `reach`, and since then no point of b has moved by more than `δ = |Δt| + θ r_b` relative to a (`Δt`
    /// the change of b's position in a's coordinates, `θ` of its turn, `r_b` b's farthest point from its origin),
    /// so while `δ ≤ reach − prediction` every point now within `prediction` was within `reach` then. The kept
    /// points' anchors stay on their bodies and their normal turns with a; their separations are found afresh
    /// from the poses each substep. A manifold is found `KEEP_SLACK` beyond its speculative distance so a pair at
    /// rest keeps it.
    fn collide(
        &self,
        a: usize,
        b: usize,
        manifolds: &mut Vec<ContactManifold<(), ()>>,
        points: &mut Vec<ContactPoint>,
    ) -> Option<Found> {
        points.clear();
        let dt = self.settings.step.value();
        let (pa, pb) = (self.body_pose(a)?, self.body_pose(b)?);
        let (ea, eb) = (self.bodies.get(a)?, self.bodies.get(b)?);
        let relative = pa.inverse().compose(&pb);
        let speed = self.relative_speed(a, b);
        let prediction = MARGIN + speed * dt;
        // parry asserts on a non-finite margin; a body gone non-finite simply finds no contacts.
        if !prediction.is_finite() || !relative.position.is_finite() {
            return None;
        }
        let old = self.contacts.get(a, b);
        if let Some((kept, found)) = old {
            let turn = (relative.rotation * found.relative.rotation.conjugate()).xyz().length();
            // `θ ≤ π sin(θ/2)` on [0, π], and `sin(θ/2)` is the turn's quaternion's vector part.
            let moved = (relative.position - found.relative.position).length()
                + core::f64::consts::PI * turn * eb.shape.local_half_extents().length();
            if moved <= found.reach - prediction {
                points.extend(kept.iter().map(|p| ContactPoint { normal: pa.rotation * p.local_n, ..*p }));
                return Some(found);
            }
        }
        let reach = prediction + KEEP_SLACK;
        let pos12 = PPose::from_parts(relative.position, relative.rotation);
        manifolds.clear();
        let mut workspace = None;
        let (shape_a, shape_b) = (ea.collider.as_ref(), eb.collider.as_ref());
        DefaultQueryDispatcher.contact_manifolds(&pos12, shape_a, shape_b, reach, manifolds, &mut workspace).ok()?;
        let friction = (ea.material.friction * eb.material.friction).sqrt();
        let old = old.map(|(points, _)| points);
        let mut taken = 0_u64;
        for m in manifolds.iter() {
            // A composite shape's manifold is given in its sub-shape's frame; bring it into the body's.
            let (sub_a, sub_b) = (m.subshape_pos1().copied(), m.subshape_pos2().copied());
            let local_n = sub_a.map_or(m.local_n1, |s| s.transform_vector(m.local_n1));
            let normal = pa.rotation * local_n;
            for p in &m.points {
                let features = (sub_feature(p.fid1.0, m.subshape1), sub_feature(p.fid2.0, m.subshape2));
                let local_a = sub_a.map_or(p.local_p1, |s| s.transform_point(p.local_p1));
                let warm = old.and_then(|o| kept(o, features, local_a, &mut taken));
                points.push(ContactPoint {
                    local_a,
                    local_b: sub_b.map_or(p.local_p2, |s| s.transform_point(p.local_p2)),
                    normal,
                    local_n,
                    friction,
                    features,
                    lambda_n: warm.map_or(0.0, |c| c.lambda_n),
                    lambda_t: warm.map_or([0.0; 2], |c| c.lambda_t),
                });
            }
        }
        Some(Found { relative, reach })
    }

    /// The fastest any point of `b` can close on any point of `a`: their centres' relative speed plus each
    /// one's spin times its reach, `|v_b − v_a| + |ω_a| r_a + |ω_b| r_b`, since a point at `r` moves at
    /// `v + ω × r`. The sum of the two speeds, as it was, let two crates falling side by side 4 cm apart find
    /// points across the gap that their fall never closes: 180,000 points as the lab's pile landed.
    fn relative_speed(&self, a: usize, b: usize) -> f64 {
        let motion = |body: usize| match self.bodies.get(body).map(|e| e.place) {
            Some(Place::Link { tree, link }) => self.trees.get(tree).map_or((DVec3::ZERO, 0.0), |t| {
                let r = self.bodies.get(body).map_or(0.0, |e| e.shape.local_half_extents().length());
                t.links
                    .get(link)
                    .map_or((DVec3::ZERO, 0.0), |l| (t.point_velocity(link, l.pose.position), l.v.ang.length() * r))
            }),
            _ => (DVec3::ZERO, 0.0),
        };
        let ((va, spin_a), (vb, spin_b)) = (motion(a), motion(b));
        (vb - va).length() + spin_a + spin_b
    }
}

/// The last step's point a new one continues, so that it keeps its impulses: the one with the same features, or
/// else the nearest within [`KEEP_DISTANCE`] that no other new point has taken. A face resting on a face is
/// clipped from whichever face parry takes as the reference, and a tilt of microradians can swap it: every point
/// is then the same corner under new features, and starting them all from nothing let the support fall onto the
/// others, which rocked the box and swapped the faces again, so a column of four crates never came to rest.
fn kept<'a>(
    old: &'a [ContactPoint],
    features: (u32, u32),
    local_a: DVec3,
    taken: &mut u64,
) -> Option<&'a ContactPoint> {
    let bit = |i: usize| u32::try_from(i).ok().and_then(|i| 1_u64.checked_shl(i)).unwrap_or(0);
    let free = |i: &usize| *taken & bit(*i) == 0;
    let same = old.iter().enumerate().filter(|(i, _)| free(i)).find(|(_, c)| c.features == features);
    let near = || {
        old.iter()
            .enumerate()
            .filter(|(i, _)| free(i))
            .map(|(i, c)| (i, c, c.local_a.distance_squared(local_a)))
            .filter(|&(_, _, d)| d < KEEP_DISTANCE * KEEP_DISTANCE)
            .min_by(|x, y| x.2.total_cmp(&y.2))
            .map(|(i, c, _)| (i, c))
    };
    let (i, c) = same.or_else(near)?;
    *taken |= bit(i);
    Some(c)
}
