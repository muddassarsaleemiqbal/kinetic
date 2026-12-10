//! The narrow phase: parry's contact manifolds give each candidate pair's points (the broad phase, `broad.rs`,
//! finds the pairs). Everything is ordered by body index, so the result never depends on timing.

use kn_math::DVec3;
use parry3d_f64::math::Pose as PPose;
use parry3d_f64::query::{ContactManifold, DefaultQueryDispatcher, PersistentQueryDispatcher};
use parry3d_f64::shape::SharedShape;

use rayon::prelude::*;

use super::contact_set::ContactSet;
use super::{ContactPoint, Place, World};
use crate::Shape;
use crate::pose::Pose;

/// Candidate pairs per narrow-phase task.
const NARROW_CHUNK: usize = 128;
/// The smallest speculative margin, in metres.
pub(super) const MARGIN: f64 = 0.02;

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
                    self.collide(a, b, &mut manifolds, &mut points);
                    part.push(a, b, &points);
                }
                part
            })
            .collect();
        let mut next = core::mem::take(&mut self.spare_contacts);
        next.clear();
        for part in &parts {
            next.append(part);
        }
        self.spare_contacts = core::mem::replace(&mut self.contacts, next);
    }

    /// One pair's contact points into `points`, warm-started from the last step's.
    fn collide(
        &self,
        a: usize,
        b: usize,
        manifolds: &mut Vec<ContactManifold<(), ()>>,
        points: &mut Vec<ContactPoint>,
    ) {
        points.clear();
        let dt = self.settings.step.value();
        let (Some(pa), Some(pb)) = (self.body_pose(a), self.body_pose(b)) else { return };
        let (Some(ea), Some(eb)) = (self.bodies.get(a), self.bodies.get(b)) else { return };
        let pos12 = pa.inverse().compose(&pb);
        let pos12 = PPose::from_parts(pos12.position, pos12.rotation);
        let speed = self.relative_speed(a, b);
        let prediction = 2.0 * MARGIN + speed * dt;
        // parry asserts on a non-finite margin; a body gone non-finite simply finds no contacts.
        if !prediction.is_finite() || !pos12.translation.is_finite() {
            return;
        }
        manifolds.clear();
        let mut workspace = None;
        let (shape_a, shape_b) = (ea.collider.as_ref(), eb.collider.as_ref());
        if DefaultQueryDispatcher
            .contact_manifolds(&pos12, shape_a, shape_b, prediction, manifolds, &mut workspace)
            .is_err()
        {
            return;
        }
        let friction = (ea.material.friction * eb.material.friction).sqrt();
        let old = self.contacts.get(a, b);
        for m in manifolds.iter() {
            // A composite shape's manifold is given in its sub-shape's frame; bring it into the body's.
            let (sub_a, sub_b) = (m.subshape_pos1().copied(), m.subshape_pos2().copied());
            let normal = pa.rotation * sub_a.map_or(m.local_n1, |s| s.transform_vector(m.local_n1));
            for p in &m.points {
                let features = (sub_feature(p.fid1.0, m.subshape1), sub_feature(p.fid2.0, m.subshape2));
                let warm = old.and_then(|o| o.iter().find(|c| c.features == features));
                points.push(ContactPoint {
                    local_a: sub_a.map_or(p.local_p1, |s| s.transform_point(p.local_p1)),
                    local_b: sub_b.map_or(p.local_p2, |s| s.transform_point(p.local_p2)),
                    normal,
                    friction,
                    features,
                    lambda_n: warm.map_or(0.0, |c| c.lambda_n),
                    lambda_t: warm.map_or([0.0; 2], |c| c.lambda_t),
                });
            }
        }
    }

    fn relative_speed(&self, a: usize, b: usize) -> f64 {
        let speed = |body: usize| match self.bodies.get(body).map(|e| e.place) {
            Some(Place::Link { tree, link }) => self.trees.get(tree).map_or(0.0, |t| {
                let r = self.bodies.get(body).map_or(0.0, |e| e.shape.local_half_extents().length());
                t.links
                    .get(link)
                    .map_or(0.0, |l| t.point_velocity(link, l.pose.position).length() + l.v.ang.length() * r)
            }),
            _ => 0.0,
        };
        speed(a) + speed(b)
    }
}
