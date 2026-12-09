//! Collision detection: a sorted uniform grid finds candidate pairs, and parry's contact manifolds give the
//! points. Everything is ordered by body index, so the result never depends on hashing or timing.

use kn_math::{DMat3, DVec3};
use parry3d_f64::math::Pose as PPose;
use parry3d_f64::query::{ContactManifold, DefaultQueryDispatcher, PersistentQueryDispatcher};
use parry3d_f64::shape::SharedShape;

use super::{ContactPoint, Place, World};
use crate::Shape;
use crate::pose::Pose;

/// Grid cell size, in metres.
const CELL: f64 = 2.0;
/// A box spanning more cells than this along any axis is tested against everything instead of gridded.
const BIG: f64 = 24.0;
/// The smallest speculative margin, in metres.
const MARGIN: f64 = 0.02;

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

/// One body's bounds for the broad phase.
#[derive(Clone, Copy, Debug)]
struct Bounds {
    body: usize,
    min: DVec3,
    max: DVec3,
    awake: bool,
}

fn overlaps(a: &Bounds, b: &Bounds) -> bool {
    a.min.x <= b.max.x
        && b.min.x <= a.max.x
        && a.min.y <= b.max.y
        && b.min.y <= a.max.y
        && a.min.z <= b.max.z
        && b.min.z <= a.max.z
}

/// The grid cell of a coordinate, as a whole number of cells (`+0.0` for the cell at zero, never `-0.0`).
fn cell(x: f64) -> f64 {
    let c = (x / CELL).floor() + 0.0;
    if c.is_finite() { c } else { 0.0 }
}

/// Every cell from `lo` to `hi` along one axis (a handful: big boxes are not gridded).
fn span(lo: f64, hi: f64) -> impl Iterator<Item = u64> {
    core::iter::successors(Some(lo), move |&c| (c + 1.0 <= hi).then_some(c + 1.0)).map(f64::to_bits)
}

impl World {
    /// Every body's pose, linear speed bound and whether it is awake (static and asleep bodies are not).
    fn bounds(&self) -> Vec<Bounds> {
        let dt = self.settings.step.value();
        let mut out = Vec::with_capacity(self.bodies.len());
        for (i, b) in self.bodies.iter().enumerate() {
            let (pose, speed, awake) = match b.place {
                Place::Static(s) => (self.statics.get(s).copied().unwrap_or_default(), 0.0, false),
                Place::Link { tree, link } => {
                    let Some(t) = self.trees.get(tree) else { continue };
                    let Some(l) = t.links.get(link) else { continue };
                    let radius = b.shape.local_half_extents().length();
                    let v = t.point_velocity(link, l.pose.position).length() + l.v.ang.length() * radius;
                    (l.pose, if t.asleep { 0.0 } else { v }, !t.asleep)
                }
                Place::Removed => continue,
            };
            let r = DMat3::from_quat(pose.rotation);
            let abs = DMat3::from_cols(r.x_axis.abs(), r.y_axis.abs(), r.z_axis.abs());
            let half = abs * b.shape.local_half_extents() + DVec3::splat(MARGIN + speed * dt);
            out.push(Bounds { body: i, min: pose.position - half, max: pose.position + half, awake });
        }
        out
    }

    /// Candidate pairs (lower body first), sorted, at least one side awake, not joined by a joint.
    pub(crate) fn broad_phase(&self) -> Vec<(usize, usize)> {
        let bounds = self.bounds();
        let mut big = Vec::new();
        let mut cells: Vec<((u64, u64, u64), usize)> = Vec::new();
        for (k, b) in bounds.iter().enumerate() {
            let size = b.max - b.min;
            if size.max_element() > BIG * CELL {
                big.push(k);
                continue;
            }
            for x in span(cell(b.min.x), cell(b.max.x)) {
                for y in span(cell(b.min.y), cell(b.max.y)) {
                    for z in span(cell(b.min.z), cell(b.max.z)) {
                        cells.push(((x, y, z), k));
                    }
                }
            }
        }
        cells.sort_unstable();
        let mut pairs = Vec::new();
        let mut start = 0;
        while start < cells.len() {
            let key = cells.get(start).map(|c| c.0);
            let end = cells.iter().skip(start).position(|c| Some(c.0) != key).map_or(cells.len(), |n| start + n);
            let run = cells.get(start..end).unwrap_or(&[]);
            for (n, (_, a)) in run.iter().enumerate() {
                for (_, b) in run.iter().skip(n + 1) {
                    self.consider(&bounds, *a, *b, &mut pairs);
                }
            }
            start = end;
        }
        for &k in &big {
            for other in 0..bounds.len() {
                if other != k {
                    self.consider(&bounds, k, other, &mut pairs);
                }
            }
        }
        pairs.sort_unstable();
        pairs.dedup();
        pairs
    }

    fn consider(&self, bounds: &[Bounds], a: usize, b: usize, pairs: &mut Vec<(usize, usize)>) {
        let (Some(ba), Some(bb)) = (bounds.get(a), bounds.get(b)) else { return };
        if !(ba.awake || bb.awake) || !overlaps(ba, bb) {
            return;
        }
        let pair = (ba.body.min(bb.body), ba.body.max(bb.body));
        if self.jointed.binary_search(&pair).is_err() && self.ignored.binary_search(&pair).is_err() {
            pairs.push(pair);
        }
    }

    fn body_pose(&self, body: usize) -> Option<Pose> {
        match self.bodies.get(body)?.place {
            Place::Static(s) => self.statics.get(s).copied(),
            Place::Link { tree, link } => self.trees.get(tree)?.links.get(link).map(|l| l.pose),
            Place::Removed => None,
        }
    }

    /// Contact points for every candidate pair, warm-started from last step's points with the same features.
    pub(crate) fn narrow_phase(&mut self, pairs: &[(usize, usize)]) {
        let dt = self.settings.step.value();
        let mut next = std::collections::BTreeMap::new();
        let dispatcher = DefaultQueryDispatcher;
        let mut manifolds: Vec<ContactManifold<(), ()>> = Vec::new();
        for &(a, b) in pairs {
            let (Some(pa), Some(pb)) = (self.body_pose(a), self.body_pose(b)) else { continue };
            let (Some(ea), Some(eb)) = (self.bodies.get(a), self.bodies.get(b)) else { continue };
            let pos12 = pa.inverse().compose(&pb);
            let pos12 = PPose::from_parts(pos12.position, pos12.rotation);
            let speed = self.relative_speed(a, b);
            let prediction = 2.0 * MARGIN + speed * dt;
            // parry asserts on a non-finite margin; a body gone non-finite simply finds no contacts.
            if !prediction.is_finite() || !pos12.translation.is_finite() {
                continue;
            }
            manifolds.clear();
            let mut workspace = None;
            let shape_a = ea.collider.as_ref();
            let shape_b = eb.collider.as_ref();
            if dispatcher
                .contact_manifolds(&pos12, shape_a, shape_b, prediction, &mut manifolds, &mut workspace)
                .is_err()
            {
                continue;
            }
            let friction = (ea.material.friction * eb.material.friction).sqrt();
            let old = self.contacts.get(&(a, b));
            let mut points = Vec::new();
            for m in &manifolds {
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
            if !points.is_empty() {
                next.insert((a, b), points);
            }
        }
        self.contacts = next;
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
