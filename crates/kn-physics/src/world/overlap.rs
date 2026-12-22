//! A scene's checks before its first step: the deepest overlap between bodies that collide, or among any bodies
//! whatever their collision filters, and how far a joint's anchor lies off its bodies.

use kn_math::DVec3;
use kn_units::Meters;

use super::World;
use crate::{BodyId, JointId};

impl World {
    /// The deepest overlap between two bodies that collide, at their poses now, found by the step's own detection
    /// (the broad phase's pairs, the narrow phase's points), and how deep it is; `None` if nothing overlaps. Meant
    /// for a scene just built, before its first step: a body placed inside another is thrown out at the solver's
    /// push speed and then rests against it, energy and contacts a real machine does not have (scene A's tag weights
    /// started 0.12 m inside its tyres: the round 11b review, finding 2). The world's kept contacts are untouched.
    pub fn deepest_overlap(&mut self) -> Option<(BodyId, BodyId, Meters)> {
        let pairs = self.broad_phase();
        let (mut found, mut spare) = (kn_contact::ContactSet::default(), kn_contact::ContactSet::default());
        let dt = self.settings.step.value();
        kn_contact::narrow_phase(&mut found, &mut spare, &pairs, &self.now, &self.bodies, dt);
        self.drop_folded(&mut found);
        let mut deepest: Option<(BodyId, BodyId, f64)> = None;
        for pair in found.pairs() {
            let (Some(pa), Some(pb)) = (self.now(pair.a).pose, self.now(pair.b).pose) else { continue };
            for p in found.points_of(pair) {
                let (ra, rb) = p.arms(pa.rotation, pb.rotation);
                let depth = -((pb.position + rb) - (pa.position + ra)).dot(p.normal);
                if depth > 0.0 && deepest.is_none_or(|(_, _, d)| depth > d) {
                    deepest = Some((self.body_id(pair.a), self.body_id(pair.b), depth));
                }
            }
        }
        deepest.map(|(a, b, d)| (a, b, Meters::new(d)))
    }

    /// The deepest overlap among `bodies` at their poses now, whatever their collision groups (parts of one machine,
    /// which never collide, must still not be inside each other: a mass counted twice, a part no one could build), and
    /// how deep; `None` if none overlaps. Pairs joined directly by a joint are left out (a pin through its eye, a rod in
    /// its barrel), as are pairs joined through a cross (a cardan joint, `World::crossed`), members welded into one rigid
    /// part (their welds share their nodes) and parts nested along one line of sliders (a telescope's sections, a
    /// cylinder's barrel and rod: hollow in the real thing, solid here).
    /// For a scene just built.
    #[must_use]
    pub fn deepest_overlap_among(&mut self, bodies: &[BodyId]) -> Option<(BodyId, BodyId, Meters)> {
        self.overlaps_among(bodies, Meters::new(0.0)).into_iter().next()
    }

    /// Every overlap among `bodies` deeper than `tolerance`, as [`World::deepest_overlap_among`] finds them, the
    /// deepest first (ties by body).
    #[must_use]
    pub fn overlaps_among(&mut self, bodies: &[BodyId], tolerance: Meters) -> Vec<(BodyId, BodyId, Meters)> {
        let boxed: Vec<(usize, DVec3, DVec3)> = bodies
            .iter()
            .filter_map(|&b| {
                let (entry, pose) = (self.bodies.get(self.at(b))?, self.pose(b)?);
                let m = kn_math::DMat3::from_quat(pose.rotation);
                let h = entry.shape.local_half_extents();
                let half = DVec3::new(m.row(0).abs().dot(h), m.row(1).abs().dot(h), m.row(2).abs().dot(h));
                Some((b.0, pose.position - half, pose.position + half))
            })
            .collect();
        let mut nests = kn_math::UnionFind::new(self.bodies.len());
        for j in self.joints.iter().filter(|j| j.place != kn_articulation::JointPlace::Broken) {
            if matches!(j.desc.kind, kn_articulation::JointKind::Slider { .. }) {
                nests.join(j.parent, j.child);
            }
        }
        let crossed = self.crossed();
        let mut found: Vec<(usize, usize, f64)> = Vec::new();
        for (i, &(a, alo, ahi)) in boxed.iter().enumerate() {
            for &(b, blo, bhi) in boxed.iter().skip(i + 1) {
                if (alo.cmpgt(bhi) | blo.cmpgt(ahi)).any() {
                    continue;
                }
                let pair = (a.min(b), a.max(b));
                if self.jointed.binary_search(&pair).is_ok()
                    || crossed.binary_search(&pair).is_ok()
                    || self.rigidly_joined(a, b)
                    || nests.find(a) == nests.find(b)
                {
                    continue;
                }
                let (Some(ea), Some(eb)) = (self.bodies.get(a), self.bodies.get(b)) else { continue };
                let depth = kn_contact::probe::overlap(ea, self.pose_of(a), eb, self.pose_of(b)).unwrap_or(0.0);
                if depth > tolerance.value() {
                    found.push((a, b, depth));
                }
            }
        }
        found.sort_by(|x, y| y.2.total_cmp(&x.2).then(x.0.cmp(&y.0)).then(x.1.cmp(&y.1)));
        found.into_iter().map(|(a, b, d)| (self.body_id(a), self.body_id(b), Meters::new(d))).collect()
    }

    /// The pairs of bodies joined through a cross: a body that is the child of one hinge and the parent of another
    /// at the same point (a cardan joint, a cylinder's base eye in scene A) joins the two outer bodies at that point as
    /// one joint would, its eye in their clevis. Each pair once, `(lower, higher)`, sorted.
    fn crossed(&self) -> Vec<(usize, usize)> {
        let hinged = |j: &&kn_articulation::JointEntry| {
            j.place != kn_articulation::JointPlace::Broken
                && matches!(j.desc.kind, kn_articulation::JointKind::Hinge { .. })
        };
        // Each hinge by its child body, then each by its parent: the ones meeting on one body at one point pair up.
        let mut into: Vec<(usize, usize, DVec3)> =
            self.joints.iter().filter(hinged).map(|j| (j.child, j.parent, j.desc.anchor_child)).collect();
        into.sort_by_key(|&(c, p, _)| (c, p));
        let mut pairs = Vec::new();
        for j in self.joints.iter().filter(hinged) {
            let (cross, outer, at) = (j.parent, j.child, j.desc.anchor_parent);
            let first = into.partition_point(|&(c, _, _)| c < cross);
            for &(_, other, there) in into.get(first..).unwrap_or(&[]).iter().take_while(|&&(c, _, _)| c == cross) {
                if other != outer && (there - at).length() < 1e-9 {
                    pairs.push((other.min(outer), other.max(outer)));
                }
            }
        }
        pairs.sort_unstable();
        pairs.dedup();
        pairs
    }

    /// How far a joint's anchor lies outside the farther of its two bodies, at their poses now: zero when it is on
    /// both their metal. A pivot in the air (a wheel hinged a quarter metre outboard of its knuckle, with nothing
    /// between) is a part no one could build. `None` for no such joint.
    #[must_use]
    pub fn anchor_gap(&self, joint: JointId) -> Option<Meters> {
        let ji = self.joint_at(joint);
        let j = self.joints.get(ji)?;
        // Where the parent's frame is: a slider's two frames may stand apart along its axis by its travel where it was
        // built (its travel origin); every other joint's meet.
        let at = self.pose_of(j.parent).transform_point(j.desc.anchor_parent);
        let off = |b: usize| self.bodies.get(b).map_or(0.0, |e| kn_contact::probe::outside(e, self.pose_of(b), at));
        Some(Meters::new(kn_math::det::max(off(j.parent), off(j.child))))
    }
}
